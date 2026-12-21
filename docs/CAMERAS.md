# Dual CSI Camera Bring-Up (BeagleBone AI-64)

This document covers dual MIPI CSI-2 camera support on the **BeagleBone AI-64 (TDA4VM / J721E)** running BeagleBoard Debian 13.8 (Linux `7.3.x-k3`) or Yocto Poky 7.3 (`meta-ai64`).

## Hardware Configuration

| Port | Sensor | Carrier / Module | I2C Bus | Reset / XSHUTDOWN GPIO | CSI-2 RX Chain | Link Frequency |
| --- | --- | --- | --- | --- | --- | --- |
| **CSI0** | Sony **IMX219** (rolling shutter) | Raspberry Pi Camera v2 | `main_i2c5` (`2050000.i2c`, `i2c-7`, `0x10`) | `main_gpio0 103` (`W29`, `CSI0_GPIO1`, `GPIO_ACTIVE_HIGH`) | `ti_csi2rx0` / `dphy0` / `csi0_port0` (`4500000.ticsi2rx`) | 456 MHz (2-lane) |
| **CSI1** | Sony **IMX477** (12.3 MP, rolling shutter) | Arducam B0242 / B0240 HQ Camera (4-lane) | `main_i2c1` (`2010000.i2c`, `i2c-5`, `0x1a`) | `main_gpio0 101` (`V25`, `CSI1_GPIO1`, `GPIO_ACTIVE_HIGH`) | `ti_csi2rx1` / `dphy1` / `csi1_port0` (`4510000.ticsi2rx`) | 450 MHz (4-lane) |
| **CSI1 (alt)** | ST **VD66GY** (color global shutter) | ST STEVAL-66GYMAI1 on PCB4188D | `main_i2c1` (`2010000.i2c`, `i2c-5`, `0x10`) | `main_gpio0 101` (`CSI1_GPIO1`, `GPIO_ACTIVE_LOW`) | `ti_csi2rx1` / `dphy1` / `csi1_port0` (`4510000.ticsi2rx`) | 402 MHz (2-lane) |

### Key Hardware & Driver Notes

- **Base DT pinmux:** On BeagleBoard Debian 13.8 (`v7.3-k3`, `k3-j721e-beagleboneai64.dtb`), `main_i2c1` and `main_i2c5` are already enabled at 400 kHz with their pinmuxes, and `csi0_gpio_pins_default` / `csi1_gpio_pins_default` are already bound to `&main_gpio0`. Overlays must **not** re-request those pinmux groups (doing so causes `pinctrl-single` `-EINVAL`).
- **PCB4188D MIPI polarity swap:** The STEVAL-66GYMAI1 carrier swaps MIPI CSI-2 P/N differential pairs relative to the 22-pin RPi connector pinout. The CSI1 overlay sets `lane-polarities = <1 1 1>;` on the VD66GY sensor endpoint so the transmitter inverts clock and both data lanes via `OIF_CTRL`. Without this property, `STREAMON` succeeds with 0 frames and 0 CSI errors.
- **Kernel drivers:**
  - `imx219` (`CONFIG_VIDEO_IMX219=m`) is included in-tree on BeagleBoard Debian 13.8 (`v7.3-k3`) and Yocto Poky 7.3.
  - `imx477` (`drivers/imx477/imx477.c`) is provided out-of-tree for Linux 7.3 with both 4-lane and 2-lane MIPI CSI-2 support (`2028×1520` @ 60 fps and full 12.3 MP `4056×3040` @ 24 fps over 4 lanes at 450 MHz; increase kernel CMA to `cma=192M` in `extlinux.conf` for full 12.3 MP and simultaneous dual-camera VPAC streaming).
  - `vd56g3` (which serves both `st,vd56g3` and `st,vd66gy`) is enabled in Yocto Poky 7.3 and built out-of-tree on Debian 13.8 by [`platform/beagle-linux/scripts/setup-cameras.sh`](../platform/beagle-linux/scripts/setup-cameras.sh) (`--csi1 vd66gy`).

## Overlays & Installation

Device tree overlays live in [`platform/beagle-linux/overlays/`](../platform/beagle-linux/overlays/):

- `k3-j721e-beagleboneai64-csi0-imx219.dtso`
- `k3-j721e-beagleboneai64-csi1-imx477.dtso` (4-lane IMX477 on CSI1)
- `k3-j721e-beagleboneai64-csi1-vd66gy.dtso` (optional 2-lane ST VD66GY on CSI1)

Both overlays merge cleanly together against the base DTB (`fdtoverlay`) and preserve any other `fdtoverlays` entries already configured in `extlinux.conf`.

On the BeagleBone AI-64:

```bash
sudo ./platform/beagle-linux/scripts/setup-cameras.sh
sudo reboot
```

## Live Dual-Camera Web Viewer

[`tools/dual_cam_web/`](../tools/dual_cam_web/) provides a lightweight Python/OpenCV live streaming server with:

- Automatic `media-ctl` topology discovery (independent of `/dev/videoN` probe order) and zero-copy V4L2 MMAP capture
- Side-by-side live MJPEG streaming for **CSI0 IMX219** (`1640×1232` 10-bit `RG10`) and **CSI1 VD66GY** (`1120×1360` 10-bit `BA10`) through TI **VPAC0 VISS0 + MSC0 + H3A** hardware ISP (with A72 software fallback)
- Full hardware Bayer demosaicing (`RGGB` / `GRBG`), 10-bit black-level subtraction (`64`), 2D flat-field LSC calibration, NSF4V denoise, GLBCE WDR, FCP EE sharpening, sRGB gamma LUT, and hardware H3A AWB with manual R/B gain overrides
- Software auto-exposure (exposure + vblank + analog/digital gain) for IMX219 and hardware auto-exposure, EV bias, **AE Lock**, **Vertical Blanking / FPS**, **Manual Digital Gain**, and **Sensor Test Pattern** controls for VD66GY
- Full-resolution lossless PNG snapshots (`/snapshot/csi0`, `/snapshot/csi1`) and live JSON telemetry (`/api/status`)

Install dependencies and launch:

```bash
sudo apt-get install -y python3-numpy python3-opencv
./tools/dual_cam_web/run.sh
```

Then open `http://<board-ip>:8080/`.
