# Dual CSI Camera Bring-Up (BeagleBone AI-64)

This branch adds dual MIPI CSI-2 camera support on the **BeagleBone AI-64 (TDA4VM / J721E)** running BeagleBoard Debian 13 (Linux `6.18.x-k3`), coexisting cleanly with the C7x AI DDR arena overlay (`k3-j721e-beagleboneai64-c7x-ai.dtbo`).

## Hardware Configuration

| Port | Sensor | Carrier / Module | I2C Bus | Reset / XSHUTDOWN GPIO | CSI-2 RX Chain | Link Frequency |
| --- | --- | --- | --- | --- | --- | --- |
| **CSI0** | Sony **IMX219** (rolling shutter) | Raspberry Pi Camera v2 | `main_i2c5` (`2050000.i2c`, `i2c-7`, `0x10`) | `main_gpio0 103` (`W29`, `CSI0_GPIO1`, `GPIO_ACTIVE_HIGH`) | `ti_csi2rx0` / `dphy0` / `csi0_port0` (`4500000.ticsi2rx`) | 456 MHz (2-lane) |
| **CSI1** | ST **VD66GY** (color global shutter) | ST STEVAL-66GYMAI1 on PCB4188D | `main_i2c1` (`2010000.i2c`, `i2c-5`, `0x10`) | `main_gpio0 101` (`CSI1_GPIO1`, `GPIO_ACTIVE_LOW`) | `ti_csi2rx1` / `dphy1` / `csi1_port0` (`4510000.ticsi2rx`) | 402 MHz (2-lane) |

### Key Hardware & Driver Notes

- **Base DT pinmux:** On BeagleBoard Debian 6.18 (`k3-j721e-beagleboneai64.dtb`), `main_i2c1` and `main_i2c5` are already enabled at 400 kHz with their pinmuxes, and `csi0_gpio_pins_default` / `csi1_gpio_pins_default` are already bound to `&main_gpio0`. Overlays must **not** re-request those pinmux groups (doing so causes `pinctrl-single` `-EINVAL`).
- **PCB4188D MIPI polarity swap:** The STEVAL-66GYMAI1 carrier swaps MIPI CSI-2 P/N differential pairs relative to the 22-pin RPi connector pinout. The CSI1 overlay sets `lane-polarities = <1 1 1>;` on the VD66GY sensor endpoint so the transmitter inverts clock and both data lanes via `OIF_CTRL`. Without this property, `STREAMON` succeeds with 0 frames and 0 CSI errors.
- **Kernel drivers:**
  - `imx219` (`CONFIG_VIDEO_IMX219=m`) is included in-tree on BeagleBoard Debian 6.18.
  - `vd56g3` (which serves both `st,vd56g3` and `st,vd66gy`) is not enabled in the stock kernel config. [`platform/beagle-linux/scripts/setup-cameras.sh`](../platform/beagle-linux/scripts/setup-cameras.sh) builds mainline Linux `6.18` `drivers/media/i2c/vd56g3.c` cleanly against `/lib/modules/$(uname -r)/build` and installs it to `/lib/modules/$(uname -r)/updates/vd56g3.ko`.

## Overlays & Installation

Device tree overlays live in [`platform/beagle-linux/overlays/`](../platform/beagle-linux/overlays/):

- `k3-j721e-beagleboneai64-csi0-imx219.dtso`
- `k3-j721e-beagleboneai64-csi1-vd66gy.dtso`
- `k3-j721e-beagleboneai64-c7x-ai.dtso` (unchanged; verified to merge cleanly alongside both camera overlays via `fdtoverlay`)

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

Then open `http://<board-ip>:8080/` (or `http://dev-bbai64.local:8080/`).
