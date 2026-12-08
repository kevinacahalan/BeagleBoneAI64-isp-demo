# BeagleBone AI-64 VPAC Hardware ISP & Dual CSI Cameras

Open-source **TI J721E (TDA4VM) VPAC0/VISS0 + H3A + MSC0** hardware Image Signal Processor (ISP) drivers, minimal bare-metal Cortex-R5F firmware, dual MIPI CSI-2 camera overlays, and a live tuning web viewer for the **BeagleBone AI-64** — with **zero TI OpenVX, zero TIOVX, zero FreeRTOS, and zero Vision Apps**.

Two clean V4L2 M2M driver architectures share the exact same OS-independent hardware programming engine ([`drivers/vpac_viss/vpac_viss_hw.{h,c}`](drivers/vpac_viss/vpac_viss_hw.c)), driving live **10-bit Sony IMX219 (`CSI0`, `1640×1232` `RG10`)** and **10-bit ST VD66GY color global-shutter (`CSI1`, `1120×1360` `BA10`)** sensors simultaneously via zero-copy `DMABUF`.

---

## Hardware ISP Pipeline

```mermaid
flowchart LR
  subgraph Sensors["Dual MIPI CSI-2 Capture"]
    C0["CSI0: Sony IMX219<br/>1640×1232 10-bit RG10"]
    C1["CSI1: ST VD66GY<br/>1120×1360 10-bit BA10"]
  end

  subgraph VISS["VPAC0 / VISS0 (~2.47–3.24 ms HW)"]
    R["RAWFE<br/>OTF DPC · 64×64 2D LSC<br/>Black Level · WB2"]
    H["H3A Engine<br/>8×6 AE/AWB Stats in SL2"]
    N["NSF4V + GLBCE<br/>3-Level Wavelet Denoise<br/>Iridix Local WDR"]
    F["FCP<br/>6×6 FlexCFA · 3×3 CCM<br/>513-pt LUT · 5×5 EE"]
  end

  subgraph MSC["VPAC0 / MSC0 (~4.8–5.5 ms HW)"]
    S["5-Tap 32-Phase Polyphase Scaler<br/>NV16 → NV12 / GREY (Zero-Copy DMABUF)"]
  end

  C0 -->|"DMABUF"| R
  C1 -->|"DMABUF"| R
  R --> H
  R --> N --> F
  F -->|"Full-res NV16 / YUYV"| S
  S -->|"Live Web Preview / Downstream"| OUT["Dual-Cam Web Viewer<br/>+ V4L2 M2M Clients"]
```

### Key Features

- **Two V4L2 M2M Driver Options (Bit-Exact Identical Pixels):**
  - **Option 2 *(Recommended)* — Bare-Metal `mcu2_0` R5F Firmware (`22.5 KB` ELF) + Linux V4L2 M2M Frontend** ([`firmware/vpac_viss_r5f/`](firmware/vpac_viss_r5f/) + [`drivers/vpac_viss_r5f/`](drivers/vpac_viss_r5f/)): runs on **100% stock unmodified `sysfw.itb`**, exposes both VISS0 (`/dev/video2`, `ti-vpac-viss-r5f`) and MSC0 (`/dev/video3`, `ti-vpac-msc-r5f`), survives OS/U-Boot upgrades, and is ~900× smaller than TI's Vision Apps firmware.
  - **Option 1 — Pure Linux A72 V4L2 M2M Driver** ([`drivers/vpac_viss_linux/`](drivers/vpac_viss_linux/)): zero coprocessor or firmware involvement; requires a one-time 16-channel `rm-cfg.bin` patch in `sysfw.itb` ([`tools/vpac_isp/patch_sysfw_rm.py`](tools/vpac_isp/patch_sysfw_rm.py)).
- **Full 8-Stage Hardware ISP Pipeline with 13 Live V4L2 Controls:** RAWFE OTF DPC, per-channel 64×64 2D flat-field LSC calibration (`VPAC_CID_LSC_TABLE`), black-level & live WB2 gains, hardware H3A 8×6 AE/AWB statistics (`VPAC_CID_H3A_STATS`), NSF4V wavelet denoise, GLBCE local WDR, 6×6 FlexCFA demosaic, 3×3 D65 CCM, 513-entry dynamic gamma/contrast LUT, color saturation, and halo-free 5×5 FCP EE sharpening.
- **Zero-Copy Hardware Scaling (`VPAC0 MSC0`):** 5-tap 32-phase polyphase scaler chained zero-copy (`CSI2RX → VISS0 NV16 → MSC0 NV12 / GREY`) via V4L2 `DMABUF`.
- **Dual CSI Camera Support & Live Web Viewer ([`tools/dual_cam_web/`](tools/dual_cam_web/)):** automatic `media-ctl` topology discovery, side-by-side live MJPEG streaming, per-camera tuning drawers & presets, one-click flat-field LSC calibration, on-sensor IMX219 & VD66GY controls (AE lock, VBLANK/FPS, manual digital gain, test patterns), atomic persistence across reboots, and full-resolution lossless PNG snapshots.

---

## Measured Silicon Performance (`1640×1232` Live IMX219 `RG10`)

| Metric | A72 SW ISP (`820×616`) | A72 SW ISP (`1640×1232`) | Option 1: Pure Linux A72 VPAC0 | Option 2: Bare-Metal R5F VPAC0 |
| --- | --- | --- | --- | --- |
| **VISS0 Silicon Time (`avg_hw_us`)** | N/A | N/A | **3.20 ms** | **3.18 ms** |
| **Zero-Copy V4L2 M2M (`RG10 → YUYV`)** | — | — | **3.25 ms (`307.2 FPS`)** | **3.40 ms (`293.7 FPS`)** |
| **A72 CPU Usage (ISP Stage Only)** | 100.1% (1 core) | 99.5% (1 core) | **3.1% (1 core)** | **2.9% (1 core)** |
| **Full-Res `1640×1232 → BGR8`** | N/A | 119.65 ms (`8.0 FPS`) | **25.79 ms (`38.8 FPS`, `4.6×`)** | **26.30 ms (`38.0 FPS`, `4.5×`)** |
| **Stock Unmodified `sysfw.itb`?** | Yes | Yes | No (`patch_sysfw_rm.py`) | **Yes** |
| **Long-Run Soak Stability** | — | — | 101 / 101 frames (0 err) | **180,712 / 180,712 frames (~3 hr, 0 err)** |

Full architectural details, J721E register discoveries, and dual-camera VISS0+MSC0+H3A benchmarks live in [`docs/VPAC_ISP_COMPARISON.md`](docs/VPAC_ISP_COMPARISON.md).

---

## Step 0: Choose Your Board OS Setup (Debian 6.18 vs. Yocto Poky 6.18)

Two Linux 6.18 OS workflows are supported on the BeagleBone AI-64:

| | Option A: BeagleBoard Debian 6.18 *(Recommended for dev)* | Option B: Yocto Poky 6.18 (`platform/yocto/`) |
| --- | --- | --- |
| **Kernel** | BeagleBoard.org `6.18.x-arm64-k3` (`setup-cameras.sh` builds `vd56g3.ko` if absent) | TI `linux-ti-staging` `6.18.x` + U-Boot `2026.01` (`imx219` + `vd56g3` + R5F stop/restart patch baked in) |
| **Setup flow** | Flash official Debian 13.7 IoT v6.18 → `setup-cameras.sh` + build R5F firmware & `.ko` → reboot | Build self-contained `.wic.xz` via `kas-container` → flash & boot |
| **What's pre-installed** | Full Debian (`apt`, on-board compiler/kernel headers, Python, OpenCV) | Minimal systemd image with overlays, `j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko`, `ti_vpac_viss.ko`, `v4l-utils`, OpenCV, and `ai64-dual-cam-web` baked in |

See **[`docs/OS_SETUP.md`](docs/OS_SETUP.md)** for complete step-by-step instructions for both OS paths.

### Option A: BeagleBoard Debian 6.18 Quick Start

```bash
# 1. On your host PC (with arm-none-eabi-gcc or Zephyr SDK): build the 22.5 KB R5F firmware
make -C firmware/vpac_viss_r5f
scp firmware/vpac_viss_r5f/j7-main-r5f0_0-fw USER@BOARD:/tmp/

# 2. On the BeagleBone AI-64: install CSI0/CSI1 overlays + vd56g3.ko, then reboot
sudo ./platform/beagle-linux/scripts/setup-cameras.sh
sudo cp /tmp/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw
sudo reboot

# 3. After reboot: build & load the V4L2 M2M frontend and start the live web viewer
make -C drivers/vpac_viss_r5f
sudo modprobe v4l2-mem2mem videobuf2-dma-contig
echo start | sudo tee /sys/class/remoteproc/remoteproc5/state
sudo insmod drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko

sudo apt-get install -y python3-numpy python3-opencv v4l-utils
./tools/dual_cam_web/run.sh
```

### Option B: Custom Yocto Poky 6.18 Image (`meta-ai64`)

```bash
# On your host PC: build the self-contained camera & VPAC ISP image
wget -O kas-container https://raw.githubusercontent.com/siemens/kas/5.5/kas-container
chmod +x kas-container
KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml

# Flash to microSD (verify /dev/sdX with lsblk first)
xz -dc platform/yocto/build/deploy-ti/images/beaglebone-ai64/ai64-camera-image-beaglebone-ai64.rootfs.wic.xz \
  | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress

# On the booted board (SSH as root): start R5F ISP firmware, load module, run web viewer
echo start > /sys/class/remoteproc/remoteproc5/state
modprobe ti_vpac_viss_r5f
ai64-dual-cam-web
```

Then open `http://<board-ip>:8080/` in a browser.

---

## Repository Layout

```text
drivers/
├── vpac_viss/                Shared OS-independent J721E VPAC0/VISS0 + H3A + MSC0 + DRU1 HW engine & R5F IPC header
├── vpac_viss_r5f/            Option 2: Linux V4L2 M2M frontend for bare-metal R5F firmware (ti_vpac_viss_r5f.ko)
└── vpac_viss_linux/          Option 1: Pure Linux A72 V4L2 M2M driver (ti_vpac_viss.ko)

firmware/
└── vpac_viss_r5f/            22.5 KB bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw)

platform/
├── beagle-linux/             BeagleBoard Debian 6.18 dual CSI DT overlays (IMX219 + VD66GY) & setup-cameras.sh
└── yocto/                    Yocto Poky 6.18 kas config & meta-ai64 layer (ai64-camera-image)

tools/
├── vpac_isp/                 Shared Python V4L2 M2M client (vpac_m2m.py), 3-way ISP benchmark, sysfw.itb RM patcher
└── dual_cam_web/             Live dual-camera MJPEG streamer, tuning UI, flat-field LSC calibration & PNG snapshots

docs/
├── OS_SETUP.md               Side-by-side BeagleBoard Debian 6.18 vs. Yocto Poky 6.18 setup guide
├── CAMERAS.md                CSI0 IMX219 & CSI1 VD66GY hardware bring-up, pinmux, and MIPI lane polarity notes
└── VPAC_ISP_COMPARISON.md    Deep-dive hardware architecture, silicon benchmarks, and V4L2 control reference
```

---

## Suggested Automation Setup

You only need a BeagleBone AI-64, a microSD card, cameras, and SSH to use this repo. If you do frequent kernel/firmware iteration or automated hardware testing, a few inexpensive bench tools make the loop hands-free:

- **USB-controlled power relay** inline with the board's 5 V supply: cleanly power-cycles the board after a kernel hang or bad boot edit.
- **USB SD card multiplexer (SD-MUX):** switches the microSD card between your host PC and the board under software control to reflash Debian or Yocto images unattended.
- **3.3 V USB-to-UART serial adapter** on `ttyS2` (`115200 8N1`): captures U-Boot, device-tree overlay, and early kernel logs.
- **Local bench notes (git-ignored):** `local-info/` is pre-listed in `.gitignore` for board IPs, SSH aliases, and bench scripts without committing personal setup details.

---

## License

MIT (userspace, firmware, scripts, docs) and GPL-2.0-only / dual GPL-2.0 OR MIT (Linux kernel drivers, device-tree overlays, and Yocto BitBake patch) — see [`LICENSE`](LICENSE).
