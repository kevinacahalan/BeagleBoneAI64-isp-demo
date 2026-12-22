# Board OS Setup: BeagleBoard Debian 13.8 (7.3) vs. Yocto Poky 7.3

This repository supports **two Linux 7.3 workflows on the BeagleBone AI-64 (TDA4VM / J721E)**:

1. **BeagleBoard Debian 13.8 (`bbai64-debian-13.8-iot-v7.3-k3`)**: flash the official BeagleBoard.org Debian image, build the bare-metal R5F firmware, and run `install-beagle.sh` (`--csi1 imx477|vd66gy`) to persistently install camera overlays, `imx477.ko` or `vd56g3.ko`, `ti_vpac_viss_r5f.ko`, systemd units, and the live web viewer.
2. **Yocto Poky 7.3 (`platform/yocto/`, `meta-ai64`)**: build a minimal, self-contained Poky Linux image (`ai64-camera-image`, ~95 MiB `.wic.xz`) with `kas-container` that bakes the CSI0/CSI1 overlays (`imx219`, 4-lane `imx477`, `vd66gy`), `cma=256M`, camera drivers, bare-metal R5F ISP firmware, V4L2 M2M kernel modules, `vpac-viss-r5f.service`, headless OpenCV, and web viewer directly into a flashable SD image.

Both paths run the **exact same VPAC0/VISS0+MSC0 hardware ISP engine, bare-metal R5F firmware, and camera overlays** on live silicon.

---

## Side-by-Side Comparison

| | BeagleBoard Debian 13.8 (`v7.3-k3`) *(Recommended for interactive dev)* | Yocto Poky 7.3 (`meta-ai64`) |
| --- | --- | --- |
| **Best for** | Fast bring-up, on-board kernel module iteration, `apt` packages, Python/OpenCV debugging | Minimal reproducible embedded image, clean single-flash deployment, CI/appliance builds |
| **Kernel & U-Boot** | BeagleBoard.org `7.3.x-arm64-k3` (`7.3.5-arm64-k3-r13`) | TI `linux-ti-staging` `7.3.5` + TI U-Boot `2027.01` (`TI_PREFERRED_BSP = "ti-7_3"`) |
| **Sensor drivers (`imx219`, `imx477`, `vd56g3`)** | `imx219` in-tree; `setup-cameras.sh --csi1 imx477\|vd66gy` builds `imx477.ko` (from repo) or mainline `vd56g3.ko` against `/lib/modules/$(uname -r)/build` | `imx219` & `vd56g3` in-tree (`cameras.cfg`) + out-of-tree 4-lane `imx477.ko` (`imx477` recipe); `cma=256M` default |
| **R5F stop/restart support** | Works on boot; see Debian remoteproc notes when restarting `mcu2_0` | Includes `0001-remoteproc-k3-r5-keep-split-mode-cores-powered-on-stop.patch` for clean `mcu2_0` stop/restart |
| **VPAC ISP firmware & modules** | Build R5F ELF on PC (`make -C firmware/vpac_viss_r5f`) and `.ko` on-board (`make -C drivers/vpac_viss_r5f`) | Baked into rootfs (`/lib/firmware/j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko`, `ti_vpac_viss.ko`) |
| **Device-tree overlays** | Built and enabled in `/boot/firmware/extlinux/extlinux.conf` by `setup-cameras.sh` (1 reboot) | Baked into `/boot/firmware/overlays/` and `extlinux.conf` at image build time |
| **Userspace tools** | `apt install python3-numpy python3-opencv v4l-utils` + `./tools/dual_cam_web/run.sh` | Pre-installed at `/opt/ai64-cameras/tools/` + `/usr/bin/ai64-dual-cam-web` |
| **Login & privileges** | Non-root user (`sysconf.txt`); use `sudo` for module loading & remoteproc | Passwordless `root` development login (keep on a trusted bench network) |
| **First-time PC build cost** | Minutes (small R5F ELF + on-board `.ko` build) | ~3 hours, ~150 GB disk first build (minutes on rebuilds or with shared `DL_DIR`/`SSTATE_DIR`) |

---

## BeagleBoard Debian 13.8 (`v7.3-k3`) Setup

### 1. Flash the Official BeagleBoard Debian 13.8 (`v7.3-k3`) Image

Download [BeagleBone AI-64 Debian 13.8 IoT, v7.3 k3](https://www.beagleboard.org/distros/bbai64-debian-13-8-2026-11-24-iot-v7-3-x-k3) and flash it to a microSD card using BeagleBoard Imager (or `dd` + `sysconf.txt`).

<details>
<summary>Flashing manually with <code>dd</code> and <code>sysconf.txt</code></summary>

1. Verify your card device with `lsblk`, then write the image:
   ```bash
   xz -dc bbai64-debian-13.8-iot-v7.3-k3-arm64-2026-11-24-10gb.img.xz \
     | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress
   ```
2. Mount partition 1 (`BOOT`, vfat) and append your first-boot settings to `sysconf.txt`:
   ```ini
   user_name=debian
   user_password=choose-a-password
   user_authorized_key=ssh-ed25519 AAAA... you@pc
   hostname=bbai64
   ```
3. Unmount partition 1.

</details>

Insert the microSD card, power on, and wait ~2–3 minutes for first-boot auto-resize cycles to reach SSH.

### 2. Build the Bare-Metal R5F VPAC Firmware (Option 1 — Stock `sysfw.itb`)

On your host PC (with `gcc-arm-none-eabi` installed, or inside a Zephyr SDK container):

```bash
make -C firmware/vpac_viss_r5f
scp firmware/vpac_viss_r5f/j7-main-r5f0_0-fw USER@BOARD:/tmp/
```

### 3. Install Overlays, Sensor Driver, Firmware, Module & Services (Persistent)

Clone this repository on the BeagleBone AI-64 and run `install-beagle.sh`:

```bash
git clone https://github.com/kevinacahalan/BeagleBoneAI64-isp-demo.git
cd BeagleBoneAI64-isp-demo
sudo apt-get update && sudo apt-get install -y \
  python3-numpy python3-opencv v4l-utils device-tree-compiler build-essential curl
sudo ./platform/beagle-linux/scripts/install-beagle.sh --fw /tmp/j7-main-r5f0_0-fw
sudo reboot
```

`install-beagle.sh`:
- Runs `setup-cameras.sh` (pass `--csi1 imx477` *(default)* or `--csi1 vd66gy` — builds and installs `imx477.ko` or mainline `vd56g3.ko`, builds and validates the selected CSI overlays with `fdtoverlay`, strips any conflicting CSI1 overlay, ensures `cma=256M` for IMX477, and updates `/boot/firmware/extlinux/extlinux.conf` while preserving existing entries).
- Installs `/lib/firmware/j7-main-r5f0_0-fw`, builds and installs `/lib/modules/$(uname -r)/updates/ti_vpac_viss_r5f.ko`, installs `/opt/ai64-cameras/tools/` + `/usr/local/bin/ai64-dual-cam-web`, and enables `vpac-viss-r5f.service` (pass `--enable-web` to also auto-start `dual-cam-web.service`).

### 4. Verify and Start the Web Viewer

After reboot, `vpac-viss-r5f.service` brings up `5c00000.r5f` (guarding against double-start when `auto_boot` is enabled) and loads `ti_vpac_viss_r5f.ko` automatically:

```bash
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
# Expected: frames_ok=0 frames_err=0 ... utc=[0,1] cq=[744,745] msc_ok=0 msc_err=0 ... msc_utc=[3,4]

ai64-dual-cam-web
```

Then open `http://<board-ip>:8080/` in a browser.

> **Option 2 (Pure Linux A72 — zero R5F firmware):** If you prefer Option 2 instead of Option 1, see [`docs/SYSFW.md`](SYSFW.md) for patching `sysfw.itb` on eMMC (`/dev/mmcblk0p1`), disabling `vpac-viss-r5f.service`, building/loading `ti_vpac_viss.ko`, and eMMC recovery.

---

## Yocto Poky 7.3 Setup (`platform/yocto/`)

If you prefer a minimal, self-contained embedded Linux image with the camera overlays, kernel drivers, bare-metal R5F firmware, V4L2 M2M modules, and web viewer baked in at build time, use [`platform/yocto/`](../platform/yocto/README.md).

### 1. Build the Image on Your PC

A first build from scratch takes ~3 hours on a 16-thread host and needs ~150 GB free disk. From the repository root:

```bash
wget -O kas-container https://raw.githubusercontent.com/siemens/kas/5.5/kas-container
chmod +x kas-container
KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml
```

- Uses `podman` or `docker` (override via `KAS_CONTAINER_ENGINE=podman` or `docker`).
- **Reusing existing Yocto caches:** `ti-poky-wrynose-config.yml` sets `DL_DIR ?=` and `SSTATE_DIR ?=`, so you can pass `DL_DIR=/path/to/downloads SSTATE_DIR=/path/to/sstate-cache` to cut rebuild time from ~3 hours to a few minutes.

### 2. Flash the `.wic.xz` Image

Verify `/dev/sdX` with `lsblk`, then flash:

```bash
xz -dc platform/yocto/build/deploy-ti/images/beaglebone-ai64/ai64-camera-image-beaglebone-ai64.rootfs.wic.xz \
  | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress
```

### 3. Boot & Run Immediately

Boot the board and log in as `root` (no password; DHCP on Ethernet via Dropbear SSH, or serial console `ttyS2` `115200 8N1`). The default `extlinux.conf` entry boots CSI0 `imx219` + CSI1 4-lane `imx477` with `cma=256M` (an alternate `microSD (CSI1 VD66GY)` boot entry selects ST VD66GY). Camera drivers (`imx219`/`imx477`/`vd56g3`), `/lib/firmware/j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko` (auto-loaded via `vpac-viss-r5f.service`), `ti_vpac_viss.ko`, and `/opt/ai64-cameras/tools/` are already installed:

```bash
# Confirm kernel, CSI media graphs, and VPAC0 VISS0+MSC0 hardware ISP
uname -r
media-ctl -p -d /dev/media0
cat /sys/devices/platform/ti-vpac-viss-r5f/stats

# Launch the live dual-camera web viewer on port 8080
ai64-dual-cam-web
```

> [!WARNING]
> `ai64-camera-image` is a development image with passwordless `root` SSH login. Set a root password (`passwd`) or keep the board on an isolated bench network.

---

## Live Silicon Verification (Both OS Paths)

Both Linux 7.3 OS paths have been flashed and verified end-to-end on the same BeagleBone AI-64 with live Sony IMX219 (`CSI0`) and ST VD66GY (`CSI1`) sensors on stock unmodified `sysfw.itb`:

| Check | BeagleBoard Debian 13.8 (`7.3.5-arm64-k3-r13`, `PREEMPT_RT`) | Yocto Poky 6.0.5 (`7.3.5-ti`, `ai64-camera-image`) |
| --- | --- | --- |
| **Dual CSI overlays + sensors (`imx219` + `vd56g3`)** | **PASS** (`vd56g3.ko` via `setup-cameras.sh`, multi-stream `*.ticsi2rx context 0`) | **PASS** (in-tree `vd56g3.ko` via `cameras.cfg`, multi-stream `*.ticsi2rx context 0`) |
| **VPAC0 VISS0+MSC0 R5F boot (`vpac-viss-r5f.service`)** | **PASS** (auto-started on boot, `2,723` VISS0 + `2,422` MSC0 frames, `0` errors) | **PASS** (auto-started on boot, `634` VISS0 + `333` MSC0 frames, `0` errors) |
| **Clean `5c00000.r5f` remoteproc `stop` / `start`** | — *(stock BeagleBoard R5F driver; starts cleanly on boot)* | **PASS** (`running` → `offline` → `running` + module reload via split-mode R5F patch) |
| **Live `ai64-dual-cam-web` (VISS0 + MSC0 + H3A + PNG)** | **PASS** (CSI0 `30.1 FPS` + CSI1 `39.3 FPS`, valid 4.15 MB CSI0 + 3.26 MB CSI1 PNGs) | **PASS** (CSI0 `30.0 FPS` + CSI1 `36.9 FPS`, valid 4.14 MB CSI0 + 3.15 MB CSI1 PNGs) |
| **`benchmark_isp.py` (`1640×1232` `RG10`, 7 default stages, GLBCE=0)** | **PASS** (`3.25 ms` VISS0 HW, `11.68 ms` / `85.6 FPS` full-res BGR vs. `117.86 ms` SW, `13.52 ms` / `73.9 FPS` JPEG) | **PASS** (`3.25 ms` VISS0 HW, `10.12 ms` / `98.8 FPS` full-res BGR vs. `89.81 ms` SW, `12.75 ms` / `78.4 FPS` JPEG) |
