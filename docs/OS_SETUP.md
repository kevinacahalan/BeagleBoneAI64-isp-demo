# Board OS Setup: BeagleBoard Debian 6.18 vs. Yocto Poky 6.18

This repository supports **two Linux 6.18 workflows on the BeagleBone AI-64 (TDA4VM / J721E)**:

1. **Option A — Standard BeagleBoard Debian 6.18 (`bbai64-debian-13.7-iot-v6.18-k3`)**: flash the official BeagleBoard.org Debian image, run `setup-cameras.sh`, build the bare-metal R5F firmware and V4L2 M2M kernel module, and launch the live dual-camera web viewer.
2. **Option B — Custom Yocto Poky 6.18 (`platform/yocto/`, `meta-ai64`)**: build a minimal, self-contained Poky Linux image (`ai64-camera-image`) with `kas-container` that bakes the CSI0/CSI1 overlays, kernel camera drivers, bare-metal R5F ISP firmware, V4L2 M2M kernel modules, and web viewer directly into a flashable `.wic.xz` SD image.

Both paths run the **exact same VPAC0/VISS0+MSC0 hardware ISP engine, bare-metal R5F firmware, and camera overlays** on live silicon.

---

## Side-by-Side Comparison

| | Option A: BeagleBoard Debian 6.18 *(Recommended for interactive dev)* | Option B: Yocto Poky 6.18 (`meta-ai64`) |
| --- | --- | --- |
| **Best for** | Fast bring-up, on-board kernel module iteration, `apt` packages, Python/OpenCV debugging | Minimal reproducible embedded image, clean single-flash deployment, CI/appliance builds |
| **Kernel & U-Boot** | BeagleBoard.org `6.18.x-arm64-k3` | TI `linux-ti-staging` `6.18.x` + TI U-Boot `2026.01` (`TI_PREFERRED_BSP = "ti-6_18"`) |
| **Sensor drivers (`imx219` + `vd56g3`)** | `imx219` in-tree; `setup-cameras.sh` compiles mainline `vd56g3.ko` against `/lib/modules/$(uname -r)/build` | Both `imx219` and `vd56g3` (plus `j721e-csi2rx` & `v4l2-mem2mem`) enabled in kernel via `cameras.cfg` |
| **R5F stop/restart support** | Works on boot; see Debian remoteproc notes when restarting `mcu2_0` | Includes `0001-remoteproc-k3-r5-keep-split-mode-cores-powered-on-stop.patch` for clean `mcu2_0` stop/restart |
| **VPAC ISP firmware & modules** | Build R5F ELF on PC (`make -C firmware/vpac_viss_r5f`) and `.ko` on-board (`make -C drivers/vpac_viss_r5f`) | Baked into rootfs (`/lib/firmware/j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko`, `ti_vpac_viss.ko`) |
| **Device-tree overlays** | Built and enabled in `/boot/firmware/extlinux/extlinux.conf` by `setup-cameras.sh` (1 reboot) | Baked into `/boot/firmware/overlays/` and `extlinux.conf` at image build time |
| **Userspace tools** | `apt install python3-numpy python3-opencv v4l-utils` + `./tools/dual_cam_web/run.sh` | Pre-installed at `/opt/ai64-cameras/tools/` + `/usr/bin/ai64-dual-cam-web` |
| **Login & privileges** | Non-root user (`sysconf.txt`); use `sudo` for module loading & remoteproc | Passwordless `root` development login (keep on a trusted bench network) |
| **First-time PC build cost** | Minutes (small R5F ELF + on-board `.ko` build) | ~3 hours, ~150 GB disk first build (minutes on rebuilds or with shared `DL_DIR`/`SSTATE_DIR`) |

---

## Option A: BeagleBoard Debian 6.18 Setup

### 1. Flash the Official BeagleBoard Debian 6.18 Image

Download [BeagleBone AI-64 Debian 13.7 IoT, v6.18 k3](https://www.beagleboard.org/distros/bbai64-debian-13-7-2026-10-09-iot-v6-18-x-k3) and flash it to a microSD card using BeagleBoard Imager (or `dd` + `sysconf.txt`).

<details>
<summary>Flashing manually with <code>dd</code> and <code>sysconf.txt</code></summary>

1. Verify your card device with `lsblk`, then write the image:
   ```bash
   xz -dc bbai64-debian-13.7-iot-v6.18-k3-arm64-2026-10-09-10gb.img.xz \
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

### 3. Install Overlays, Sensor Driver, and Firmware on the Board

Copy or clone this repository onto the BeagleBone AI-64, then run:

```bash
sudo ./platform/beagle-linux/scripts/setup-cameras.sh
sudo cp /tmp/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw
sudo reboot
```

`setup-cameras.sh`:
- Compiles and installs mainline Linux `6.18` `vd56g3.ko` (serving `st,vd66gy`) if not already present in the running kernel.
- Compiles both CSI camera overlays (`k3-j721e-beagleboneai64-csi0-imx219.dtbo` and `k3-j721e-beagleboneai64-csi1-vd66gy.dtbo`) and validates them together against `/boot/firmware/ti/k3-j721e-beagleboneai64.dtb` with `fdtoverlay`.
- Backs up `/boot/firmware/extlinux/extlinux.conf` once and appends both camera overlays to `fdtoverlays` while preserving any pre-existing entries.

### 4. Build & Load the V4L2 M2M Driver and Start the Web Viewer

After reboot:

```bash
# Build Option 1 V4L2 M2M frontend against running kernel headers
make -C drivers/vpac_viss_r5f
sudo modprobe v4l2-mem2mem videobuf2-dma-contig
RPROC=$(ls -d /sys/bus/platform/devices/5c00000.r5f/remoteproc/remoteproc* | head -n1)
echo start | sudo tee "$RPROC/state"
sudo insmod drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko
cat /sys/devices/platform/ti-vpac-viss-r5f/stats

# Install Python dependencies and launch the dual-camera live web viewer
sudo apt-get update && sudo apt-get install -y python3-numpy python3-opencv v4l-utils
./tools/dual_cam_web/run.sh
```

Then open `http://<board-ip>:8080/` in a browser.

> **Option 2 (Pure Linux A72 — zero R5F firmware):** If you prefer Option 2 instead of Option 1, patch eMMC `sysfw.itb` (`/dev/mmcblk0p1`) once with `tools/vpac_isp/patch_sysfw_rm.py`, reboot, build `drivers/vpac_viss_linux`, and `sudo insmod drivers/vpac_viss_linux/ti_vpac_viss.ko`. See [`README.md`](../README.md#deep-dive-why-sysfwitb-matters-option-2--the-emmc-boot-trap) and [`docs/VPAC_ISP_COMPARISON.md`](VPAC_ISP_COMPARISON.md) for full details.

---

## Option B: Yocto Poky 6.18 Setup (`platform/yocto/`)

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

Boot the board and log in as `root` (no password; DHCP on Ethernet via Dropbear SSH, or serial console `ttyS2` `115200 8N1`). Both CSI overlays, `imx219`/`vd56g3`, `/lib/firmware/j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko` (auto-loaded via `vpac-viss-r5f.service`), `ti_vpac_viss.ko`, and `/opt/ai64-cameras/tools/` are already installed:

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

Both OS paths have been flashed and verified end-to-end on the same BeagleBone AI-64 with live Sony IMX219 (`CSI0`) and ST VD66GY (`CSI1`) sensors on stock unmodified `sysfw.itb`:

| Check | BeagleBoard Debian 13.7 (`6.18.55-arm64-k3-r59`) | Yocto Poky 6.0.4 (`6.18.51-ti`, `ai64-camera-image`) |
| --- | --- | --- |
| **Dual CSI overlays + sensors (`imx219` + `vd56g3`)** | **PASS** (`vd56g3.ko` via `setup-cameras.sh`, single-context `j721e-csi2rx`) | **PASS** (in-tree `vd56g3.ko` via `cameras.cfg`, multi-stream `*.ticsi2rx context 0`) |
| **VPAC0 VISS0+MSC0 R5F boot (`vpac-viss-r5f.service`)** | **PASS** (`6,118,647` dual-cam soak frames, `0` errors) | **PASS** (auto-started on boot, `3,629` VISS0 + `3,478` MSC0 frames, `0` errors) |
| **Clean `5c00000.r5f` remoteproc `stop` / `start`** | **PASS** | **PASS** (`offline` → `running` via `RP_MBOX_SHUTDOWN` + split-mode R5F patch) |
| **Live `ai64-dual-cam-web` (VISS0 + MSC0 + H3A + PNG)** | **PASS** (dual 10-bit `RG10` + `BA10`, lossless PNGs) | **PASS** (dual 10-bit `RG10` + `BA10`, valid 4.68 MB CSI0 + 3.53 MB CSI1 PNGs) |
| **`benchmark_isp.py` (`1640×1232` `RG10`, all 8 ISP stages)** | **PASS** (`3.24 ms` VISS0 HW) | **PASS** (`3.24 ms` VISS0 HW, `10.06 ms` / `99.3 FPS` full-res BGR, `15.09 ms` / `66.2 FPS` JPEG) |
