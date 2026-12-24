# BeagleBone AI-64 Hardware ISP Demo (TI VPAC0)

Drive TI's **VPAC0/VISS0 + H3A + MSC0** hardware Image Signal Processor (ISP) and **VXE384MP2** hardware H.264 encoder on the **BeagleBone AI-64 (TDA4VM / J721E)** through standard Linux V4L2 M2M (`/dev/videoN`) — with **zero OpenVX, zero TIOVX, zero FreeRTOS, and zero Vision Apps**. One shared OS-independent register engine powers two driver paths (bare-metal R5F on stock `sysfw.itb`, or pure Linux A72 with concurrent VISS0+MSC0) across BeagleBoard Debian 13.8 (`v7.3-k3`) and Yocto Poky 7.3. Dual MIPI CSI-2 camera overlays (Sony IMX219, 4-lane 12.3 MP Sony IMX477, and ST VD66GY), a zero-copy C recorder (`ai64-capture`), and a browser tuning + H.264 recording UI are included as a working end-to-end demo; the V4L2 M2M ISP itself is sensor-agnostic and accepts any raw Bayer (`RG10`/`RG12`/`BA10`/`GRBG`) stream or buffer up to `4056×3040` (12.3 MP).

**[Get it running](#quick-start)** · **[Benchmarks](#live-silicon-performance)** · **[Option 1 vs. Option 2](#driver-architecture-option-1-vs-option-2)** · **[Use as a reference](#reference--repository-map)**

![Sony IMX219 identical live frame comparison: Hardware ISP OFF (raw Bayer demosaic only) vs. TI VPAC0/VISS0 Hardware ISP ON (all 8 stages in 3.25 ms silicon)](docs/assets/imx219-isp-comparison.png)

*Identical live Sony IMX219 (`1640×1232` 10-bit `RG10`) frame captured on BeagleBone AI-64 (Yocto 6.18): raw linear Bayer demosaic (left) vs. TI VPAC0/VISS0 running all 8 hardware ISP stages in **3.25 ms** silicon time (right — OTF DPC, 2D LSC, Black Level + WB2, NSF4V denoise, GLBCE local WDR, 6×6 FlexCFA, 3×3 D65 CCM + sRGB gamma LUT, and 5×5 EE).*

---

## What You Need

- **Board:** BeagleBone AI-64 (TDA4VM / J721E GP) + microSD card + Ethernet/SSH
- **Cameras *(demo sensors — V4L2 M2M ISP is sensor-agnostic)*:**
  - **CSI0:** Sony **IMX219** (Raspberry Pi Camera v2, 2-lane, 10-bit `1640×1232` `RG10`)
  - **CSI1 *(optional)*:** Sony **IMX477** 12.3 MP (Arducam B0242/B0240 HQ Camera, 4-lane @ `1050 MHz` / `8.4 Gbps` — all 6 Sony flyer modes verified on silicon: `4056×3040` 10-bit @ **60.7 fps** & 12-bit `RG12` @ **40.0 fps**, `4056×2288` @ **80.1 fps**, `2028×1520` @ **180.6 fps**, `2028×1128` @ **240.0 fps**, `1348×750` @ **351.5 fps**, all live-switchable in the VPAC0 web UI) **or** ST **VD66GY** color global shutter (STEVAL-66GYMAI1 on PCB4188D, 2-lane, 10-bit `1120×1360` `BA10`)
  - *Single-camera or bring-your-own sensor:* Running only an IMX219 on CSI0 works out of the box (pass `--csi1 imx477` or `--csi1 vd66gy` to `install-beagle.sh` / `setup-cameras.sh`; the viewer serves whichever sensors probe). You can also feed any other raw Bayer CSI sensor or offline `.raw` buffer directly into `/dev/videoN` via V4L2 M2M (`tools/vpac_isp/vpac_m2m.py`).
- **Host PC tools:** `gcc-arm-none-eabi` (or Zephyr SDK) to compile the ~35 KB R5F firmware ELF on Debian, or `podman`/`docker` for Yocto.
- **Board prerequisites (Debian):** Official BeagleBoard Debian 13.8 (`v7.3-k3`) ships matching kernel headers (`/lib/modules/$(uname -r)/build`), `gcc`, `cpp`, `make`, and `curl`. Internet access is needed on first install so `setup-cameras.sh` can fetch mainline `vd56g3.c`.

---

## Quick Start

Pick your Linux 7.3 OS path:

| | Debian 13.8 (`v7.3-k3`) | Yocto Poky 7.3 (`platform/yocto/`) |
| --- | --- | --- |
| **Best for** | Fast setup, `apt`, on-board driver iteration | Minimal ~95 MiB reproducible `.wic.xz` appliance image |
| **First-time build** | ~2 min (R5F ELF on PC + `.ko` on board) | **~3 hours, ~150 GB disk** (minutes with shared `DL_DIR`/`SSTATE_DIR`) |
| **Login** | Non-root user (`sysconf.txt`); use `sudo` | Passwordless `root` SSH *(bench network only; set `passwd`)* |
| **Pre-installed** | Installed persistently by `install-beagle.sh` | Overlays, `imx219` + `imx477` + `vd56g3`, `cma=256M`, R5F FW, drivers, OpenCV, `ai64-dual-cam-web` |

| **4-lane IMX477 10-bit, VISS0 + MSC0, web viewer, `ai64-capture` YUV** | Yes | Yes |
| **Hardware H.264 (`vxe-enc.ko`, `vxe384.dtbo`)** | Not installed (no Debian package or test yet) | Yes |
| **12-bit `RG12` capture** | No (needs the RAW12 CSI2RX kernel patch); the web UI hides the mode | Yes |

> **Rule of thumb:** Use **Debian + Option 1 (R5F)** to get live hardware ISP running in minutes without touching eMMC. Pick **Yocto** for a single-flash image, and **Option 2 (Pure Linux A72)** only if you must keep `mcu2_0` free for another real-time task.

### Debian 13.8 (`v7.3-k3`) *(Persistent One-Script Install)*

Flash [BeagleBone AI-64 Debian 13.8 IoT, v7.3 k3](https://www.beagleboard.org/distros/bbai64-debian-13-8-2026-11-24-iot-v7-3-x-k3), then build the R5F firmware on your PC and run `install-beagle.sh` on the board:

```bash
# 1. On your host PC (requires gcc-arm-none-eabi): clone and build the R5F firmware
git clone https://github.com/kevinacahalan/BeagleBoneAI64-isp-demo.git
cd BeagleBoneAI64-isp-demo
make -C firmware/vpac_viss_r5f
scp firmware/vpac_viss_r5f/j7-main-r5f0_0-fw USER@BOARD:/tmp/

# 2. On the BeagleBone AI-64: clone, install runtime/build deps, and run persistent installer
git clone https://github.com/kevinacahalan/BeagleBoneAI64-isp-demo.git
cd BeagleBoneAI64-isp-demo
sudo apt-get update && sudo apt-get install -y \
  python3-numpy python3-opencv v4l-utils device-tree-compiler build-essential curl libjpeg-dev
sudo ./platform/beagle-linux/scripts/install-beagle.sh --fw /tmp/j7-main-r5f0_0-fw
sudo reboot

# 3. After reboot: verify VPAC0 hardware ISP is active and launch the web viewer
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
# Expected: frames_ok=0 frames_err=0 ... utc=[0,1] cq=[744,745] msc_ok=0 msc_err=0 ... msc_utc=[3,4]
ai64-dual-cam-web
```

- Pass `--csi1 imx477` or `--csi1 vd66gy` to select the CSI1 sensor overlay/driver (default: keep the sensor already enabled, else IMX477), and `--enable-web` to auto-start `dual-cam-web.service` on boot. *(Kernel upgrades require re-running `install-beagle.sh` to rebuild `ti_vpac_viss_r5f.ko` and out-of-tree camera modules against the new kernel.)*

### Yocto Poky 7.3 *(Single-Flash Image)*

```bash
# 1. On your host PC (first build ~3 h / ~150 GB; pass DL_DIR & SSTATE_DIR to reuse cache)
git clone https://github.com/kevinacahalan/BeagleBoneAI64-isp-demo.git
cd BeagleBoneAI64-isp-demo
wget -O kas-container https://raw.githubusercontent.com/siemens/kas/5.5/kas-container
chmod +x kas-container
KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml

# 2. Flash to microSD (verify /dev/sdX with lsblk first)
xz -dc platform/yocto/build/deploy-ti/images/beaglebone-ai64/ai64-camera-image-beaglebone-ai64.rootfs.wic.xz \
  | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress

# 3. On the booted board (SSH as root; vpac-viss-r5f.service starts VPAC0 automatically)
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
# Expected: frames_ok=0 frames_err=0 ... utc=[0,1] cq=[744,745] msc_ok=0 msc_err=0 ... msc_utc=[3,4]
ai64-dual-cam-web
```

Open **`http://<board-ip>:8080/`** in your browser for live video, per-camera tuning sliders, one-click 64×64 flat-field LSC calibration, sensor controls, and lossless PNG snapshots.

> **Network note:** The web viewer binds `0.0.0.0:8080` with no authentication (and runs as `root` if enabled via `dual-cam-web.service`) — keep it on a trusted LAN.

See [`docs/OS_SETUP.md`](docs/OS_SETUP.md) for manual flashing, cache reuse, and side-by-side Debian/Yocto silicon verification.

---

## Live Silicon Performance

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/isp-bench-dark.svg">
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/isp-bench-light.svg">
  <img alt="Live BeagleBone AI-64 Silicon Benchmark: VPAC0/VISS0 Hardware ISP vs Cortex-A72 Software ISP" src="docs/assets/isp-bench-dark.svg">
</picture>

- **Hardware ISP vs. live FPS:** VISS0 executes 7 pixel stages by default (OTF DPC, 2D LSC, WB2, NSF4V, 6×6 FlexCFA, FlexCC 3×3 CCM + 513-pt LUT, 5×5 EE; plus optional GLBCE WDR at +15 µs for all 8 stages) and H3A 8×6 AE/AWB stats in **3.24 ms** silicon time (`1640×1232`). VISS0 (`PIPE0`) and MSC0 (`PIPE1`) use disjoint SL2 SRAM regions and execute **concurrently** on both Option 1 (R5F) and Option 2 (Pure Linux A72).
- **Zero-copy local recording (`ai64-capture`, Pure Linux A72 + VXE384MP2 on Linux 7.3.5, 4-lane IMX477 @ 1050 MHz):** 1,000 frames per figure, measured with the sensor slowed to just below the pipeline's speed so that no frame is skipped or damaged. If the sensor runs faster than the pipeline, `ai64-capture` skips the frames it cannot use and reports possibly damaged ones as `bad_frames`.
  - **4K UHD YUV (VPAC0 VISS0 / VISS0‖MSC0):** `4056×2288` `NV16` @ **68.00 fps** (`14.59 ms` HW); `4056×2288 → 3840×2160` `NV12` @ **45.74 fps** (`14.59 ms` VISS0 ‖ `21.69 ms` MSC0 w/ 2× UV stride-doubling, bit-exact chroma `UV row_diff=0.0000`); `4056×3040` 12.3 MP `NV16` @ **51.43 fps**.
  - **1080p YUV (VPAC0 VISS0 / VISS0‖MSC0):** `2028×1128` `NV16` @ **239.82 fps** (`3.69 ms` HW, limited by the sensor); `2028×1128 → 1920×1080` `NV12` @ **180.89 fps** (`5.44 ms` MSC0).
  - **Hardware H.264 (VXE384MP2 `vxe-enc.ko`):** `2028×1128 → 1920×1080` @ **58.09 fps** (zero-copy DMABUF, exact `1920×1080`); 4K-oversampled `4056×2288 → 1920×1080` @ **44.71 fps** (`43.45 fps` over a 3-minute run); max-res 3.1 MP `4056×3040 → 2048×1536` @ **33.61 fps**; simultaneous dual-camera web H.264 recording on Pipe 0 + Pipe 1 at `30.0 + 24.0 fps` (`csi0` + `csi1`). A camera that is recorded and watched live at the same time drops to about `22–24 fps`, because its scaler, H.264 and JPEG steps run one after another; only recording or only watching keeps the full rate. *(J721E's VXE384MP2 silicon caps at `2048×2048` max for H.264 encode — VXD384 is 4K60 decode; for full 4K UHD recording on J721E, use `ai64-capture --mode nv16` / `--mode nv12`.)*
- **Full-res BGR throughput:** On Yocto 6.18 with cacheable `V4L2_MEMORY_FLAG_NON_COHERENT` capture buffers, `1640×1232 → BGR8` runs in **9.96 ms (100.3 FPS)** — **8.7× faster** than single-threaded OpenCV/NumPy software ISP (`86.91 ms`, `cv2.setNumThreads(1)`) in the same run.

Deep dives: [`docs/VPAC_ISP_COMPARISON.md`](docs/VPAC_ISP_COMPARISON.md) (3-way benchmarks, reproduction commands, 13 V4L2 controls, silicon register quirks) · [`docs/CAMERAS.md`](docs/CAMERAS.md) (CSI0/CSI1 bring-up) · [`docs/OS_SETUP.md`](docs/OS_SETUP.md) (Debian vs. Yocto).

---

## Driver Architecture: Option 1 vs. Option 2

Both options compile the same OS-independent hardware engine (`drivers/vpac_viss/vpac_viss_hw.c`), expose standard V4L2 M2M `/dev/videoN` devices (`MMAP` + zero-copy `DMABUF`), and produce bit-identical output frames:

| | **Option 1 *(Recommended)*: Bare-Metal R5F (`mcu2_0`)** | **Option 2 *(Advanced)*: Pure Linux A72** |
| --- | --- | --- |
| **Stock unmodified `sysfw.itb`?** | **Yes** (survives eMMC/U-Boot upgrades) | **No** — requires patching eMMC `sysfw.itb` |
| **Hardware blocks exposed** | **VISS0 + H3A + MSC0** (concurrent, 2 V4L2 M2M devices) | **VISS0 + H3A + MSC0** (concurrent, 2 V4L2 M2M devices, `UTC1 ch 48..52`) |
| **Debian zero-copy VISS0 (`1640×1232`)** | `3.40 ms` (`3.18 ms` silicon, `+0.17 ms` IPC) | `3.25 ms` (`3.20 ms` silicon) |
| **Linux 7.3 concurrent 4K `NV16` / `NV12`** | `67.5` / `45.7 fps` | **`68.0`** / `45.7 fps` |
| **Verified soak maturity** | **6.1M+ live dual-cam frames** (`0` errors) | **8,000-frame** 4K→1080p H.264 run and 200,000+ test frames compared bit for bit (`0` errors, `5c00000.r5f` offline) |
| **When to pick it** | Default for daily use, zero bootloader edits | When `mcu2_0` must stay free for another real-time workload (0 R5F firmware) |

```mermaid
flowchart TB
  APP["tools/dual_cam_web & V4L2 M2M Clients (DMABUF / MMAP)"]

  subgraph Opt1["Option 1 (Recommended · Stock sysfw.itb)"]
    K1["drivers/vpac_viss_r5f<br/>ti_vpac_viss_r5f.ko"]
    R5["firmware/vpac_viss_r5f<br/>~35 KB Bare-Metal R5F (mcu2_0)<br/>SHM 0xA2000000 · UTC1 ch 0..4"]
    K1 <-->|"Non-cacheable doorbell"| R5
  end

  subgraph Opt2["Option 2 (Advanced · Patched eMMC sysfw.itb)"]
    K2["drivers/vpac_viss_linux<br/>ti_vpac_viss.ko<br/>Direct A72 TISCI · UTC1 ch 48..52"]
  end

  ENG["Shared OS-Independent HW Engine<br/>drivers/vpac_viss/vpac_viss_hw.{h,c}"]
  HW["J721E VPAC0 Silicon<br/>VISS0 (8-Stage ISP + H3A) · MSC0 (5-Tap Scaler) · HTS · DRU1"]

  APP --> K1
  APP --> K2
  R5 --> ENG
  K2 --> ENG
  ENG --> HW
```

---

## `sysfw.itb` & the eMMC Boot Trap (Option 2 Only)

Stock TI `sysfw.itb` assigns all 96 `VPAC_TC0/TC1` External UTC DMA channels (`172..267`) to `MAIN_0_R5_0` (`host 35`) and **0** to Linux A72 (`host 12`), so DMSC rejects Option 2's A72 DMA setup. [`tools/vpac_isp/patch_sysfw_rm.py`](tools/vpac_isp/patch_sysfw_rm.py) splits `rm-cfg.bin` in-place (preserving its exact 3,710-byte size): `host 35` keeps `172..251` and `host 12` gets `252..267` (`UTC1 ch 48..63`).

> [!WARNING]
> **Patch eMMC (`/dev/mmcblk0p1`), not just microSD:** Without holding the `BOOT` button, J721E ROM loads `tiboot3.bin` from onboard **eMMC partition 1 (`/dev/mmcblk0p1`)**, and the R5 SPL inside it loads `sysfw.itb` from that same eMMC partition before U-Boot ever scans microSD. Patching only `/boot/firmware/sysfw.itb` on microSD has no effect while eMMC is bootable. Always save `sysfw.itb.stock` first. **Recovery if unbootable:** hold the `BOOT` button while powering on with a bootable microSD card, then mount `/dev/mmcblk0p1` and restore `sysfw.itb.stock`.

See [`docs/SYSFW.md`](docs/SYSFW.md) for the byte-level `rm-cfg.bin` format, complete Debian & Yocto Option 2 commands (including freeing `mcu2_0` from `auto_boot`), and recovery steps.

---

## Reference & Repository Map

Handing this repo to an AI coding agent? Point it at [`AGENTS.md`](AGENTS.md) first (verified J721E address/SL2 table, UTC channel ownership, symptom → cause table, and build commands).

| If you need… | Read / Path |
| --- | --- |
| **AI agent cheat sheet** (addresses, UTC ownership, symptom → cause) | [`AGENTS.md`](AGENTS.md) |
| **J721E silicon register quirks** (PSI-L UTC, TR9, GLBCE, EE, R5F MPU) | [`docs/VPAC_ISP_COMPARISON.md` §3](docs/VPAC_ISP_COMPARISON.md#3-hardware-architecture--j721e-silicon-discoveries) |
| **Shared VPAC0/VISS0 + H3A + MSC0 + DRU1 register engine** | [`drivers/vpac_viss/`](drivers/vpac_viss/) |
| **Option 1 bare-metal R5F firmware & Linux V4L2 M2M frontend** | [`firmware/vpac_viss_r5f/`](firmware/vpac_viss_r5f/), [`drivers/vpac_viss_r5f/`](drivers/vpac_viss_r5f/) |
| **Option 2 pure Linux A72 driver & `sysfw.itb` patcher** | [`drivers/vpac_viss_linux/`](drivers/vpac_viss_linux/), [`docs/SYSFW.md`](docs/SYSFW.md) |
| **Dual CSI & VXE384 overlays (`imx219`, `imx477`, `vd66gy`, `vxe384`)** | [`platform/beagle-linux/`](platform/beagle-linux/), [`docs/CAMERAS.md`](docs/CAMERAS.md) |
| **Yocto Poky 7.3 image (`kas` + `meta-ai64` camera & `ti-vxe-enc` recipes)** | [`platform/yocto/`](platform/yocto/), [`docs/OS_SETUP.md`](docs/OS_SETUP.md) |
| **Zero-copy C recorder (`ai64-capture`), Python V4L2 M2M client & benchmarks** | [`tools/vpac_isp/`](tools/vpac_isp/), [`tools/gen_charts.py`](tools/gen_charts.py) |
| **Live web viewer (concurrent VPAC0 + NEON JPEG + VXE384 H.264 recording)** | [`tools/dual_cam_web/`](tools/dual_cam_web/) |

*Bench automation tip:* For hands-free driver/firmware iteration, add a **USB power relay** (recovers kernel hangs or bad boot edits), an **SD-MUX / SDWire3** (switches microSD between PC and board for unattended reflashing), and a **3.3 V UART on `ttyS2`** (captures SPL `sysfw.itb` and early overlay logs); `local-info/` is git-ignored for local bench scripts and board IPs.

---

## Credits & License

Originally spun out from Kevin Cahalan's BeagleBone AI-64 bring-up work ([`BeagleBoneAI64-linux-zephyr-pru-c7x-c66x-demo`](https://github.com/kevinacahalan/BeagleBoneAI64-linux-zephyr-pru-c7x-c66x-demo)).

MIT (userspace, firmware, scripts, docs) and GPL-2.0-only / dual GPL-2.0 OR MIT (Linux kernel drivers, device-tree overlays, and BitBake patch) — see [`LICENSE`](LICENSE).
