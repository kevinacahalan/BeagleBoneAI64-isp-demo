# BeagleBoneAI64-isp-camera-demo

Open-source **TI J721E (TDA4VM) VPAC0/VISS0 + H3A + MSC0** hardware Image Signal Processor (ISP) drivers, minimal bare-metal Cortex-R5F firmware, dual MIPI CSI-2 camera overlays, and a live tuning web viewer for the **BeagleBone AI-64** — with **zero TI OpenVX, zero TIOVX, zero FreeRTOS, and zero Vision Apps**.

This repository is designed for two audiences:
1. **Builders who want a working hardware ISP fast** on BeagleBone AI-64 (Debian 6.18 or Yocto Poky 6.18) with copy-paste setup and live dual-camera streaming.
2. **Engineers and AI coding agents using this repo as a hardware reference** for programming J721E `VPAC0/VISS0`, `H3A`, `MSC0`, `VPAC_HTS`, `VPAC0_DRU1` (`VPAC_TC1` External UTC), bare-metal `mcu2_0` R5F, `sysfw.itb` RM patching, and dual CSI-2 bring-up directly from registers.

---

## Fast-Path Quick Start (Get Your ISP Running)

Most users should use **Option 1 (Bare-Metal R5F `mcu2_0` + Linux V4L2 M2M)** — it runs on **100% stock unmodified `sysfw.itb`** (no eMMC bootloader changes), supports both **VISS0** and **MSC0**, and delivers the same `~3.18 ms` silicon speed (`~310 FPS` capacity, `~3%` A72 CPU).

Pick your Linux 6.18 OS path:

### Path A: BeagleBoard Debian 6.18 *(Fastest for interactive development)*

Flash [BeagleBone AI-64 Debian 13.7 IoT, v6.18 k3](https://www.beagleboard.org/distros/bbai64-debian-13-7-2026-10-09-iot-v6-18-x-k3), then:

```bash
# 1. On your host PC (requires gcc-arm-none-eabi or Zephyr SDK): build the bare-metal R5F firmware
make -C firmware/vpac_viss_r5f
scp firmware/vpac_viss_r5f/j7-main-r5f0_0-fw USER@BOARD:/tmp/

# 2. On the BeagleBone AI-64: install CSI0/CSI1 overlays + mainline vd56g3.ko + R5F firmware, then reboot
sudo ./platform/beagle-linux/scripts/setup-cameras.sh
sudo cp /tmp/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw
sudo reboot

# 3. After reboot: build & load the V4L2 M2M driver and start the live web viewer
make -C drivers/vpac_viss_r5f
sudo modprobe v4l2-mem2mem videobuf2-dma-contig
RPROC=$(ls -d /sys/bus/platform/devices/5c00000.r5f/remoteproc/remoteproc* | head -n1)
echo start | sudo tee "$RPROC/state"
sudo insmod drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko
cat /sys/devices/platform/ti-vpac-viss-r5f/stats

sudo apt-get install -y python3-numpy python3-opencv v4l-utils
./tools/dual_cam_web/run.sh
```

### Path B: Custom Yocto Poky 6.18 Image (`platform/yocto/`) *(Single-flash appliance image)*

Builds a minimal ~95 MiB `.wic.xz` SD image (`ai64-camera-image`) with both CSI overlays, in-tree `imx219` + `vd56g3` drivers, split-mode R5F stop/restart kernel patch, `/lib/firmware/j7-main-r5f0_0-fw`, `ti_vpac_viss_r5f.ko` (auto-started via `vpac-viss-r5f.service`), `ti_vpac_viss.ko`, headless OpenCV, and `ai64-dual-cam-web` pre-installed:

```bash
# On your host PC: build the self-contained image
wget -O kas-container https://raw.githubusercontent.com/siemens/kas/5.5/kas-container
chmod +x kas-container
KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml

# Flash to microSD (verify /dev/sdX with lsblk first)
xz -dc platform/yocto/build/deploy-ti/images/beaglebone-ai64/ai64-camera-image-beaglebone-ai64.rootfs.wic.xz \
  | sudo dd of=/dev/sdX bs=4M conv=fsync status=progress

# On the booted board (SSH as root): VPAC0 VISS0+MSC0 is already up via vpac-viss-r5f.service
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
ai64-dual-cam-web
```

Open **`http://<board-ip>:8080/`** in your browser for side-by-side live CSI0 IMX219 + CSI1 VD66GY streaming, live ISP tuning sliders, one-click 2D flat-field LSC calibration, sensor controls, and lossless PNG snapshots.

See [`docs/OS_SETUP.md`](docs/OS_SETUP.md) for the full Debian vs. Yocto setup guide and cache reuse tips.

---

## Choosing a VPAC ISP Driver Architecture (Option 1 vs. Option 2)

Both drivers share the exact same OS-independent hardware programming engine ([`drivers/vpac_viss/vpac_viss_hw.{h,c}`](drivers/vpac_viss/vpac_viss_hw.c)), expose the same standard V4L2 M2M `/dev/videoN` API (`MMAP` + zero-copy `DMABUF`, 13 live V4L2 controls), and produce **100% bit-for-bit SHA256 identical** output frames:

| | **Option 1 *(Recommended)*: Bare-Metal R5F `mcu2_0` + Linux Frontend** | **Option 2 *(Advanced)*: Pure Linux A72 Driver** |
| --- | --- | --- |
| **Components** | `firmware/vpac_viss_r5f/j7-main-r5f0_0-fw` (~22.5 KB ELF) + `drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko` | `drivers/vpac_viss_linux/ti_vpac_viss.ko` (zero R5F firmware) |
| **Stock unmodified `sysfw.itb`?** | **Yes** (survives eMMC/U-Boot/OS upgrades untouched) | **No** — requires patching `rm-cfg.bin` in eMMC `sysfw.itb` (see below) |
| **Hardware blocks exposed** | **VISS0 + H3A + MSC0** (`/dev/videoN` VISS0 + `/dev/videoN+1` MSC0) | **VISS0 + H3A** (`/dev/videoN` VISS0) |
| **VISS0 Silicon Time (`1640×1232` `RG10`)** | **3.18 ms** (`3.40 ms` zero-copy M2M, **293.7 FPS**, **2.9% A72 CPU**) | **3.20 ms** (`3.25 ms` zero-copy M2M, **307.2 FPS**, **3.1% A72 CPU**) |
| **Full-Res `1640×1232 → BGR8` (OpenCV)** | **26.30 ms (`38.0 FPS`, `4.5×` vs A72 SW ISP)** | **25.79 ms (`38.8 FPS`, `4.6×` vs A72 SW ISP)** |
| **When to pick it** | Daily use, production images, dual-camera VISS0+MSC0, zero bootloader risk | When `mcu2_0` must remain completely free for another real-time workload |

Full 3-way silicon benchmarks (including A72 software ISP baselines and long-run soak results) are in [`docs/VPAC_ISP_COMPARISON.md`](docs/VPAC_ISP_COMPARISON.md).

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

---

## Deep Dive: Why `sysfw.itb` Matters (Option 2 & the eMMC Boot Trap)

If you use **Option 1 (Bare-Metal R5F `mcu2_0`)**, you do **not** need to touch `sysfw.itb` at all.

If you want to use **Option 2 (Pure Linux A72 `ti_vpac_viss.ko`)**, here is exactly why TI's stock `sysfw.itb` blocks A72 access to VPAC0 DMA, what [`tools/vpac_isp/patch_sysfw_rm.py`](tools/vpac_isp/patch_sysfw_rm.py) modifies, and the **eMMC vs. microSD gotcha** that trips people up on BeagleBone AI-64:

### 1. Why stock `sysfw.itb` blocks A72 from driving VPAC0 DMA
VPAC0/VISS0 moves pixels between DDR and internal SL2 SRAM via **`VPAC0_DRU1` (`VPAC_TC1` External UTC)**. On TI K3 SoCs (J721E), every UDMA External UTC channel and ring is owned by a specific TISCI host ID configured in **`rm-cfg.bin`** inside the `sysfw.itb` FIT image at boot:
- Stock TI J721E GP `rm-cfg.bin` assigns **all 96** `VPAC_TC0`/`VPAC_TC1` External UTC channels & rings (`172..267`, resource types `0x34C4` `RA_UDMAP_TX_EXT` and `0x350E` `UDMAP_TX_ECHAN`) to **`MAIN_0_R5_0` (`host 35`)** and **0** to **Linux A72 (`host 12`)**.
- Because `host 12` owns zero VPAC UTC channels, DMSC/SYSFW rejects TISCI `RM_UDMAP_TX_CH_CFG`, `RM_RING_CFG`, and `RM_PSIL_WRITE` calls from Linux A72.

### 2. What `tools/vpac_isp/patch_sysfw_rm.py` changes
`patch_sysfw_rm.py` modifies `rm-cfg.bin` directly inside `sysfw.itb` **without rebuilding U-Boot, TF-A, or TI SDK**:
- Parses the `sysfw.itb` FIT image via `dtc`, locates the `rm-cfg.bin` binary blob, and validates its TISCI headers (`host_cfg` magic `0x4C41`, `resasg` magic `0x7B25`).
- Splits `MAIN_0_R5_0` (`host 35`)'s 96-channel allocation (`172..267`) for both `0x34C4` and `0x350E`:
  - **`MAIN_0_R5_0` (`host 35`) keeps 80 channels (`172..251`)** — all 32 `VPAC_TC0` + 48 `VPAC_TC1` channels, so Option 1 (R5F `mcu2_0`) still works unchanged on the same board!
  - **`HOST_A72_LINUX` (`host 12`) receives 16 `VPAC_TC1` NRT channels (`252..267`, i.e. `UTC1 ch 48..63`)** — enough for Option 2 (`ti_vpac_viss.ko`).
- Consumes two zero-length (`num == 0`) placeholder entries in the resource table so `rm-cfg.bin` keeps its **exact original byte length (3,710 bytes, 418 entries)**, then patches the bytes **in-place** inside `sysfw.itb` — preserving every FIT offset, alignment, and padding byte-for-byte. *(Applies to J721E GP silicon; HS-FS/HS-SE signed FIT images require re-signing.)*

### 3. Critical BeagleBone AI-64 Gotcha: Patch the **eMMC** Copy (`/dev/mmcblk0p1`)!
On a standard BeagleBone AI-64 (when you do **not** hold the `BOOT` button during power-on):
1. The J721E ROM bootloader loads **`tiboot3.bin`, `sysfw.itb`, `tispl.bin`, and `u-boot.img` from onboard eMMC (`/dev/mmcblk0p1`) FIRST**.
2. `tiboot3.bin` loads `sysfw.itb` and sends `rm-cfg.bin` to DMSC during early SPL — **before U-Boot ever scans the microSD card**.
3. U-Boot then scans microSD (`/dev/mmcblk1p1`) for `/extlinux/extlinux.conf`, kernel, DTB, and overlays.

**Result:** If you only patch `/boot/firmware/sysfw.itb` on your microSD card while eMMC still has bootable firmware, **your patch is completely ignored at boot!** You must patch `/dev/mmcblk0p1/sysfw.itb` (always keeping a `sysfw.itb.stock` backup), *or* boot with `BOOT` held so ROM loads `tiboot3.bin` + `sysfw.itb` from microSD:

```bash
# On the BeagleBone AI-64 (keep a permanent stock backup!):
sudo mkdir -p /mnt/emmc_boot
sudo mount /dev/mmcblk0p1 /mnt/emmc_boot
sudo cp -n /mnt/emmc_boot/sysfw.itb /mnt/emmc_boot/sysfw.itb.stock
python3 tools/vpac_isp/patch_sysfw_rm.py /mnt/emmc_boot/sysfw.itb.stock /tmp/sysfw.itb.patched
sudo cp /tmp/sysfw.itb.patched /mnt/emmc_boot/sysfw.itb
sync && sudo umount /mnt/emmc_boot
sudo reboot

# To restore stock sysfw.itb at any time:
# sudo mount /dev/mmcblk0p1 /mnt/emmc_boot && sudo cp /mnt/emmc_boot/sysfw.itb.stock /mnt/emmc_boot/sysfw.itb && sync && sudo umount /mnt/emmc_boot
```

---

## AI Agent & Hardware Reference Map

If you (or an AI coding agent) are using this repository as a reference for TI J721E / TDA4VM ISP, CSI-2, or bare-metal R5F bring-up, start with these exact files:

| Topic | Authoritative File(s) | Key Hardware Truths Inside |
| --- | --- | --- |
| **VPAC0/VISS0 + H3A + MSC0 + HTS + DRU1 Register Engine** | [`drivers/vpac_viss/vpac_viss_hw.h`](drivers/vpac_viss/vpac_viss_hw.h), [`drivers/vpac_viss/vpac_viss_hw.c`](drivers/vpac_viss/vpac_viss_hw.c) | OS-independent register programming for RAWFE (PWL3 single-exposure, OTF DPC, 64×64 2D LSC, WB2), H3A 8×6 in SL2 (`+0x30000`), NSF4V, GLBCE (`AUTOSIZE=0`, `FILT_DONE` pclk pulse), FlexCFA, FlexCC (3×3 CCM, 513-pt gamma/contrast LUT, BT.601 saturation), FCP EE (12-bit MSB shift alignment), LSE Frame Mode (`28`-line SL2 input / `8`-line output ring), MSC0 5-tap 32-phase scaler (`16`-line in / `8`-line out SL2 guard band preventing `x=128` overwrite race), and DRU1 Type-9 3D TRs |
| **Bare-Metal Cortex-R5F (`mcu2_0`) Startup, MPU, TISCI & UTC** | [`firmware/vpac_viss_r5f/start.S`](firmware/vpac_viss_r5f/start.S), [`firmware/vpac_viss_r5f/main.c`](firmware/vpac_viss_r5f/main.c), [`firmware/vpac_viss_r5f/linker.ld`](firmware/vpac_viss_r5f/linker.ld) | ATCM (`0x00000000`) MPU setup lifting XN on DDR `0xA2200000`, mapping `0xA2000000` SHM Normal Non-Cacheable and `0x0F000000`/`0x30000000` Strongly-Ordered; raw Secure Proxy TISCI calls; External UTC PSI-L activation (`DRU1_CHNRT_CFG=BIT(19)`, `PSILCFG_REG_ENABLE` + `PSILCFG_REG_RT_ENABLE` on `0x4840 + utc_ch`, **not** `RM_PSIL_PAIR`); `0x31F81000` mailbox `RP_MBOX_SHUTDOWN` (`0xFFFFFF14` → `0xFFFFFF15`) handshake |
| **R5F ↔ Linux Shared-Memory IPC Contract** | [`drivers/vpac_viss/vpac_r5f_ipc.h`](drivers/vpac_viss/vpac_r5f_ipc.h), [`drivers/vpac_viss_r5f/ti_vpac_viss_r5f.c`](drivers/vpac_viss_r5f/ti_vpac_viss_r5f.c) | Non-cacheable doorbell struct at `0xA2000000`, V4L2 M2M registration for both VISS0 (`ti-vpac-viss-r5f`) and MSC0 (`ti-vpac-msc-r5f`), 13 V4L2 controls + `VPAC_CID_LSC_TABLE` (`0x00981905`) + `VPAC_CID_H3A_STATS` (`0x00981906`) |
| **Pure Linux A72 VPAC0/VISS0 Driver** | [`drivers/vpac_viss_linux/ti_vpac_viss.c`](drivers/vpac_viss_linux/ti_vpac_viss.c), [`tools/vpac_isp/patch_sysfw_rm.py`](tools/vpac_isp/patch_sysfw_rm.py) | Direct A72 TISCI + DRU1 + V4L2 M2M implementation + in-place `sysfw.itb` `rm-cfg.bin` channel splitter |
| **Dual CSI-2 Overlays & Pinmux / Polarity Quirks** | [`platform/beagle-linux/overlays/`](platform/beagle-linux/overlays/), [`docs/CAMERAS.md`](docs/CAMERAS.md) | Why overlays must not re-request `csi0/1_gpio_pins_default`; PCB4188D `lane-polarities = <1 1 1>;` for ST VD66GY; IMX219 (`main_i2c5`) & VD66GY (`main_i2c1`) DT wiring |
| **V4L2 Capture, Multi-Stream CSI2RX & Zero-Copy DMABUF** | [`tools/dual_cam_web/v4l2_capture.py`](tools/dual_cam_web/v4l2_capture.py), [`tools/vpac_isp/vpac_m2m.py`](tools/vpac_isp/vpac_m2m.py), [`tools/dual_cam_web/server.py`](tools/dual_cam_web/server.py) | Automatic discovery for both mainline `j721e-csi2rx` (Debian) and TI multi-stream `*.ticsi2rx context 0` (Yocto `linux-ti-staging`); zero-copy `VIDIOC_EXPBUF` → `V4L2_MEMORY_DMABUF` chaining (`CSI2RX → VISS0 NV16 → MSC0 NV12`); `V4L2_MEMORY_FLAG_NON_COHERENT` cacheable capture buffers |
| **Yocto Poky 6.18 Camera/ISP Layer** | [`platform/yocto/kas/ai64-poky.yml`](platform/yocto/kas/ai64-poky.yml), [`platform/yocto/layers/meta-ai64/`](platform/yocto/layers/meta-ai64/) | `TI_PREFERRED_BSP = "ti-6_18"`, `KERNEL_CONFIG_FRAGMENTS` for `vd56g3` + `imx219`, split-mode R5F stop/restart kernel patch, `gcc-arm-none-eabi-native` R5F firmware recipe, headless `opencv` `PACKAGECONFIG`, `BAD_RECOMMENDATIONS += "ti-eth-fw-j721e"` |

---

## Repository Layout

```text
drivers/
├── vpac_viss/                Shared OS-independent J721E VPAC0/VISS0 + H3A + MSC0 + DRU1 HW engine & R5F IPC header
├── vpac_viss_r5f/            Option 1 (Recommended): Linux V4L2 M2M frontend for bare-metal R5F firmware (ti_vpac_viss_r5f.ko)
└── vpac_viss_linux/          Option 2 (Advanced): Pure Linux A72 V4L2 M2M driver (ti_vpac_viss.ko)

firmware/
└── vpac_viss_r5f/            ~22.5 KB bare-metal Cortex-R5F mcu2_0 firmware (j7-main-r5f0_0-fw)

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

## Suggested Bench Automation Setup

You only need a BeagleBone AI-64, a microSD card, cameras, and SSH to use this repo. If you iterate heavily on drivers/firmware or let an AI agent run automated hardware tests, a few bench tools make the loop hands-free:

- **USB-controlled power relay** inline with the board's 5 V supply: cleanly power-cycles the board after a kernel hang or bad boot edit.
- **USB SD card multiplexer (SD-MUX / SDWire3):** switches the microSD card between your host PC and the board under software control to reflash Debian or Yocto images unattended.
- **3.3 V USB-to-UART serial adapter** on `ttyS2` (`115200 8N1`): captures U-Boot SPL (`sysfw.itb` load), device-tree overlay errors, and early kernel logs.
- **Local bench notes (git-ignored):** `local-info/` is pre-listed in `.gitignore` for board IPs, SSH aliases, and bench scripts without committing personal setup details.

---

## License

MIT (userspace, firmware, scripts, docs) and GPL-2.0-only / dual GPL-2.0 OR MIT (Linux kernel drivers, device-tree overlays, and Yocto BitBake patch) — see [`LICENSE`](LICENSE).
