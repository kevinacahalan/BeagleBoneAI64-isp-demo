# TI J721E (TDA4VM) VPAC0/VISS0 Hardware ISP on BeagleBone AI-64: Pure Linux A72 vs Bare-Metal R5F (`mcu2_0`) vs Software ISP

This document compares two custom open-source hardware ISP implementations built and benchmarked head-to-head on live **Sony IMX219 (`1640×1232` 10-bit `RG10`)** frames on the **BeagleBone AI-64 (TDA4VM / J721E SR1.1 GP, Debian 13, Linux `6.18.55-arm64-k3-r59`)**, alongside the baseline Cortex-A72 software ISP — with **zero TI OpenVX / TIOVX / FreeRTOS / Vision Apps** and full coexistence with **dual CSI cameras (IMX219 + ST VD66GY)** and the **C7x DSP (`64800000.dsp`, `k3-j721e-beagleboneai64-c7x-ai.dtbo`)**.

---

## 1. Executive Verdict

**Yes — driving TI's VPAC0/VISS0 hardware ISP directly from Linux A72 is 100% possible**, and we built, proved, and benchmarked **both** clean architectures sharing the exact same OS-independent hardware engine (`drivers/vpac_viss/vpac_viss_hw.{h,c}`):

- **Option 1 — Pure Linux A72 V4L2 M2M Driver (`drivers/vpac_viss_linux/ti_vpac_viss.ko`)**
  - **Zero R5F firmware, zero remoteproc, zero RPMSG, zero OpenVX/TIOVX.**
  - Drives `VPAC0/VISS0`, `VPAC_HTS`, and `VPAC0_DRU1` (`VPAC_TC1` External UTC ch `48..49`) directly from ARM Cortex-A72.
  - Requires a 16-channel `rm-cfg.bin` patch in `sysfw.itb` (`tools/vpac_isp/patch_sysfw_rm.py`) because stock TI `sysfw.itb` assigns all 64 `VPAC_TC1` External UTC channels (`204..267`) to `MAIN_0_R5_0` (`host 35`) and `0` to Linux A72 (`host 12`).
- **Option 2 — Minimal Bare-Metal `mcu2_0` R5F Firmware + Linux V4L2 M2M Frontend (`firmware/vpac_viss_r5f/j7-main-r5f0_0-fw` + `drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko`)**
  - **Works on 100% stock unmodified `sysfw.itb`** (survives OS/U-Boot/sysfw upgrades untouched!).
  - **22.5 KB total bare-metal Cortex-R5F ELF** (`8.2 KB` code+rodata, zero FreeRTOS, zero OpenVX/TIOVX — ~900× smaller than TI's ~20 MB Vision Apps firmware!).
  - Uses `MAIN_0_R5_0`'s factory-owned `VPAC_TC1` channels `204..205` (`UTC1 ch 0..1`) and a tiny non-cacheable shared-memory doorbell mailbox at `0xA2000000` (stock `5c00000.r5f` reserved memory, completely disjoint from C7x `0xAC000000` / `0x880000000`).
  - Exposes the **exact same standard V4L2 M2M `/dev/videoN` API** (`RG10/GRBG → YUYV/UYVY`, `MMAP` & zero-copy `DMABUF`, standard V4L2 controls) as Option 1.

Both hardware options produce **100% bit-for-bit SHA256 identical** full-resolution `1640×1232` images (`39744fb91eda270e31c512109454f344c05ba2be2c4d1706b2bf31609a982576`), run the VISS0 silicon in **~3.18–3.20 ms (~310 FPS)** at **~3% A72 CPU**, and deliver full-resolution **6×6 FlexCFA demosaicing + RAWFE black-level/WB + calibrated 3×3 IMX219 D65 CCM + 513-entry hardware sRGB gamma LUT + hardware YUYV 4:2:2 packing**.

**Recommendation:**
- Use **Option 2 (Bare-Metal R5F `mcu2_0`)** for production/daily use on BeagleBone AI-64: identical silicon speed (`+0.15 ms` RPC overhead), identical pixel output, zero `sysfw.itb` modification, survives firmware updates, and is only 22.5 KB of auditable C/ASM. (Installed and enabled by default via `vpac-viss-r5f.service` on the board.)
- Use **Option 1 (Pure Linux A72)** when you want zero coprocessor involvement or want to leave `mcu2_0` completely free for another real-time workload and don't mind maintaining a patched `sysfw.itb`.

---

## 2. Head-to-Head Silicon Benchmark (`1640×1232` Live IMX219 `RG10`)

Measured on live BeagleBone AI-64 silicon (`dual-cam-web.service` paused during measurement for quiet A72 CPU baselines, 100 iterations per hardware test, 60 iterations SW preview, 30 iterations SW full-res, via `tools/vpac_isp/benchmark_isp.py`):

| Metric | A72 SW ISP (Half-Res `820×616`) | A72 SW ISP (Full-Res `1640×1232`) | Option 1: Pure Linux A72 VPAC0/VISS0 | Option 2: Bare-Metal R5F `mcu2_0` VPAC0/VISS0 |
|---|---|---|---|---|
| **VISS0 Silicon Time (`avg_hw_us`)** | N/A | N/A | **3.20 ms** (`3199 µs`) | **3.18 ms** (`3182 µs`) |
| **Zero-Copy V4L2 M2M (`RG10 → YUYV`)** | — | — | **3.25 ms** (`307.2 FPS`) | **3.40 ms** (`293.7 FPS`, `+174 µs` IPC) |
| **Latency p50 / p95 (Zero-Copy)** | 26.44 / 26.97 ms | 119.74 / 121.16 ms | **3.25 / 3.26 ms** | **3.40 / 3.42 ms** |
| **A72 CPU Usage (ISP Stage Only)** | 100.1% (1 core) / 50.6% sys | 99.5% (1 core) / 50.6% sys | **3.1% (1 core) / 4.7% sys** | **2.9% (1 core) / 3.0% sys** |
| **Full-Res `1640×1232` → `BGR8` (OpenCV)** | N/A (half-res only) | **119.65 ms** (`8.0 FPS`) | **25.79 ms** (`38.8 FPS`, **4.6× faster**) | **26.30 ms** (`38.0 FPS`, **4.5× faster**) |
| **Image Pipeline Quality** | 2×2 bin (¼ pixels), no CCM | OpenCV bilinear, no CCM | **Full-res 6×6 FlexCFA + 3×3 D65 CCM + 513-pt sRGB LUT** | **Identical (same SHA256)** |
| **Stock Unmodified `sysfw.itb`?** | Yes | Yes | **No** (requires `patch_sysfw_rm.py`) | **Yes** (verified live on stock `sysfw.itb`!) |
| **Coprocessor / Firmware Footprint** | None | None | **0 B** firmware (`ti_vpac_viss.ko` ~29 KB) | **22.5 KB ELF** (`8.2 KB` text+rodata, 0 RTOS) |
| **OpenVX / TIOVX / Vision Apps?** | None | None | **None** | **None** |
| **Dual CSI + C7x DSP Coexistence** | Yes | Yes | **Verified** | **Verified** (0xA2000000–0xA23FFFFF, disjoint from C7x) |
| **Long-Run Soak Stability** | — | — | 101 / 101 frames (0 err) | **180,712 / 180,712 live frames (~3 hr soak, 0 err, 3183 µs avg)** |

> **Key Bottleneck Note:** In `Zero-Copy + YUYV→BGR`, VPAC0/VISS0 finishes the entire `1640×1232` Bayer→YUYV pipeline in **3.2 ms**, while the remaining ~22.5 ms is ARM64 NEON reading 4 MB of uncached DMA `YUYV` and converting to `BGR8` for OpenCV/JPEG. Downstream pipelines that consume `YUYV` directly via `DMABUF` (e.g., hardware H.264/HEVC encoder, DSS display, or C7x DSP DMA) run at the full **~300 FPS / 3% A72 CPU** rate.

---

## 3. Hardware Architecture & J721E Silicon Discoveries

Both drivers share `drivers/vpac_viss/vpac_viss_hw.{h,c}` verbatim:

```
IMX219 CSI0 (/dev/video0, RG10 1640x1232)
   │  Zero-copy V4L2 DMABUF (VIDIOC_EXPBUF -> V4L2_MEMORY_DMABUF)
   ▼
VPAC0_DRU1 (VPAC_TC1 External UTC, Type-9 3D TR -> SL2 8-line circular buffer)
   │  HTS DMA0 -> HWA0 (5-line preload / 4-line postload for FlexCFA)
   ▼
VISS0 Pipeline:
   RAWFE (IN_CH0 -> PWL3 single-exp -> Black-Level -64 + WB2 U13Q9 10->12b + AWB)
     -> FlexCFA (6x6 sliding window S9Q8 Bayer -> 12-bit RGB)
     -> FlexCC  (3x3 IMX219 D65 CCM S12Q8 -> 513-entry 12-bit sRGB LUT -> BT.601 RGB2YUV 4:2:2)
     -> LSE     (IN_CH_SYNC_MODE=1 Frame Mode, OUT_CH2 YUYV422 MSB-aligned)
   │  HTS HWA0_PROD2 -> DMA242 (4-line circular SL2 buffer)
   ▼
VPAC0_DRU1 (VPAC_TC1 External UTC, Type-9 3D TR -> DDR YUYV 1640x1232)
```

Key J721E hardware quirks discovered and verified on live silicon:
1. **External UTC (`VPAC_TC1`) PSI-L Activation:** `TISCI_MSG_RM_PSIL_PAIR` is *not* used for External UTC channels (returns `-EINVAL`). Instead, configure `DRU1_CHNRT_CFG(j) = BIT_ULL(19)` (`OWNER = PSI-L`), configure `TX_ECHAN` (`3RDP_PBRR`, `fetch_size=16`, `credit=3`, `burst=128B`), and write `BIT(31)` to `PSILCFG_REG_ENABLE (0x0002)` and `PSILCFG_REG_RT_ENABLE (0x0408)` on PSI-L thread `0x4840 + utc_ch` via `TISCI_MSG_RM_PSIL_WRITE (0x1283)`. Teardown uses `PSILCFG_REG_ENABLE = BIT(30)` (`TEARDOWN`) followed by polling `DRU1_CHRT_CTL(j)` bit 31 clear.
2. **DRU1 TR Capabilities:** `VPAC0_DRU1` supports **TR Types 8, 9, 10, 11 only** (not Type 15). Type 9 3D TRs (`icnt0=line_bytes, icnt1=cbuf_lines, icnt2=H/cbuf_lines`, `ddim2=0`) provide circular SL2 line-buffer wrapping without power-of-2 address restrictions.
3. **RAWFE Single-Exposure Path & Clip Defaults:** Single-exposure input on `IN_CH0` traverses `PWL3` (Very Short) when `WDRMRG1/2` are bypassed. All RAWFE `MASK`, `CLIP`, and `WB2_GAIN` registers reset to `0` and must be explicitly programmed.
4. **LSE Frame Mode + YUYV Alignment:** Setting `LSE.CFG_LSE = BIT(5)` (`IN_CH_SYNC_MODE=1`) paired with HTS `DMA0` (`threshold=5, postload=4`) avoids deadlocking FlexCFA's 6-line vertical window. FlexCC outputs 8-bit data in MSBs `[11:4]` of the 12-bit internal bus, requiring `LSE_DST2_CFG = BIT(29) | BIT(28) | BIT(4)` (`YUYV | YUV422_OUT_EN | PIX_FMT_ALIGN`).
5. **Cortex-R5F ATCM Boot & MPU:** On ARMv7-R reset, `0xA0000000..0xBFFFFFFF` defaults to Execute-Never (XN). `firmware/vpac_viss_r5f/start.S` configures MPU regions in ATCM (`0x00000000`) before jumping to DDR (`0xA2200000`), mapping `0xA2000000` (1 MB SHM + UDMA rings) Normal Non-Cacheable and `0x0F000000`/`0x30000000` Strongly-Ordered.

---

## 4. Repository Layout & Usage

| Component | Path | Purpose |
|---|---|---|
| Shared VISS0 HW Engine | `drivers/vpac_viss/vpac_viss_hw.{h,c}` | OS-independent RAWFE/CFA/FCC/LSE/HTS/TR9 engine (used by both options) |
| Shared R5F IPC Header | `drivers/vpac_viss/vpac_r5f_ipc.h` | Shared-memory doorbell struct at `0xA2000000` |
| **Option 1** Linux Driver | `drivers/vpac_viss_linux/ti_vpac_viss.c` | Pure Linux A72 V4L2 M2M driver (`ti_vpac_viss.ko`) |
| **Option 1** `sysfw.itb` Patcher | `tools/vpac_isp/patch_sysfw_rm.py` | Reassigns `VPAC_TC1` `echan 252..267` from `MAIN_0_R5_0` to Linux A72 |
| **Option 2** R5F Firmware | `firmware/vpac_viss_r5f/` | 22.5 KB bare-metal Cortex-R5F ELF (`j7-main-r5f0_0-fw`) |
| **Option 2** Linux Frontend | `drivers/vpac_viss_r5f/ti_vpac_viss_r5f.c` | Linux V4L2 M2M frontend talking to `mcu2_0` (`ti_vpac_viss_r5f.ko`) |
| Python V4L2 M2M Client | `tools/vpac_isp/vpac_m2m.py` | Zero-copy `DMABUF` & `MMAP` V4L2 M2M client (works with both options) |
| Benchmark Suite | `tools/vpac_isp/benchmark_isp.py` | Reproducible 3-way latency / FPS / CPU% benchmark |
| Dual-Camera Web Viewer | `tools/dual_cam_web/` | Live IMX219 + VD66GY streamer with **Hardware VPAC ISP** toggle |

### Running Option 2 (Recommended — Stock `sysfw.itb`)

```bash
# Build bare-metal R5F firmware (host with arm-none-eabi / zephyr SDK)
cd firmware/vpac_viss_r5f && make

# On BeagleBone AI-64:
sudo cp j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw
cd drivers/vpac_viss_r5f && make
sudo modprobe v4l2-mem2mem videobuf2-dma-contig
echo start | sudo tee /sys/class/remoteproc/remoteproc5/state
sudo insmod ./ti_vpac_viss_r5f.ko
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
```

### Running Option 1 (Pure Linux A72 — Patched `sysfw.itb`)

```bash
# Patch sysfw.itb once and install to eMMC boot partition (keep stock backup!):
python3 tools/vpac_isp/patch_sysfw_rm.py --in sysfw.itb.stock --out sysfw.itb.patched
# Reboot with patched sysfw.itb, then on BeagleBone AI-64:
cd drivers/vpac_viss_linux && make
sudo modprobe v4l2-mem2mem videobuf2-dma-contig
sudo insmod ./ti_vpac_viss.ko
cat /sys/devices/platform/ti-vpac-viss/stats
```

### Live Web Viewer Toggle

Open `http://192.168.12.135:8080/` and toggle **"Hardware VPAC ISP"** in the CSI0 (Sony IMX219) controls drawer to switch live between **VPAC0/VISS0** (zero-copy `CSI0 DMABUF → VPAC0/VISS0`, **30.0 FPS** on both CSI0 and CSI1 simultaneously with cacheable `V4L2_MEMORY_FLAG_NON_COHERENT` capture buffers at `~19.7 ms` end-to-end including JPEG!) and **A72 SW ISP**.

---

## 5. Camera ISP Tuning Pipeline (Mapping TI DCC to `vpac_viss_hw.c`)

TI's official Vision Apps tuning tool (DCC — Dynamic Camera Configuration) simply populates the exact same VISS0 hardware registers our `drivers/vpac_viss/vpac_viss_hw.c` programs. Tuning a new sensor/lens (like IMX219) follows a standard 7-step hardware calibration order:

1. **Black Level (`RAWFE WB2_OFFSET`)** — Capture dark frames (lens cap on) at multiple analog gains, average per Bayer phase `(R, Gr, Gb, B)` → set `black_level` (IMX219 = `64` in 10-bit).
2. **Defect Pixel Correction (`RAWFE OTFDPC` + `LUTDPC`)** — Enabled in `vpac_viss_hw.c` (`OTFDPC_EN = 1`, 8 piecewise-linear threshold/slope knees at `0x15C..0x178`) to eliminate isolated hot/dead sensor pixels (the blue/green/red specks seen at high gain) before WB/demosaic.
3. **Lens Shading Correction (`RAWFE LSC`, `0x17C` + 2D gain mesh)** — Capture a uniform flat-field (diffuser/grey card) frame; compute per-channel `R/Gr/Gb/B` inverse radial/2D gain tables to remove brightness falloff and green/magenta corner color cast (very noticeable on IMX219's small lens).
4. **White Balance (`RAWFE WB2_GAIN`) & Color Correction Matrix (`FCP_FCC CCM`)** — Capture a ColorChecker / Macbeth 24-patch chart under target illuminants (D65 daylight, TL84 fluorescent, A tungsten), neutralize the grey patches with `WB2` gains, and solve a least-squares 3×3 row-normalized `S12Q8` CCM minimizing ΔE color error across the 18 color patches (currently using a D65 IMX219 matrix).
5. **Spatial Noise Filtering (`VISS_NSF4V`, enabled via `VISS_TOP.VISS_CNTL`)** — Measure per-channel noise variance vs intensity at multiple analog gains (from flat patches) to build gain-indexed piecewise-linear soft-threshold curves; removes high-ISO chroma/luma grain without blurring edges.
6. **Edge-Adaptive Demosaic (`FCP_CFA`) & Edge Enhancement (`FCP_EE`)** — Tune `CFA` directional blend thresholds (`0x1D8C`) + directional `d=0/1/2` 6×6 kernels to eliminate zipper artifacts on fine edges, then optionally enable `EE` (`0x0F0D0008`) for crisp luma sharpening.
7. **Tone Mapping / Gamma (`FCP_FCC CONTRASTC1/2/3` & `GLBCE`)** — Currently uses a 513-entry IEC 61966-2-1 sRGB LUT; optionally enable `GLBCE` for local dynamic-range expansion in high-contrast scenes.

