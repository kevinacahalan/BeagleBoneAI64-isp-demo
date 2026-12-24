# TI J721E (TDA4VM) VPAC0/VISS0 Hardware ISP on BeagleBone AI-64: Bare-Metal R5F (`mcu2_0`) vs Pure Linux A72 vs Software ISP

This document compares two custom open-source hardware ISP implementations built and benchmarked head-to-head on live **Sony IMX219 (`1640×1232` 10-bit `RG10`)** frames on the **BeagleBone AI-64 (TDA4VM / J721E SR1.1 GP, Debian 13, Linux `6.18.55-arm64-k3-r59`)**, alongside the baseline Cortex-A72 software ISP — with **zero TI OpenVX / TIOVX / FreeRTOS / Vision Apps** and simultaneous **dual CSI camera support (IMX219 + ST VD66GY)**.

---

## 1. Executive Verdict

**Yes — driving TI's VPAC0/VISS0 hardware ISP directly from Linux A72 is 100% possible**, and we built, proved, and benchmarked **both** clean architectures sharing the exact same OS-independent hardware engine (`drivers/vpac_viss/vpac_viss_hw.{h,c}`):

- **Option 1 *(Recommended)* — Minimal Bare-Metal `mcu2_0` R5F Firmware + Linux V4L2 M2M Frontend (`firmware/vpac_viss_r5f/j7-main-r5f0_0-fw` + `drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko`)**
  - **Works on 100% stock unmodified `sysfw.itb`** (survives OS/U-Boot/sysfw upgrades untouched!).
  - **~35 KB total bare-metal Cortex-R5F ELF** (`~19.7 KB` code+rodata with VISS0+H3A+MSC0, zero FreeRTOS, zero OpenVX/TIOVX — ~600× smaller than TI's ~20 MB Vision Apps firmware!).
  - Uses `MAIN_0_R5_0`'s factory-owned `VPAC_TC1` channels `204..208` (`UTC1 ch 0..4`) and a tiny non-cacheable shared-memory doorbell mailbox at `0xA2000000` (stock `5c00000.r5f` reserved memory, `0xA2000000–0xA23FFFFF`).
  - Exposes standard V4L2 M2M `/dev/videoN` devices for **both VISS0** (`RG10/BA10/GRBG → YUYV/UYVY/NV16`) and **MSC0** (`NV16/NV12/GREY` hardware polyphase scaler) with `MMAP` & zero-copy `DMABUF`.
- **Option 2 *(Advanced)* — Pure Linux A72 V4L2 M2M Driver (`drivers/vpac_viss_linux/ti_vpac_viss.ko`)**
  - **Zero R5F firmware, zero remoteproc, zero RPMSG, zero OpenVX/TIOVX.**
  - Drives `VPAC0/VISS0` (`RG10/RG12/BA10/GRBG → YUYV/UYVY/NV16`), `H3A`, and **concurrent `VPAC0/MSC0`** (`NV16/NV12/GREY` hardware polyphase scaler) directly from ARM Cortex-A72 via `VPAC_HTS` (`PIPE0` ‖ `PIPE1`) and `VPAC0_DRU1` (`VPAC_TC1` External UTC ch `48..52`).
  - Requires a 16-channel `rm-cfg.bin` patch in **`sysfw.itb` on eMMC (`/dev/mmcblk0p1`)** (`tools/vpac_isp/patch_sysfw_rm.py`) because stock TI `sysfw.itb` assigns all 64 `VPAC_TC1` External UTC channels (`204..267`) to `MAIN_0_R5_0` (`host 35`) and `0` to Linux A72 (`host 12`).

Both hardware options produce **100% bit-for-bit SHA256 identical** full-resolution `1640×1232` images (`39744fb91eda270e31c512109454f344c05ba2be2c4d1706b2bf31609a982576`), run the VISS0 silicon in **~3.18–3.20 ms (~310 FPS)** at **~3% A72 CPU**, and deliver full-resolution **6×6 FlexCFA demosaicing + RAWFE black-level/WB + calibrated 3×3 IMX219 D65 CCM + 513-entry hardware sRGB gamma LUT + hardware YUYV/NV16 packing**.

**Recommendation:**
- Use **Option 1 (Bare-Metal R5F `mcu2_0`)** for zero-bootloader-edit daily use on BeagleBone AI-64: identical silicon speed (`+0.15–0.17 ms` RPC overhead), identical pixel output, zero `sysfw.itb` modification, survives firmware updates, exposes concurrent VISS0+H3A+MSC0, and is only ~35 KB of auditable C/ASM (`~19.7 KB` `.text`).
- Use **Option 2 (Pure Linux A72)** when you want zero coprocessor involvement (`5c00000.r5f` completely `offline` for other real-time workloads) — it now exposes full concurrent **VISS0 + H3A + MSC0** (`UTC1 ch 48..52`) and matches or slightly edges Option 1 across 4K/1080p YUV and VXE384MP2 H.264 pipelines.

### Linux 7.3.5 Concurrent `VISS0 || MSC0` + VXE384MP2 H.264 Benchmarks (4-Lane IMX477 @ 1050 MHz)

Measured on live BeagleBone AI-64 silicon (`linux-ti-staging 7.3.5`, zero-copy `DMABUF` via `ai64-capture`, `0` CSI or VPAC errors). Each figure is from a 1,000-frame run on the same drivers with the sensor slowed (`vertical_blanking`) to just below the pipeline's speed, so no frame is skipped or damaged (`seq_gaps=0`, `bad_frames=0`):

| Pipeline (`ai64-capture` / `dual_cam_web`) | Option 1 (R5F `mcu2_0`) | Option 2 (Pure Linux A72, `5c00000.r5f` offline) | Silicon Times (`VISS0` / `MSC0`) |
|---|---|---|---|
| `4056×2288` 4K `NV16` (VISS0 direct) | `67.51 fps` | **`68.00 fps`** | `14.59 ms` / — |
| `4056×2288 → 3840×2160` 4K `NV12` (VISS0 ‖ MSC0 w/ 2× UV) | `45.66 fps` | **`45.74 fps`** | `14.59 ms` / `21.69 ms` |
| `4056×3040` 12.3 MP `NV16` (VISS0 direct) | `51.14 fps` | **`51.43 fps`** | `19.32 ms` / — |
| `2028×1128` 1080p `NV16` (VISS0 direct) | `237.42 fps` | **`239.82 fps`** *(sensor maximum)* | `3.69 ms` / — |
| `2028×1128 → 1920×1080` `NV12` (VISS0 ‖ MSC0) | `178.85 fps` | **`180.89 fps`** | `3.69 ms` / `5.44 ms` |
| `2028×1128 → 1920×1080` **VXE384 H.264** (exact 1080p) | **`58.32 fps`** | `58.09 fps` | `3.69 ms` / `5.45 ms` |
| `4056×2288 → 1920×1080` **VXE384 H.264** (4K-oversampled) | `44.59 fps` | **`44.71 fps`** (`43.45 fps` for 8,000 frames, 0 skipped) | `14.60 ms` / `21.63 ms` |
| `4056×3040 → 2048×1536` **VXE384 H.264** (max 3.1 MP) | `33.54 fps` | **`33.61 fps`** | `19.33 ms` / `28.74 ms` |
| Dual-cam live MJPEG (`csi0` 1640×1232 + `csi1` 4056×3040) | `30.0 + 24.0 fps` | **`30.0 + 24.0 fps`** (about `22 + 22 fps` live and recorded while both cameras record H.264 with viewers connected; `30.0 + 24.0 fps` recorded without viewers) | `3.48–19.3 ms` / `4.8–28.7 ms` |

---

## 2. Head-to-Head Silicon Benchmark (`1640×1232` Live IMX219 `RG10`)

Measured on live BeagleBone AI-64 silicon (`dual-cam-web.service` paused during measurement for quiet A72 CPU baselines, 100 iterations per hardware test, 60 iterations SW preview, 30 iterations SW full-res, via `tools/vpac_isp/benchmark_isp.py`):

| Metric | A72 SW ISP (Half-Res `820×616`) | A72 SW ISP (Full-Res `1640×1232`) | Option 1: Bare-Metal R5F `mcu2_0` VPAC0/VISS0 | Option 2: Pure Linux A72 VPAC0/VISS0 |
|---|---|---|---|---|
| **VISS0 Silicon Time (`avg_hw_us`)** | N/A | N/A | **3.18 ms** (`3182 µs`) | **3.20 ms** (`3199 µs`) |
| **Zero-Copy V4L2 M2M (`RG10 → YUYV`)** | — | — | **3.40 ms** (`293.7 FPS`, `+174 µs` IPC) | **3.25 ms** (`307.2 FPS`) |
| **Latency p50 / p95 (Zero-Copy)** | 26.44 / 26.97 ms | 119.74 / 121.16 ms | **3.40 / 3.42 ms** | **3.25 / 3.26 ms** |
| **A72 CPU Usage (ISP Stage Only)** | 100.1% (1 core) / 50.6% sys | 99.5% (1 core) / 50.6% sys | **2.9% (1 core) / 3.0% sys** | **3.1% (1 core) / 4.7% sys** |
| **Full-Res `1640×1232` → `BGR8` (OpenCV)** | N/A (half-res only) | **119.65 ms** (`8.4 FPS`) | **26.30 ms** (`38.0 FPS`, **4.5× faster**) | **25.79 ms** (`38.8 FPS`, **4.6× faster**) |
| **Image Pipeline Quality** | 2×2 bin (¼ pixels), no CCM | OpenCV bilinear, no CCM | **Full-res 6×6 FlexCFA + 3×3 D65 CCM + 513-pt sRGB LUT** | **Identical (same SHA256)** |
| **Stock Unmodified `sysfw.itb`?** | Yes | Yes | **Yes** (verified live on stock `sysfw.itb`!) | **No** (requires `patch_sysfw_rm.py` on eMMC) |
| **Coprocessor / Firmware Footprint** | None | None | **~35 KB ELF** (`~19.7 KB` `.text` w/ VISS0+H3A+MSC0, 0 RTOS) | **0 B** firmware (`ti_vpac_viss.ko` ~29 KB) |
| **OpenVX / TIOVX / Vision Apps?** | None | None | **None** | **None** |
| **Dual CSI Coexistence** | Yes | Yes | **Verified** (uses stock `0xA2000000–0xA23FFFFF` R5F carveout) | **Verified** |
| **Long-Run Soak Stability** | — | — | **6,118,647+ live frames (0 err, 2780 µs avg dual-cam)** | 101 / 101 frames (0 err) |

> **Key Bottleneck Note:** In the initial uncached DMA benchmark above (`26.30 ms`), VPAC0/VISS0 finished the entire `1640×1232` Bayer→YUYV pipeline in **3.2 ms**, while ARM64 NEON spent ~22.5 ms reading 4 MB of uncached DMA `YUYV` and converting to `BGR8`. Enabling cacheable `V4L2_MEMORY_FLAG_NON_COHERENT` capture buffers (now the default) cut full-res `1640×1232 → BGR8` to **`9.96 ms` (`100.3 FPS`, `8.7×` faster than single-threaded `cv2.setNumThreads(1)` A72 SW ISP at `86.91 ms` on Yocto 6.18)**. Note that `benchmark_isp.py` runs with default `glbce_strength=0` (7 active pixel stages; enabling GLBCE local WDR adds ~15 µs). Downstream pipelines that consume `YUYV`/`NV16`/`NV12` directly via `DMABUF` run at the full **~225–308 FPS** hardware rate.

### Reproducing the Benchmark

Stop `ai64-dual-cam-web` (or `dual-cam-web.service`) so CSI0 is free, then run `benchmark_isp.py --capture` — it auto-discovers CSI0 IMX219 via `media-ctl` (works on both Debian single-context and Yocto multi-stream `j721e-csi2rx` regardless of `/dev/videoN` order), configures the sensor/bridge pads, captures one live `1640×1232` `RG10` frame, and benchmarks both paths against that exact frame:

```bash
# On Debian (from repo root) — on Yocto, use /opt/ai64-cameras/tools/vpac_isp/benchmark_isp.py
python3 tools/vpac_isp/benchmark_isp.py --capture --raw /tmp/imx219_live.raw --iters 30 --mode sw
python3 tools/vpac_isp/benchmark_isp.py --raw /tmp/imx219_live.raw --iters 100 --mode vpac
```

---

## 3. Hardware Architecture & J721E Silicon Discoveries

Both drivers share `drivers/vpac_viss/vpac_viss_hw.{h,c}` verbatim:

```
IMX219 CSI0 (/dev/video0, RG10 1640x1232)
   │  Zero-copy V4L2 DMABUF (VIDIOC_EXPBUF -> V4L2_MEMORY_DMABUF)
   ▼
VPAC0_DRU1 (VPAC_TC1 External UTC, Type-9 3D TR -> SL2 44-line circular buffer)
   │  HTS DMA0 -> HWA0 (30-line preload, DEPTH=38 for full VISS pipe)
   ▼
VISS0 Hardware Pipeline (~3.24 ms @ 1640x1232, 7 default stages; GLBCE +~15 us when enabled):
   1. RAWFE OTFDPC  (0x0F0A0158..0178, tunable hot/dead pixel removal 0..100)
   2. RAWFE 2D LSC  (0x0F0A017C + 0x0F0A8000, 64x64 Q8+1 radial + R/B color-shading mesh 0..100)
   3. RAWFE WB2     (Black-Level 0..128 + U13Q9 10->12b + live AWB/manual R/B gain)
   4. VISS NSF4V    (0x0F0C0000, 3-level multi-band wavelet spatial denoiser 0..100)
   5. VISS GLBCE    (0x0F083800, Iridix local WDR tone mapping + perceptual LUTs 0..100, off by default)
   6. FCP FlexCFA   (0x0F088000, directional 6x6 S9Q8 Bayer -> 12-bit RGB)
   7. FCP FlexCC    (0x0F090000, 3x3 D65 CCM + dynamic 513-pt Gamma/Contrast LUT + BT.601 RGB2YUV w/ Saturation 0..200%)
   8. FCP EE (YES)  (0x0F0D0000, 12-bit MSB-aligned 5x5 halo-free edge sharpener 0..100)
   9. VISS LSE      (IN_CH_SYNC_MODE=1 Frame Mode, OUT_CH2 YUYV422 MSB-aligned)
   │  HTS HWA0_PROD2 -> DMA242 (10-line circular SL2 buffer, DEPTH=6)
   ▼
VPAC0_DRU1 (VPAC_TC1 External UTC, Type-9 3D TR -> DDR YUYV 1640x1232)
```

Key J721E hardware quirks discovered and verified on live silicon:
1. **External UTC (`VPAC_TC1`) PSI-L Activation:** `TISCI_MSG_RM_PSIL_PAIR` is *not* used for External UTC channels (returns `-EINVAL`). Instead, configure `DRU1_CHNRT_CFG(j) = BIT_ULL(19)` (`OWNER = PSI-L`), configure `TX_ECHAN` (`3RDP_PBRR`, `fetch_size=16`, `credit=3`, `burst=128B`), and write `BIT(31)` to `PSILCFG_REG_ENABLE (0x0002)` and `PSILCFG_REG_RT_ENABLE (0x0408)` on PSI-L thread `0x4840 + utc_ch` via `TISCI_MSG_RM_PSIL_WRITE (0x1283)`. Teardown uses `PSILCFG_REG_ENABLE = BIT(30)` (`TEARDOWN`) followed by polling `DRU1_CHRT_CTL(j)` bit 31 clear.
2. **DRU1 TR Capabilities:** `VPAC0_DRU1` supports **TR Types 8, 9, 10, 11 only** (not Type 15). Type 9 3D TRs (`icnt0=line_bytes, icnt1=cbuf_lines, icnt2=H/cbuf_lines`, `ddim2=0`) provide circular SL2 line-buffer wrapping without power-of-2 address restrictions.
3. **RAWFE Single-Exposure Path & Clip Defaults:** Single-exposure input on `IN_CH0` traverses `PWL3` (Very Short) when `WDRMRG1/2` are bypassed. All RAWFE `MASK`, `CLIP`, and `WB2_GAIN` registers reset to `0` and must be explicitly programmed.
4. **LSE Frame Mode + 44-Line SL2 Ring Buffer:** Setting `LSE.CFG_LSE = BIT(5)` (`IN_CH_SYNC_MODE=1`) with a **44-line SL2 input circular buffer** (`HTS DMA0 threshold=30, depth=38`) and **10-line output buffers** (`depth=6`, at `0x58000`/`0x62000`) gives full vertical latency headroom for `RAWFE + NSF4V + GLBCE + CFA + EE` plus a 6-line guard band, preventing both `LSE_IN0` underruns under DDR contention and `DMA0`/`HWA0` circular-buffer wrap races.
5. **GLBCE Frame Sizing & Inter-Frame Filtering:** `VISS_GLBCE` has read-only `AUTOSIZE=0`, so `VISS_GLBCE_FRAME_WIDTH (0xB8)` and `VISS_GLBCE_FRAME_HEIGHT (0xBC)` must be written (reset = `0`), Iridix strength is at `VISS_GLBCE_STRENGTH_IR (0xC0)` (keeping `CONTROL1=6`), `PERCEPT_EN (0xC4) = 3` enables linear↔perceptual mapping, and `VISS_GLBCECONFIG.GLBCE_PCLKFREE` must be pulsed until `FILT_DONE` (`VISS_GLBCE_INT_STAT BIT(3)`) at startup and between M2M frames.
6. **FCP EE 12-bit Shift Alignment:** `FCP_EE` operates internally on 12-bit MSB-aligned luma (`CLIP U12`), so `EE_CFG_1` must set `SHIFTLEFT_NUM=2 (<<4)` and `SHIFTRIGHT_NUM=2 (>>4)` for 8-bit `yuv8` streams and zero all 2048 words of `EELUT_RAM (0x2000..0x3FFC)` when driving halo-free `YES` sharpening.
7. **Cortex-R5F ATCM Boot & MPU:** On ARMv7-R reset, `0xA0000000..0xBFFFFFFF` defaults to Execute-Never (XN). `firmware/vpac_viss_r5f/start.S` configures MPU regions in ATCM (`0x00000000`) before jumping to DDR (`0xA2200000`), mapping `0xA2000000` (1 MB SHM + UDMA rings) Normal Non-Cacheable and `0x0F000000`/`0x30000000` Strongly-Ordered.

---

## 4. Repository Layout & Usage

| Component | Path | Purpose |
|---|---|---|
| Shared VISS0 HW Engine | `drivers/vpac_viss/vpac_viss_hw.{h,c}` | OS-independent RAWFE/CFA/FCC/LSE/HTS/TR9 engine (used by both options) |
| Shared R5F IPC Header | `drivers/vpac_viss/vpac_r5f_ipc.h` | Shared-memory doorbell struct at `0xA2000000` |
| **Option 1** R5F Firmware | `firmware/vpac_viss_r5f/` | ~35 KB bare-metal Cortex-R5F ELF (`j7-main-r5f0_0-fw`, ~19.7 KB `.text`) |
| **Option 1** Linux Frontend | `drivers/vpac_viss_r5f/ti_vpac_viss_r5f.c` | Linux V4L2 M2M frontend talking to `mcu2_0` (`ti_vpac_viss_r5f.ko`) |
| **Option 2** Linux Driver | `drivers/vpac_viss_linux/ti_vpac_viss.c` | Pure Linux A72 V4L2 M2M driver (`ti_vpac_viss.ko`) |
| **Option 2** `sysfw.itb` Patcher | `tools/vpac_isp/patch_sysfw_rm.py` | Reassigns `VPAC_TC1` `echan 252..267` from `MAIN_0_R5_0` to Linux A72 |
| Python V4L2 M2M Client | `tools/vpac_isp/vpac_m2m.py` | Zero-copy `DMABUF` & `MMAP` V4L2 M2M client (works with both options) |
| Benchmark Suite | `tools/vpac_isp/benchmark_isp.py` | Reproducible 3-way latency / FPS / CPU% benchmark |
| Dual-Camera Web Viewer | `tools/dual_cam_web/` | Live IMX219 + VD66GY streamer with **Hardware VPAC ISP** toggle |

### Running Option 1 (Recommended — Stock `sysfw.itb`)

```bash
# Build bare-metal R5F firmware (host with gcc-arm-none-eabi / zephyr SDK)
make -C firmware/vpac_viss_r5f

# On BeagleBone AI-64 (or use ./platform/beagle-linux/scripts/install-beagle.sh for persistent systemd setup):
sudo cp firmware/vpac_viss_r5f/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw
make -C drivers/vpac_viss_r5f
sudo modprobe -a v4l2-mem2mem videobuf2-dma-contig
RPROC=$(ls -d /sys/bus/platform/devices/5c00000.r5f/remoteproc/remoteproc* | head -n1)
[ "$(cat "$RPROC/state")" = "running" ] || echo start | sudo tee "$RPROC/state"
sudo insmod drivers/vpac_viss_r5f/ti_vpac_viss_r5f.ko
cat /sys/devices/platform/ti-vpac-viss-r5f/stats
```

### Running Option 2 (Pure Linux A72 — Patched eMMC `sysfw.itb`)

Option 2 requires patching `sysfw.itb` on onboard eMMC (`/dev/mmcblk0p1`) and moving `/lib/firmware/j7-main-r5f0_0-fw` aside so `remoteproc` `auto_boot` leaves `mcu2_0` completely free. Follow the complete Debian and Yocto instructions (including `/etc/modules-load.d` persistence and `BOOT`-button recovery) in **[`docs/SYSFW.md` §4](SYSFW.md#4-complete-option-2-setup-pure-linux-a72-ti_vpac_vissko)**.

### Live Web Viewer Toggle

Open `http://<board-ip>:8080/` and toggle **"Hardware VPAC ISP"** in the CSI0 (Sony IMX219) controls drawer to switch live between **VPAC0/VISS0** (zero-copy `CSI0 DMABUF → VPAC0/VISS0`, **30.0 FPS** on both CSI0 and CSI1 simultaneously with cacheable `V4L2_MEMORY_FLAG_NON_COHERENT` capture buffers at `~19.7 ms` end-to-end including JPEG!) and **A72 SW ISP**.

---

## 5. Live Hardware ISP Controls (V4L2 M2M & Web Frontend)

All 8 VPAC0/VISS0 hardware ISP stages are now live on silicon and exposed as **13 real-time V4L2 controls** in both Option 1 (`ti_vpac_viss_r5f.ko`) and Option 2 (`ti_vpac_viss.ko`), with live sliders and one-click presets (`Balanced`, `Low-Light WDR`, `Filters Off`) in `http://<board-ip>:8080/`:

| Hardware Stage | V4L2 Control ID | Range (Default) | Measured Silicon Effect (`1640×1232`) |
|---|---|---|---|
| **Spatial Denoise (`NSF4V`)** | `VPAC_CID_NSF4_STRENGTH` (`0x00981900`) | `0..100` (`30`) | Flat-patch noise std `1.72 → 1.17 (30) → 0.52 (70) → 0.39 (100)` (`+39 µs`) |
| **Edge Sharpness (`FCP EE`)** | `V4L2_CID_SHARPNESS` (`0x0098091b`) | `0..100` (`25`) | 12-bit halo-free 5×5 YES sharpening; Laplacian var `49.1 → 96.6 (80)` (`+5 µs`) |
| **Lens Shading (`RAWFE LSC`)** | `VPAC_CID_LSC_STRENGTH` (`0x00981902`) | `0..100%` (`45%`) | 64×64 Q8+1 radial + R/B mesh; corner ratio `0.376 → 0.451 (50) → 0.511 (100)` (`+0 µs`) |
| **Local WDR Contrast (`GLBCE`)** | `VPAC_CID_GLBCE_STRENGTH` (`0x00981903`) | `0..100` (`0`) | Iridix tone mapping; shadow `p10: 65 → 83`, highlight `p90: 208 → 196` (`+15 µs`) |
| **Defect Pixel (`OTF DPC`)** | `VPAC_CID_DPC_STRENGTH` (`0x00981901`) | `0..100` (`50`) | Tunable 8-knee hot/dead pixel suppressor (`20 → 0` blue spikes >40 LSB) |
| **Color Saturation (`FCC`)** | `V4L2_CID_SATURATION` (`0x00980902`) | `0..200%` (`100%`) | Live BT.601 RGB→YCbCr chroma scaling (`0%` = pure monochrome, `160%` = `1.59×`) |
| **Contrast (`FCC LUT`)** | `V4L2_CID_CONTRAST` (`0x00980901`) | `50..150%` (`100%`) | Recomputed live into the 513-entry 12-bit hardware Gamma/Contrast LUT |
| **Gamma (`FCC LUT`)** | `V4L2_CID_GAMMA` (`0x00980910`) | `100..300` (`220`) | Pure-integer fixed-point `1.00..3.00` hardware LUT (IEC sRGB fast-path at `2.20`) |
| **Black Level (`RAWFE`)** | `V4L2_CID_BRIGHTNESS` (`0x00980900`) | `0..255` (`64`) | Per-channel pedestal subtraction before WB2 |
| **Color Matrix (`FCP CCM`)** | `VPAC_CID_CCM_ENABLE` (`0x00981904`) | `0..1` (`1`) | IMX219 D65 3×3 S12Q8 color correction matrix toggle |
| **White Balance & Gain** | `RED_BALANCE` / `BLUE_BALANCE` / `GAIN` | `100..4000` (`1000`) | Live RAWFE WB2 U13Q9 per-channel gains (`1000 = 1.000×`) |

The 7 default active stages execute on VISS0 silicon in **3.24 ms** (`~308 FPS` silicon capacity, **30.0 FPS** end-to-end live MJPEG stream, `frames_err=0`; enabling GLBCE local WDR adds ~15 µs) with differential per-frame caching (`vpac_viss_hw_apply_frame`) so steady-state register writes take ~1 µs and heavy LUT/mesh blocks only reprogram when a slider moves.

---

## 6. Dual-Camera VPAC0 Upgrades (VISS0 Time-Sharing, Flat-Field LSC, H3A, MSC0, Persistence)

All five follow-on VPAC0 hardware ISP upgrades are implemented and verified on live BeagleBone AI-64 silicon across full reboots (`frames_ok > 3200, frames_err = 0, msc_ok > 3200, msc_err = 0`):

1. **Dual-Camera Time-Shared VPAC0/VISS0 (CSI0 IMX219 10-bit `RG10` + CSI1 ST VD66GY 10-bit `BA10`):**
   - CSI1 (`1120×1360` **10-bit `BA10` / `SGRBG10_1X10`**, upgraded from 8-bit `GRBG` — both drivers still support 8-bit `GRBG` too) runs natively through `/dev/video2` alongside CSI0 (`1640×1232` 10-bit `RG10`) with zero-copy `DMABUF` input, true 10-bit VD66GY dark-calibration pedestal (`black_level=64`), lighter default VPAC OTF DPC (`15`, avoiding double-filtering on top of VD66GY's on-sensor Duster DPC), and independent per-context V4L2 controls & tuning drawers in the web UI.
   - Measured VISS0 silicon time for 10-bit CSI1 VD66GY: **2.47 ms** (average dual-camera VISS0 `2.80 ms`, live dual-camera CSI1 `~31–38 FPS` while CSI0 holds `~30 FPS`, verified with `frames_ok > 6100, frames_err = 0, msc_ok > 6100, msc_err = 0`).
   - Also exposed VD66GY on-sensor controls in `tools/dual_cam_web/`: **AE Lock** (`V4L2_CID_3A_LOCK` bit 0 via `VIDIOC_S_EXT_CTRLS`), live **Vertical Blanking / Frame Rate** (`V4L2_CID_VBLANK`, verified `vblank=2500 → 33.2 FPS`, `6000 → 17.3 FPS`), **Manual Digital Gain** (`V4L2_CID_DIGITAL_GAIN`, `1.00×..8.00×`), and **Sensor Test Pattern** (`V4L2_CID_TEST_PATTERN`, `0..6` with clean capture-stream stop/start and verified SMPTE Vertical Color Bars through VPAC0).
2. **One-Click Flat-Field 2D LSC Calibration (`VPAC_CID_LSC_TABLE`, `0x00981905`):**
   - `POST /api/calibrate_lsc/<cam_id>` captures a live raw Bayer frame, computes a per-phase (`R, Gr, Gb, B`) 64×64 Q8+1 gain mesh (`struct vpac_lsc_table`, 3088 bytes), uploads it via `VIDIOC_S_EXT_CTRLS`, and smoothly blends it by `lsc_strength` (`0–100%`).
   - Verified on CSI1 uniform ceiling: corner ratio `0.751 → 0.983`, R/G color-shading std `5.25 → 1.61` (`-69%`), B/G std `4.24 → 1.52` (`-64%`).
3. **Hardware H3A (AE/AWB) 8×6 Statistics Engine (`VPAC_CID_H3A_STATS`, `0x00981906`):**
   - `VISS_H3A` (`0x20400`, tapping post-LSC output) accumulates 48 paxels (`8×6`, 32×32 subsampling, 288-byte/row 32B-aligned stride) directly into `VPAC0_SL2 + 0x7E000` with zero extra UDMA channels.
   - Matches NumPy ground truth to `>99.3%` on both CSI0 and CSI1, driving 0%-A72-CPU AE/AWB with live **Average** and **Center-Weighted** metering toggles in the UI.
4. **VPAC0 MSC0 Hardware 5-Tap 32-Phase Polyphase Scaler (`/dev/video3`, `ti-vpac-msc-r5f`):**
   - Added `V4L2_PIX_FMT_NV16` semi-planar 4:2:2 output to VISS0 (`OUT_CH2=Y8` + `OUT_CH3=UV8`, preserving full 5×5 `FCP_EE` sharpening and full vertical chroma for lossless PNG snapshots) and brought up `VPAC0 MSC0` (`0x0F1C0000`, `HTS PIPE1 / HWA4 / DMA32 / DMA304`, UTC1 ch `3..4`) inside the 16.6 KB bare-metal R5F firmware with 3 auto-selected bandwidth-matched 32-phase 5-tap filter tables (`1×..1.6×`, `1.6×..2.8×`, `2.8×..4×`).
   - Zero-copy `CSI2RX → VISS0 (NV16) → MSC0 (NV12)` via `DMABUF`: CSI0 `1640×1232 → 820×616` and CSI1 `1120×1360 → 560×680` run in `~4.8–5.5 ms` average HW time (`GREY` 4× downscale `1640×1232 → 410×308` in `3.15 ms` HW), ready for anti-aliased previews and downstream vision pipelines.
5. **Persistent Tuning & Calibration Across Reboots:**
   - All per-camera tuning controls, H3A metering mode, and flat-field LSC binary meshes (`state/settings.json`, `state/lsc_csi0.bin`, `state/lsc_csi1.bin`) are saved atomically and auto-loaded on startup, verified across a full `sudo reboot` with `vpac-viss-r5f.service` and `dual-cam-web.service`.


