# AGENTS.md — Hardware & Engineering Reference for `BeagleBoneAI64-isp-demo`

This file gives AI coding agents and driver engineers the verified J721E (TDA4VM) addresses, resource ownership, silicon quirks, failure signatures, and per-component build/verify commands in one place.

For the full register-level walkthrough of the 8-stage VISS0 pipeline and J721E silicon discoveries, also read [`docs/VPAC_ISP_COMPARISON.md` §3](docs/VPAC_ISP_COMPARISON.md#3-hardware-architecture--j721e-silicon-discoveries). For `sysfw.itb` byte-level patching, read [`docs/SYSFW.md`](docs/SYSFW.md).

---

## Physical Memory & Register Map (J721E / TDA4VM)

| Physical Address | Size | Region / Block | Notes |
| --- | --- | --- | --- |
| `0x00000000` | 32 KiB | R5F `mcu2_0` ATCM | Startup vectors & MPU init (`firmware/vpac_viss_r5f/start.S`) |
| `0x04200000` | 1 MiB | `VXE384MP2` H.264 encoder | `img,vxe384` (`vxe-enc.ko` + `k3-j721e-beagleboneai64-vxe384.dtbo`); max `2048×2048` silicon ceiling, 2 hardware pipes (`base_pipe++ % 2` runs dual concurrent streams on Pipe 0 + Pipe 1) |
| `0x0F000000` | 16 MiB | `VPAC0` MMIO window | Mapped Strongly-Ordered on R5F (MPU Region 3) |
| `0x0F008000` | 16 KiB | `VPAC0_HTS` base | Hardware Thread Scheduler (`PIPE0` VISS0, `PIPE1` MSC0; `vpac_viss_hw.h:55`) |
| `0x0F080000` | 384 KiB | `VPAC0_VISS0` base | LSE (`+0x400`), GLBCE (`+0x3800`), CFA (`+0x8000`), FlexCC (`+0x10000`), RAWFE (`+0x20000`), H3A (`+0x20400`), LSC (`+0x28000`), NSF4V (`+0x40000`), EE (`+0x50000`) |
| `0x0F1C0000` | 4 KiB | `VPAC0_MSC0` base | 5-tap 32-phase polyphase scaler (Core `+0x0`, LSE `+0x800`; `HTS PIPE1 / HWA4 / DMA32 / DMA304`) |
| `0x0F300000` | 512 KiB | `VPAC0_DRU1` base | External UTC (`VPAC_TC1`; Type-9 3D TRs only `8, 9, 10, 11` — not Type 15; `vpac_viss_hw.h:61`) |
| `0x4F00000000` (`0x00000000` local) | 512 KiB | `VPAC0_SL2` SRAM | Disjoint concurrent layout: VISS0 in (`+0x00000`, 352 KiB — 44 lines @ 4056 px), VISS0 out0 (`+0x58000`, 40 KiB — 10 lines), out1 (`+0x62000`, 40 KiB — 10 lines); MSC0 (concurrent with VISS0!) in (`+0x6C000`, 48 KiB — 12 lines), out (`+0x78000`, 24 KiB — 6 lines); H3A 8×6 (`+0x7E000`, 8 KiB) |
| `0x30000000` | 256 MiB | NAVSS0 MMIO window | SProxy, UDMAP, RingAcc, Mailboxes (R5F MPU Region 4, Strongly-Ordered) |
| `0x31F81000` | 512 B | `mailbox0_cluster1` (`NAVSS0_MBOX_0_CLUSTER_1`) | `5c00000.r5f` remoteproc mailbox: FIFO 1 RX (`+0x44`, status `+0xC4`), FIFO 0 TX (`+0x40`); handles `RP_MBOX_SHUTDOWN` (`0xFFFFFF14` → `0xFFFFFF15`) |
| `0xA2000000` | 1 MiB | R5F SHM + UDMA rings | Stock `memory@a2000000`; Normal Non-Cacheable (MPU Region 1); IPC v3 struct at `+0x0`, LSC table at `+0x4000` (16 KiB, up to 3,584 entries), H3A buffer at `+0x8000` |
| `0xA2100000` | 4 KiB | R5F resource table | `RSCTBL` in `linker.ld` (minimal `ver=1, num=0`, inside stock 15 MiB `memory@a2100000` carveout) |
| `0xA2200000` | 2 MiB | R5F firmware DDR | `DDR` in `linker.ld`; Executable Normal WBWA (MPU Region 2; ARMv7-R defaults `0xA0000000..0xBFFFFFFF` to XN) |

---

## VPAC External UTC Channel Ownership (`rm-cfg.bin`)

| Resource Type | ID | Range | Stock `sysfw.itb` Owner | Patched `sysfw.itb` Owner (`patch_sysfw_rm.py`) | Driver Usage |
| --- | --- | --- | --- | --- | --- |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `172..203` (`VPAC_TC0`) | `MAIN_0_R5_0` (`host 35`) | `MAIN_0_R5_0` (`host 35`) | Reserved |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `204..208` (`UTC1 ch 0..4`) | `MAIN_0_R5_0` (`host 35`) | `MAIN_0_R5_0` (`host 35`) | **Option 1 (R5F):** VISS0 ch `0..2`, MSC0 ch `3..4` |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `252..267` (`UTC1 ch 48..63`) | `MAIN_0_R5_0` (`host 35`) | **`HOST_A72_LINUX` (`host 12`)** | **Option 2 (Pure Linux A72):** VISS0 ch `48..50`, MSC0 ch `51..52` |

External UTC PSI-L activation does **not** use `TISCI_MSG_RM_PSIL_PAIR` (returns `-EINVAL`). Set `DRU1_CHNRT_CFG(j) = BIT_ULL(19)` (`OWNER = PSI-L`), configure `TX_ECHAN`, and write `BIT(31)` to `PSILCFG_REG_ENABLE (0x0002)` and `PSILCFG_REG_RT_ENABLE (0x0408)` on PSI-L thread `0x4840 + utc_ch` via `TISCI_MSG_RM_PSIL_WRITE (0x1283)`.

---

## Symptom → Cause → Fix

| Symptom | Root Cause | Fix / Reference |
| --- | --- | --- |
| `STREAMON` succeeds on CSI1 VD66GY, `0` frames, `0` CSI errors | STEVAL-66GYMAI1 on PCB4188D swaps MIPI P/N differential pairs vs. RPi 22-pin pinout | Set `lane-polarities = <1 1 1>;` on the VD66GY endpoint (`platform/beagle-linux/overlays/k3-j721e-beagleboneai64-csi1-vd66gy.dtso`) |
| `pinctrl-single ... -EINVAL` when applying camera overlays | Base `k3-j721e-beagleboneai64.dtb` already binds `csi0/1_gpio_pins_default` to `&main_gpio0` and muxes `main_i2c1`/`main_i2c5` | Never re-request those pinmux groups in `.dtso` overlays (`docs/CAMERAS.md`) |
| `sysfw.itb` patch has no effect; Option 2 still gets TISCI `-EACCES`/`-EINVAL` | ROM boots `tiboot3.bin` (whose R5 SPL loads `sysfw.itb`) from onboard eMMC (`/dev/mmcblk0p1`) before U-Boot scans microSD | Patch `sysfw.itb` on `/dev/mmcblk0p1` (keep `sysfw.itb.stock`), or hold `BOOT` to boot SPL from microSD (`docs/SYSFW.md`) |
| `R5F firmware not ready (magic=... state=...)` on `ti_vpac_viss_r5f` load | `/lib/firmware/j7-main-r5f0_0-fw` missing, `5c00000.r5f` offline, or TI `ti-eth-fw-j721e` collided | Verify `/lib/firmware/j7-main-r5f0_0-fw` (~19.7 KB `.text`, ~35 KB ELF) and check `/sys/bus/platform/devices/5c00000.r5f/remoteproc/remoteproc*/state` |
| Single `echo stop` does not stop `5c00000.r5f` | `remoteproc` defaults to `auto_boot = true`; an unconditional second `echo start` raises power refcount to 2 | Always guard `echo start` with `[ "$(cat "$RPROC/state")" != "running" ]` |
| `notify_shutdown_rproc: timeout` on TI kernels with shutdown handshake on `echo stop` | Kernels with TI's shutdown handshake send `RP_MBOX_SHUTDOWN` (`0xFFFFFF14`) and wait for `0xFFFFFF15` (`ti-linux-7.3.y` 7.3.5 does not send it yet) | Handled in `firmware/vpac_viss_r5f/main.c` via `0x31F81000` FIFO 1 RX / FIFO 0 TX |
| `discover_cameras()` returns `{}` on Linux 7.3 / TI `linux-ti-staging` | Multi-stream `j721e-csi2rx` names capture nodes `*.ticsi2rx context 0` with an extra `*.ticsi2rx` subdev | Supported in `tools/dual_cam_web/v4l2_capture.py` (`discover_cameras()` + `configure_media_pipeline()`) |
| Vertical 1–3 px stair-step seam at `x=128` in MSC0 output | HTS producer `DEPTH` equaled SL2 ring line count, letting DMA32 wrap onto active 5-tap lines | Keep SL2 rings strictly larger than HTS depths: `VPAC_MSC_IN_LINES=12 / DEPTH=6`, `OUT_LINES=6 / DEPTH=4` (`drivers/vpac_viss/vpac_viss_hw.h`) |
| Intermittent 1–2 px horizontal tear / stale-row band (`dy = -28`) on live VISS0 stream every few seconds | VISS0 `NSF4V` + `EE` vertical latency exceeded the 20-line HTS `DMA0` preload threshold (`VPAC_CBUF_IN_LINES=28 / THRESH=20 / DEPTH=28`), letting `LSE_IN0` underrun `DMA0` during DDR contention | Use 44-line VISS0 input SL2 ring with `THRESHOLD=30 / DEPTH=38` (and 10-line `OUT0/OUT1` rings with `DEPTH=6`) in `drivers/vpac_viss/vpac_viss_hw.{h,c}` |
| VISS0 or MSC0 hangs, and after a driver-side "abort" every later frame fails, or the A72 kernel panics (`SError` in `vpac_utc_setup_ch`) | (1) Clearing HTS `PIPE` enable mid-frame is illegal; near the end of a VISS0 frame it locks VISS0 until reboot. (2) Writing `CHNRT_CFG` while `CHRT_CTL` bit 31 is still set raises an SError. (3) The DRU still holds the unfinished TR | Recover with `vpac_hw_recover()` (`drivers/vpac_viss/vpac_viss_hw.c`): HTS dependencies off, DMA schedulers off, release the core and clear `PAUSE`, wait for the pipe to clear itself, then trigger the DRU once per missing line. Never write `PIPE = 0`. If it fails, the engine is marked stuck and fails frames cleanly until reboot |
| MSC0 hangs once in tens of thousands of frames (`resp=0xdeadbeef`, a Y pass running the previous UV pass's descriptors), or a frame the CPU wrote into a buffer comes out with blocks of the previous picture and no error | NAVSS and the VPAC DRU read memory through the CPU caches, but the drivers' own platform device has no DT node, so Linux mapped its DMA memory uncached. An old line left in the cache through the kernel's linear map was then used instead of what had just been written | Both drivers call `of_dma_configure()` with the NAVSS UDMAP node right after creating their device, before allocating rings or buffers. Keep it, and set `vq->dev` only to that device or another `dma-coherent` one. To test for it, read a buffer through `phys_to_virt()` before each job and use small frames (up to about `480×360`); large ones push the old lines out of the cache and hide the bug |
| `ai64-capture` reports `bad_frames`, or `/dev/video*` capture buffers carry `V4L2_BUF_FLAG_ERROR` | The sensor is faster than the reader. `j721e-csi2rx` ran out of buffers, drained the FIFO, and flags the next frame because it may be partial | Harmless: `ai64-capture` and `dual_cam_web` skip these frames. For evenly spaced video, raise `vertical_blanking` until the sensor rate is just below the pipeline rate (`bad_frames=0`) |
| A few 12.3 MP IMX477 frames show an older picture from some row down to the bottom, with no error flag | Under heavy memory load the camera DMA sometimes ends a frame early. UDMA reports the transfer as aborted, but the stock `j721e-csi2rx` ignored that and returned the buffer as good, with old data below the last row written | Apply `platform/yocto/layers/meta-ai64/recipes-kernel/linux/files/0003-media-j721e-csi2rx-flag-aborted-frames.patch`. The frame then carries `V4L2_BUF_FLAG_ERROR`, and `ai64-capture` and `dual_cam_web` skip it. To test for it, write `0xFFFF` at the end of every row before `QBUF` and look for rows that still have it after `DQBUF` |
| `modprobe v4l2-mem2mem videobuf2-dma-contig` silently skips second module | `modprobe` treats arguments after the first as module parameters unless `-a` is passed | Use `modprobe -a v4l2-mem2mem videobuf2-dma-contig` |
| 4-lane IMX477 at `750 MHz` (`1500 Mbps/lane`) has massive CSI ECC/CRC storms, or >525 MHz link produces 0 frames | (1) Hardcoded `IOP_SYSCK_DIV=2` (`0x030b`) overflows the 2.1 GHz IOP PLL VCO ceiling above `525 MHz`; (2) `1500 Mbps` sits right on the J721E `cdns_dphy_rx` Band 18/19 boundary; (3) `do_div()` truncates 64-bit link bandwidth divisors to `u32` | Select `IOP_SYSCK_DIV=1` for `>525 MHz` (`div64_u64` for line length) and use `1050 MHz` (Band 21, `2.1 Gbps/lane`, bit-exact 60.7 fps @ 12.3 MP 10-bit / 40.0 fps 12-bit / 240 fps 1080p / 351 fps 720p) or `900 MHz` (Band 20) in `drivers/imx477/imx477.c` + `csi1-imx477.dtso` |
| 4-lane IMX477 raw capture has 2–10 all-zero rows at bottom of frame | Either `vblank < 64` cuts off frame readout, or the cropped `1348×750` 2×2 binned mode lacks vertical `Y_ADD_END` margin (it needs `>= 2*height + 20`; the `2028`-wide binned modes read clean at exactly `2*height`) | Keep `IMX477_VBLANK_MIN = 64` and `Y_ADD_END - Y_ADD_STA + 1 >= 2*height + 20` on `1348×750` (`drivers/imx477/imx477.c`, `tools/dual_cam_web/{server,isp}.py`) |
| `SRGGB12` / `RG12` rejected by `j721e-csi2rx` (`/dev/video1`) | Stock Linux 7.3 `cdns-csi2rx.c` & `j721e-csi2rx.c` omit `RAW12` (`0x2c`) from `formats[]` | Apply `platform/yocto/layers/meta-ai64/recipes-kernel/linux/files/0002-media-csi2rx-add-raw12-bayer-formats.patch` (and use 12-bit `in_bits=12` VPAC0 VISS0 support in `drivers/vpac_viss/vpac_viss_hw.c`) |
| `vxe-enc` kernel oops on `>2048` resolution, or `1920×1080` DMABUF rejected, or stalls with `slices_per_picture=2` | (1) J721E VXE384MP2 silicon (`rev 0x3090a`) caps at **`2048×2048`** (`topaz_stream_create()` fails and stock `vxe_s_fmt()` derefs NULL); (2) `vxe-enc` requires `ALIGN_16(h)` backing bytes (`3,133,440` for `1920×1080`); (3) `vxe_v4l2.c` submits 1 coded buffer per frame so `slices_per_picture=2` stalls on frame 0 | Apply `platform/yocto/layers/meta-ai64/recipes-camera/ti-vxe-enc/files/0001-vxe-enc-linux-7.3-pipeline-and-safety-fixes.patch` (`2048×2048` cap, NULL check, `slices_per_picture=1` w/ `base_pipe++ % 2` for concurrent dual streams, 2-deep pipeline completion fix); MSC0 pads NV12 DMABUF backing size to `ALIGN(w,64)*ALIGN(h,16)*3/2` |

---

## Per-Component Build & Verify Commands

| Component | Build Command | Verify / Check |
| --- | --- | --- |
| Dual CSI & VXE384 DT overlays | `make -C platform/beagle-linux/overlays clean all` | Produces `csi0-imx219.dtbo`, `csi1-imx477.dtbo`, `csi1-vd66gy.dtbo`, `vxe384.dtbo` |
| 4-lane Sony IMX477 driver | `make -C drivers/imx477` (on board / `KDIR=...`) | `dmesg \| grep imx477` (`4-lane CSI-2, 1050 MHz link, IOP div=1 mpy=175`) |
| Bare-metal R5F firmware (Option 1) | `make -C firmware/vpac_viss_r5f clean all` | Produces `j7-main-r5f0_0-fw` (~19.7 KB `.text`) |
| Linux R5F M2M driver (Option 1) | `make -C drivers/vpac_viss_r5f` (on board / `KDIR=...`) | `cat /sys/devices/platform/ti-vpac-viss-r5f/stats` |
| Linux A72 M2M driver (Option 2) | `make -C drivers/vpac_viss_linux` (on board / `KDIR=...`) | `cat /sys/devices/platform/ti-vpac-viss/stats` (`VISS0 + MSC0, UTC1 ch 48..52`) |
| Zero-copy C recorder (`ai64-capture`) | `gcc -O2 -pthread tools/vpac_isp/ai64_capture.c -o ai64-capture` | `ai64-capture --mode h264 -W 2028 -H 1128 -s 1920x1080 -r 60 -n 120` |
| Python tools & shell scripts | `python3 -m py_compile tools/vpac_isp/*.py tools/dual_cam_web/*.py` | `bash -n platform/beagle-linux/scripts/*.sh tools/dual_cam_web/run.sh` |
| SVG benchmark charts | `python3 tools/gen_charts.py` | Regenerates `docs/assets/isp-bench-{dark,light}.svg` |
| Yocto Poky 7.3 image | `KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml` | Produces `ai64-camera-image-beaglebone-ai64.rootfs.wic.xz` (~95 MiB) |
