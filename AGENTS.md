# AGENTS.md — Hardware & Engineering Reference for `BeagleBoneAI64-isp-demo`

This file gives AI coding agents and driver engineers the verified J721E (TDA4VM) addresses, resource ownership, silicon quirks, failure signatures, and per-component build/verify commands in one place.

For the full register-level walkthrough of the 8-stage VISS0 pipeline and J721E silicon discoveries, also read [`docs/VPAC_ISP_COMPARISON.md` §3](docs/VPAC_ISP_COMPARISON.md#3-hardware-architecture--j721e-silicon-discoveries). For `sysfw.itb` byte-level patching, read [`docs/SYSFW.md`](docs/SYSFW.md).

---

## Physical Memory & Register Map (J721E / TDA4VM)

| Physical Address | Size | Region / Block | Notes |
| --- | --- | --- | --- |
| `0x00000000` | 32 KiB | R5F `mcu2_0` ATCM | Startup vectors & MPU init (`firmware/vpac_viss_r5f/start.S`) |
| `0x0F000000` | 16 MiB | `VPAC0` MMIO window | Mapped Strongly-Ordered on R5F (MPU Region 3) |
| `0x0F008000` | 16 KiB | `VPAC0_HTS` base | Hardware Thread Scheduler (`PIPE0` VISS0, `PIPE1` MSC0; `vpac_viss_hw.h:55`) |
| `0x0F080000` | 384 KiB | `VPAC0_VISS0` base | LSE (`+0x400`), GLBCE (`+0x3800`), CFA (`+0x8000`), FlexCC (`+0x10000`), RAWFE (`+0x20000`), H3A (`+0x20400`), LSC (`+0x28000`), NSF4V (`+0x40000`), EE (`+0x50000`) |
| `0x0F1C0000` | 4 KiB | `VPAC0_MSC0` base | 5-tap 32-phase polyphase scaler (Core `+0x0`, LSE `+0x800`; `HTS PIPE1 / HWA4 / DMA32 / DMA304`) |
| `0x0F300000` | 512 KiB | `VPAC0_DRU1` base | External UTC (`VPAC_TC1`; Type-9 3D TRs only `8, 9, 10, 11` — not Type 15; `vpac_viss_hw.h:61`) |
| `0x4F00000000` (`0x00000000` local) | 512 KiB | `VPAC0_SL2` SRAM | VISS0 in 48-line ring (`+0x00000`, 192 KiB), H3A 8×6 (`+0x30000`, 8 KiB), MSC0 in 16-line (`+0x40000`), MSC0 out 8-line (`+0x50000`), VISS0 out0 16-line (`+0x60000`, 64 KiB), out1 16-line (`+0x70000`, 64 KiB) |
| `0x30000000` | 256 MiB | NAVSS0 MMIO window | SProxy, UDMAP, RingAcc, Mailboxes (R5F MPU Region 4, Strongly-Ordered) |
| `0x31F81000` | 512 B | `mailbox0_cluster1` (`NAVSS0_MBOX_0_CLUSTER_1`) | `5c00000.r5f` remoteproc mailbox: FIFO 1 RX (`+0x44`, status `+0xC4`), FIFO 0 TX (`+0x40`); handles `RP_MBOX_SHUTDOWN` (`0xFFFFFF14` → `0xFFFFFF15`) |
| `0xA2000000` | 1 MiB | R5F SHM + UDMA rings | Stock `memory@a2000000`; Normal Non-Cacheable (MPU Region 1); IPC struct at `+0x0`, LSC table at `+VPAC_R5F_LSC_OFF` |
| `0xA2100000` | 4 KiB | R5F resource table | `RSCTBL` in `linker.ld` (minimal `ver=1, num=0`, inside stock 15 MiB `memory@a2100000` carveout) |
| `0xA2200000` | 2 MiB | R5F firmware DDR | `DDR` in `linker.ld`; Executable Normal WBWA (MPU Region 2; ARMv7-R defaults `0xA0000000..0xBFFFFFFF` to XN) |

---

## VPAC External UTC Channel Ownership (`rm-cfg.bin`)

| Resource Type | ID | Range | Stock `sysfw.itb` Owner | Patched `sysfw.itb` Owner (`patch_sysfw_rm.py`) | Driver Usage |
| --- | --- | --- | --- | --- | --- |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `172..203` (`VPAC_TC0`) | `MAIN_0_R5_0` (`host 35`) | `MAIN_0_R5_0` (`host 35`) | Reserved |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `204..208` (`UTC1 ch 0..4`) | `MAIN_0_R5_0` (`host 35`) | `MAIN_0_R5_0` (`host 35`) | **Option 1 (R5F):** VISS0 ch `0..2`, MSC0 ch `3..4` |
| `RA_UDMAP_TX_EXT` & `UDMAP_TX_ECHAN` | `0x34C4` / `0x350E` | `252..267` (`UTC1 ch 48..63`) | `MAIN_0_R5_0` (`host 35`) | **`HOST_A72_LINUX` (`host 12`)** | **Option 2 (Pure Linux A72):** VISS0 ch `48..49` |

External UTC PSI-L activation does **not** use `TISCI_MSG_RM_PSIL_PAIR` (returns `-EINVAL`). Set `DRU1_CHNRT_CFG(j) = BIT_ULL(19)` (`OWNER = PSI-L`), configure `TX_ECHAN`, and write `BIT(31)` to `PSILCFG_REG_ENABLE (0x0002)` and `PSILCFG_REG_RT_ENABLE (0x0408)` on PSI-L thread `0x4840 + utc_ch` via `TISCI_MSG_RM_PSIL_WRITE (0x1283)`.

---

## Symptom → Cause → Fix

| Symptom | Root Cause | Fix / Reference |
| --- | --- | --- |
| `STREAMON` succeeds on CSI1 VD66GY, `0` frames, `0` CSI errors | STEVAL-66GYMAI1 on PCB4188D swaps MIPI P/N differential pairs vs. RPi 22-pin pinout | Set `lane-polarities = <1 1 1>;` on the VD66GY endpoint (`platform/beagle-linux/overlays/k3-j721e-beagleboneai64-csi1-vd66gy.dtso`) |
| `pinctrl-single ... -EINVAL` when applying camera overlays | Base `k3-j721e-beagleboneai64.dtb` already binds `csi0/1_gpio_pins_default` to `&main_gpio0` and muxes `main_i2c1`/`main_i2c5` | Never re-request those pinmux groups in `.dtso` overlays (`docs/CAMERAS.md`) |
| `sysfw.itb` patch has no effect; Option 2 still gets TISCI `-EACCES`/`-EINVAL` | ROM boots `tiboot3.bin` (whose R5 SPL loads `sysfw.itb`) from onboard eMMC (`/dev/mmcblk0p1`) before U-Boot scans microSD | Patch `sysfw.itb` on `/dev/mmcblk0p1` (keep `sysfw.itb.stock`), or hold `BOOT` to boot SPL from microSD (`docs/SYSFW.md`) |
| `R5F firmware not ready (magic=... state=...)` on `ti_vpac_viss_r5f` load | `/lib/firmware/j7-main-r5f0_0-fw` missing, `5c00000.r5f` offline, or TI `ti-eth-fw-j721e` collided | Verify `/lib/firmware/j7-main-r5f0_0-fw` (~16.9 KB `.text`, ~32 KB ELF) and check `/sys/bus/platform/devices/5c00000.r5f/remoteproc/remoteproc*/state` |
| Single `echo stop` does not stop `5c00000.r5f` | `remoteproc` defaults to `auto_boot = true`; an unconditional second `echo start` raises power refcount to 2 | Always guard `echo start` with `[ "$(cat "$RPROC/state")" != "running" ]` |
| `notify_shutdown_rproc: timeout` on TI `linux-ti-staging 6.18` `echo stop` | TI kernel sends `RP_MBOX_SHUTDOWN` (`0xFFFFFF14`) and waits for `0xFFFFFF15` | Handled in `firmware/vpac_viss_r5f/main.c` via `0x31F81000` FIFO 1 RX / FIFO 0 TX |
| `discover_cameras()` returns `{}` on Yocto `linux-ti-staging 6.18` | TI multi-stream `j721e-csi2rx` names capture nodes `*.ticsi2rx context 0` with an extra `*.ticsi2rx` subdev | Supported in `tools/dual_cam_web/v4l2_capture.py` (`discover_cameras()` + `configure_media_pipeline()`) |
| IMX219 shows 1/4-corner crop & caps at 15 FPS on Yocto `6.18` | TI `linux-ti-staging 6.18` `imx219_get_binning()` reads crop from pad `0` instead of `IMX219_PAD_IMAGE` (pad `1`), disabling 2×2 analog binning | Patched by `platform/yocto/layers/meta-ai64/recipes-kernel/linux/files/0002-media-i2c-imx219-fix-binning-crop-pad.patch` |
| Vertical 1–3 px stair-step seam at `x=128` in MSC0 output | HTS producer `DEPTH` equaled SL2 ring line count, letting DMA32 wrap onto active 5-tap lines | Keep SL2 rings strictly larger than HTS depths: `VPAC_MSC_IN_LINES=16 / DEPTH=8`, `OUT_LINES=8 / DEPTH=4` (`drivers/vpac_viss/vpac_viss_hw.h`) |
| Intermittent 1–2 px horizontal tear / stale-row band (`dy = -28`) on live VISS0 stream every few seconds | VISS0 `NSF4V` + `EE` vertical latency exceeded the 20-line HTS `DMA0` preload threshold (`VPAC_CBUF_IN_LINES=28 / THRESH=20 / DEPTH=28`), letting `LSE_IN0` underrun `DMA0` during DDR contention | Use 48-line VISS0 input SL2 ring with `THRESHOLD=32 / DEPTH=40` (and 16-line `OUT0/OUT1` rings with `DEPTH=8`) in `drivers/vpac_viss/vpac_viss_hw.{h,c}` |
| `modprobe v4l2-mem2mem videobuf2-dma-contig` silently skips second module | `modprobe` treats arguments after the first as module parameters unless `-a` is passed | Use `modprobe -a v4l2-mem2mem videobuf2-dma-contig` |

---

## Per-Component Build & Verify Commands

| Component | Build Command | Verify / Check |
| --- | --- | --- |
| Dual CSI DT overlays | `make -C platform/beagle-linux/overlays clean all` | Produces `csi0-imx219.dtbo` + `csi1-vd66gy.dtbo` |
| Bare-metal R5F firmware (Option 1) | `make -C firmware/vpac_viss_r5f clean all` | Produces `j7-main-r5f0_0-fw` (~16.9 KB `.text`) |
| Linux R5F M2M driver (Option 1) | `make -C drivers/vpac_viss_r5f` (on board / `KDIR=...`) | `cat /sys/devices/platform/ti-vpac-viss-r5f/stats` |
| Linux A72 M2M driver (Option 2) | `make -C drivers/vpac_viss_linux` (on board / `KDIR=...`) | `cat /sys/devices/platform/ti-vpac-viss/stats` |
| Python tools & shell scripts | `python3 -m py_compile tools/vpac_isp/*.py tools/dual_cam_web/*.py` | `bash -n platform/beagle-linux/scripts/*.sh tools/dual_cam_web/run.sh` |
| SVG benchmark charts | `python3 tools/gen_charts.py` | Regenerates `docs/assets/isp-bench-{dark,light}.svg` |
| Yocto Poky 6.18 image | `KAS_BUILD_DIR=platform/yocto/build ./kas-container build platform/yocto/kas/ai64-poky.yml` | Produces `ai64-camera-image-beaglebone-ai64.rootfs.wic.xz` (~95 MiB) |
