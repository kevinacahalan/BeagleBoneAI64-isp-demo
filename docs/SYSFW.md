# Patching `sysfw.itb` for Pure Linux A72 VPAC0 Access (Option 2)

If you use **Option 1 (Bare-Metal R5F `mcu2_0` + `ti_vpac_viss_r5f.ko`)**, you do **not** need this document — Option 1 runs on 100% stock unmodified `sysfw.itb`.

This guide explains why stock TI `sysfw.itb` blocks **Option 2 (Pure Linux A72 `ti_vpac_viss.ko`)**, exactly what [`tools/vpac_isp/patch_sysfw_rm.py`](../tools/vpac_isp/patch_sysfw_rm.py) changes inside `rm-cfg.bin`, the BeagleBone AI-64 eMMC boot-order trap, complete Option 2 setup steps for Debian and Yocto, and how to recover if a bad `sysfw.itb` prevents boot.

---

## 1. Why Stock `sysfw.itb` Blocks Linux A72

VPAC0/VISS0 transfers frames between DDR and internal SL2 SRAM using **`VPAC0_DRU1` (`VPAC_TC1` External UTC)**. On TI K3 SoCs (J721E / TDA4VM), DMSC/SYSFW enforces host ownership of every UDMA channel and ring based on the **`rm-cfg.bin`** board-configuration blob packed inside `sysfw.itb`:

- Stock J721E GP `rm-cfg.bin` assigns **all 96** `VPAC_TC0`/`VPAC_TC1` External UTC rings (`0x34C4`, `RA_UDMAP_TX_EXT`) and channels (`0x350E`, `UDMAP_TX_ECHAN`), indices `172..267`, to **`MAIN_0_R5_0` (`host 35`)**.
- **Linux A72 (`host 12`) owns `0` VPAC UTC channels.**
- Without owned channels, DMSC rejects A72 TISCI `RM_UDMAP_TX_CH_CFG`, `RM_RING_CFG`, and `RM_PSIL_WRITE` calls.

---

## 2. What `tools/vpac_isp/patch_sysfw_rm.py` Changes Byte-for-Byte

`patch_sysfw_rm.py` modifies `rm-cfg.bin` directly inside the FIT image without rebuilding U-Boot, TF-A, or TI SDK:

1. Decompiles `sysfw.itb` with `dtc -I dtb -O dts` and extracts the `rm-cfg.bin` `data = [...]` byte array.
2. Validates the TISCI board-config header:
   - `host_cfg` magic `0x4C41` at offset `2`
   - `resasg` magic `0x7B25` (`subhdr_size == 8`) immediately after `host_cfg`
3. Iterates the 8-byte `<HHHBB` (`start`, `num`, `type`, `host`, `reserved`) resource entries and splits the `start=172, num=96, host=35` entry for **both** `0x34C4` (`RA_UDMAP_TX_EXT`) and `0x350E` (`UDMAP_TX_ECHAN`):
   - `MAIN_0_R5_0` (`host 35`) keeps **`172..251` (`80` channels)** — all 32 `VPAC_TC0` + 48 `VPAC_TC1` channels, so Option 1 (R5F `mcu2_0`) still works unchanged on the same board.
   - `HOST_A72_LINUX` (`host 12`) receives **`252..267` (`16` `VPAC_TC1` NRT channels = `UTC1 ch 48..63`)** — enough for Option 2 (`ti_vpac_viss.ko`).
4. Drops two zero-length (`num == 0`) placeholder entries from the table so `rm-cfg.bin` stays the **exact same byte size (3,710 bytes, 418 entries)**.
5. Writes the modified `rm-cfg.bin` **in-place** at its unique byte offset in `sysfw.itb` and verifies the resulting FIT image parses cleanly with `dtc`. Every FIT offset, alignment, and padding byte outside `rm-cfg.bin` stays bit-identical.

> **Silicon type note:** In-place patching works on J721E **GP** (General Purpose) BeagleBone AI-64 boards. HS-FS / HS-SE secure-boot FIT images verify signatures and require re-signing instead of in-place patching.

---

## 3. Critical BeagleBone AI-64 Trap: eMMC (`/dev/mmcblk0p1`) vs. microSD (`/dev/mmcblk1p1`)

On a standard BeagleBone AI-64 when you do **not** hold the `BOOT` button during power-on:

1. J721E ROM loads **`tiboot3.bin`** from onboard **eMMC FAT partition 1 (`/dev/mmcblk0p1`)** first, and the R5 SPL inside `tiboot3.bin` loads **`sysfw.itb`**, **`tispl.bin`**, and **`u-boot.img`** from that same partition.
2. `tiboot3.bin` sends `rm-cfg.bin` from that eMMC `sysfw.itb` to DMSC during early SPL — **before U-Boot ever looks at the microSD card**.
3. U-Boot then scans microSD (`/dev/mmcblk1p1`) for `/extlinux/extlinux.conf`, kernel, DTB, and overlays.

If you only patch `/boot/firmware/sysfw.itb` on the microSD card while eMMC still contains bootable firmware, **your patch is ignored at boot**. Patch `sysfw.itb` on **`/dev/mmcblk0p1`** (and always keep a `sysfw.itb.stock` backup there), or hold `BOOT` at power-on so ROM loads SPL + `sysfw.itb` from microSD.

---

## 4. Complete Option 2 Setup (Pure Linux A72 `ti_vpac_viss.ko`)

### On BeagleBoard Debian 13.8 (`v7.3-k3`)

**Prerequisites:** Camera overlays installed (`sudo ./platform/beagle-linux/scripts/setup-cameras.sh`), kernel headers (`/lib/modules/$(uname -r)/build`), `device-tree-compiler`, and `build-essential`. *(Note: re-running `install-beagle.sh` later will re-install Option 1 and re-enable `vpac-viss-r5f.service`.)*

```bash
# 1. Back up and patch sysfw.itb on eMMC partition 1 (/dev/mmcblk0p1)
sudo mkdir -p /mnt/emmc_boot
sudo mount /dev/mmcblk0p1 /mnt/emmc_boot
sudo cp -n /mnt/emmc_boot/sysfw.itb /mnt/emmc_boot/sysfw.itb.stock
python3 tools/vpac_isp/patch_sysfw_rm.py /mnt/emmc_boot/sysfw.itb.stock /tmp/sysfw.itb.patched
sudo cp /tmp/sysfw.itb.patched /mnt/emmc_boot/sysfw.itb
sync && sudo umount /mnt/emmc_boot

# 2. Disable Option 1 AND move its R5F firmware aside so remoteproc auto_boot
#    leaves mcu2_0 (5c00000.r5f) completely free, then reboot
sudo systemctl disable --now vpac-viss-r5f.service 2>/dev/null || true
sudo modprobe -r ti_vpac_viss_r5f 2>/dev/null || true
if [ -f /lib/firmware/j7-main-r5f0_0-fw ]; then
    sudo mv /lib/firmware/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw.disabled
fi
sudo reboot

# 3. After reboot: build, install, persist across reboots, and load ti_vpac_viss.ko
make -C drivers/vpac_viss_linux
sudo install -d "/lib/modules/$(uname -r)/updates"
sudo install -m 0644 drivers/vpac_viss_linux/ti_vpac_viss.ko "/lib/modules/$(uname -r)/updates/"
sudo depmod -a
printf '%s\n' v4l2-mem2mem videobuf2-dma-contig ti_vpac_viss | sudo tee /etc/modules-load.d/ti-vpac-viss.conf
sudo modprobe -a v4l2-mem2mem videobuf2-dma-contig ti_vpac_viss

# 4. Verify registration (both VISS0 ISP and MSC0 Scaler on UTC1 ch 48..52)
cat /sys/devices/platform/ti-vpac-viss/stats
# Expected: frames_ok=0 frames_err=0 ... utc=[48,49,50] msc_ok=0 msc_err=0 ... msc_utc=[51,52]
dmesg | grep 'UTC1 ch 48..52'
# Expected: ... Pure Linux A72 VPAC0 VISS0 (/dev/videoN) + MSC0 (/dev/videoM) registered (UTC1 ch 48..52)
```

### On Yocto Poky 7.3 (`ai64-camera-image`)

`ti_vpac_viss.ko` is already baked into the Yocto image, but `dtc` is not installed in the minimal rootfs — run `patch_sysfw_rm.py` on your host PC against the board's `sysfw.itb.stock`, then copy it back:

```bash
# 1. On the Yocto board: mount eMMC partition 1 and back up stock sysfw.itb
mkdir -p /mnt/emmc_boot && mount /dev/mmcblk0p1 /mnt/emmc_boot
cp -n /mnt/emmc_boot/sysfw.itb /mnt/emmc_boot/sysfw.itb.stock

# 2. On your host PC (with dtc installed): pull, patch, and push back
scp root@BOARD:/mnt/emmc_boot/sysfw.itb.stock /tmp/sysfw.itb.stock
python3 tools/vpac_isp/patch_sysfw_rm.py /tmp/sysfw.itb.stock /tmp/sysfw.itb.patched
scp /tmp/sysfw.itb.patched root@BOARD:/mnt/emmc_boot/sysfw.itb

# 3. On the Yocto board: disable Option 1, move R5F firmware aside so remoteproc
#    auto_boot does not launch mcu2_0, persist Option 2 module load, and reboot
systemctl disable --now vpac-viss-r5f.service
mv /lib/firmware/j7-main-r5f0_0-fw /lib/firmware/j7-main-r5f0_0-fw.disabled
printf '%s\n' v4l2-mem2mem videobuf2-dma-contig ti_vpac_viss > /etc/modules-load.d/ti-vpac-viss.conf
sync && umount /mnt/emmc_boot
reboot

# 4. After reboot: verify Option 2 auto-loaded (VISS0 + MSC0, R5F completely offline)
cat /sys/devices/platform/ti-vpac-viss/stats
# Expected: frames_ok=0 frames_err=0 ... utc=[48,49,50] msc_ok=0 msc_err=0 ... msc_utc=[51,52]
dmesg | grep 'UTC1 ch 48..52'
# Expected: ... Pure Linux A72 VPAC0 VISS0 (/dev/videoN) + MSC0 (/dev/videoM) registered (UTC1 ch 48..52)
```

*(To switch back to Option 1 later, remove `/etc/modules-load.d/ti-vpac-viss.conf`, move `/lib/firmware/j7-main-r5f0_0-fw.disabled` back to `/lib/firmware/j7-main-r5f0_0-fw`, and re-enable `vpac-viss-r5f.service`.)*

---

## 5. Restoring Stock `sysfw.itb` & Unbrick Recovery

- **If Linux still boots:**
  ```bash
  sudo mkdir -p /mnt/emmc_boot && sudo mount /dev/mmcblk0p1 /mnt/emmc_boot
  sudo cp /mnt/emmc_boot/sysfw.itb.stock /mnt/emmc_boot/sysfw.itb
  sync && sudo umount /mnt/emmc_boot && sudo reboot
  ```
- **If the board fails to boot after patching eMMC:**
  1. Power off the BeagleBone AI-64 and insert a known-good bootable microSD card (Debian or Yocto).
  2. **Hold the `BOOT` button** while applying power so J721E ROM bypasses eMMC and boots `tiboot3.bin` + stock `sysfw.itb` directly from microSD.
  3. Once Linux boots from microSD, mount `/dev/mmcblk0p1` and copy `sysfw.itb.stock` back over `sysfw.itb` as shown above.
