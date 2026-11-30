#!/usr/bin/env python3
"""Patch J721E GP sysfw.itb rm-cfg.bin to assign 16 VPAC_TC1 (NRT) External UTC
DMA channels & rings (252..267) to Linux A72 (host 12) while keeping 172..251
(all 32 VPAC_TC0 + 48 VPAC_TC1 channels) on MAIN_0_R5_0 (host 35).

This allows BOTH:
  - Option 1: pure Linux A72 VPAC/VISS kernel driver (using channels 252..267)
  - Option 2: bare-metal MAIN_0_R5_0 (mcu2_0) VPAC/VISS firmware (using 172..251)
to run cleanly on the same J721E GP board without rebuilding U-Boot SPL.
"""

from __future__ import annotations

import argparse
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

TYPE_RA_UDMAP_TX_EXT = 0x34C4
TYPE_UDMAP_TX_ECHAN = 0x350E
HOST_A72_LINUX = 12
HOST_MAIN_0_R5_0 = 35


def patch_rm_cfg_blob(raw: bytes, a72_count: int = 16) -> bytes:
    abi_maj, abi_min = struct.unpack_from("<BB", raw, 0)
    hc_magic, hc_size = struct.unpack_from("<HH", raw, 2)
    if hc_magic != 0x4C41:
        raise ValueError(f"Unexpected host_cfg magic 0x{hc_magic:04x}")

    res_off = 2 + hc_size
    ra_magic, ra_subhdr_size, entries_size, reserved = struct.unpack_from("<HHHH", raw, res_off)
    if ra_magic != 0x7B25 or ra_subhdr_size != 8:
        raise ValueError(f"Unexpected resasg header magic=0x{ra_magic:04x} size={ra_subhdr_size}")
    if res_off + 8 + entries_size != len(raw):
        raise ValueError("rm-cfg.bin length mismatch")

    entries = []
    n_entries = entries_size // 8
    for i in range(n_entries):
        entries.append(struct.unpack_from("<HHHBB", raw, res_off + 8 + i * 8))

    # Check if already patched for HOST_A72_LINUX
    for start, num, typ, host, rsv in entries:
        if typ == TYPE_UDMAP_TX_ECHAN and host == HOST_A72_LINUX:
            print(f"Already patched: A72 owns UDMAP_TX_ECHAN {start}..{start + num - 1}")
            return raw

    # Replace two zero-length placeholder entries so rm-cfg.bin keeps its exact
    # original byte size (3710 bytes) and entry count (418 entries).
    new_entries = []
    patched_types = set()
    dropped_zeros = 0
    for start, num, typ, host, rsv in entries:
        if num == 0 and dropped_zeros < 2 and typ not in (TYPE_RA_UDMAP_TX_EXT, TYPE_UDMAP_TX_ECHAN):
            dropped_zeros += 1
            continue
        if typ in (TYPE_RA_UDMAP_TX_EXT, TYPE_UDMAP_TX_ECHAN) and host == HOST_MAIN_0_R5_0 and start == 172 and num == 96:
            r5_num = num - a72_count
            a72_start = start + r5_num
            new_entries.append((start, r5_num, typ, host, rsv))
            new_entries.append((a72_start, a72_count, typ, HOST_A72_LINUX, 0))
            patched_types.add(typ)
            print(
                f"Split type 0x{typ:04x}: host {HOST_MAIN_0_R5_0} keeps {start}..{start + r5_num - 1} ({r5_num}), "
                f"host {HOST_A72_LINUX} gets {a72_start}..{a72_start + a72_count - 1} ({a72_count})"
            )
        else:
            new_entries.append((start, num, typ, host, rsv))

    if patched_types != {TYPE_RA_UDMAP_TX_EXT, TYPE_UDMAP_TX_ECHAN}:
        raise RuntimeError(f"Expected to split both 0x34c4 and 0x350e, only matched {patched_types}")

    new_entries_bytes = b"".join(struct.pack("<HHHBB", *e) for e in new_entries)
    new_header = struct.pack("<HHHH", ra_magic, ra_subhdr_size, len(new_entries_bytes), reserved)
    out = raw[:res_off] + new_header + new_entries_bytes
    print(f"rm-cfg.bin size: {len(raw)} -> {len(out)} bytes ({n_entries} -> {len(new_entries)} entries)")
    return out


def format_dts_bytes(data: bytes) -> str:
    return "[" + " ".join(f"{b:02x}" for b in data) + "]"


def patch_sysfw_itb(src: Path, dst: Path, a72_count: int = 16) -> None:
    dts = subprocess.check_output(["dtc", "-I", "dtb", "-O", "dts", str(src)], text=True, stderr=subprocess.DEVNULL)
    pat = re.compile(r"(rm-cfg\.bin\s*\{.*?data\s*=\s*)\[([^\]]+)\]", re.S)
    m = pat.search(dts)
    if not m:
        raise RuntimeError("Could not find rm-cfg.bin data property in sysfw.itb")

    old_blob = bytes(int(x, 16) for x in m.group(2).split())
    new_blob = patch_rm_cfg_blob(old_blob, a72_count=a72_count)

    if len(new_blob) == len(old_blob):
        # Exact same length -> patch in-place inside the original FIT image to preserve
        # all FIT offsets, alignment, and padding byte-for-byte.
        raw_itb = src.read_bytes()
        idx = raw_itb.find(old_blob)
        if idx < 0 or raw_itb.find(old_blob, idx + 1) >= 0:
            raise RuntimeError("Could not uniquely locate rm-cfg.bin bytes inside FIT image")
        out_itb = raw_itb[:idx] + new_blob + raw_itb[idx + len(old_blob) :]
        dst.write_bytes(out_itb)
        # Validate resulting DTB parses cleanly
        subprocess.run(["dtc", "-I", "dtb", "-O", "dts", "-o", "/dev/null", str(dst)], check=True, stderr=subprocess.DEVNULL)
        print(f"Patched FIT image in-place at offset 0x{idx:x}: {dst} ({dst.stat().st_size} bytes)")
        return

    new_dts = dts[: m.start(2) - 1] + format_dts_bytes(new_blob) + dts[m.end(2) + 1 :]
    with tempfile.NamedTemporaryFile("w", suffix=".dts", delete=False) as tf:
        tf.write(new_dts)
        dts_path = Path(tf.name)
    try:
        subprocess.run(["dtc", "-I", "dts", "-O", "dtb", "-o", str(dst), str(dts_path)], check=True)
    finally:
        dts_path.unlink(missing_ok=True)
    print(f"Wrote patched FIT image: {dst} ({dst.stat().st_size} bytes)")


def main() -> int:
    ap = argparse.ArgumentParser(description="Patch J721E GP sysfw.itb to allocate VPAC UTC channels to Linux A72")
    ap.add_argument("input_itb", type=Path)
    ap.add_argument("output_itb", type=Path)
    ap.add_argument("--a72-count", type=int, default=16, help="Number of VPAC_TC1 channels to assign to A72 (default 16)")
    args = ap.parse_args()
    patch_sysfw_itb(args.input_itb, args.output_itb, a72_count=args.a72_count)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
