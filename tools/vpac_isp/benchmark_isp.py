#!/usr/bin/env python3
"""Head-to-head benchmark on live IMX219 1640x1232 RG10 frames:
  - A72 Software ISP (half-res 820x616 preview & full-res 1640x1232)
  - Option 1: Bare-Metal R5F mcu2_0 + Linux V4L2 M2M (ti-vpac-viss-r5f)
  - Option 2: Pure Linux A72 V4L2 M2M VPAC0/VISS0 (ti-vpac-viss)
"""
from __future__ import annotations

import argparse
import ctypes
import fcntl
import json
import os
import select
import sys
import time
from pathlib import Path

import cv2
import numpy as np

cv2.setNumThreads(1)

from vpac_m2m import (
    VIDIOC_DQBUF,
    VIDIOC_QBUF,
    V4L2_BUF_TYPE_VIDEO_CAPTURE,
    V4L2_BUF_TYPE_VIDEO_OUTPUT,
    V4L2_MEMORY_MMAP,
    VpacVissM2M,
    find_vpac_m2m_device,
    v4l2_buffer,
)


def read_cpu_times():
    """Return (proc_cpu_s, sys_busy_ticks, sys_total_ticks)."""
    ru = os.times()
    proc_s = ru.user + ru.system
    with open("/proc/stat", "r") as f:
        parts = [int(x) for x in f.readline().split()[1:]]
    idle = parts[3] + (parts[4] if len(parts) > 4 else 0)
    total = sum(parts)
    return proc_s, total - idle, total


def summarize(name: str, latencies_ms: list[float], wall_s: float, d_proc: float,
              d_sys_busy: int, d_sys_total: int, extra: dict | None = None):
    arr = np.array(latencies_ms, dtype=np.float64)
    n = len(arr)
    res = {
        "name": name,
        "frames": n,
        "mean_ms": round(float(arr.mean()), 3),
        "p50_ms": round(float(np.percentile(arr, 50)), 3),
        "p95_ms": round(float(np.percentile(arr, 95)), 3),
        "min_ms": round(float(arr.min()), 3),
        "max_ms": round(float(arr.max()), 3),
        "fps": round(n / wall_s, 1),
        "proc_cpu_pct": round(100.0 * d_proc / max(wall_s, 1e-6), 1),
        "sys_cpu_pct": round(100.0 * d_sys_busy / max(d_sys_total, 1), 1),
    }
    if extra:
        res.update(extra)
    print(
        f"[{name}]\n"
        f"  latency: mean={res['mean_ms']:.2f} ms  p50={res['p50_ms']:.2f} ms  "
        f"p95={res['p95_ms']:.2f} ms  min={res['min_ms']:.2f} ms\n"
        f"  throughput: {res['fps']:.1f} FPS | A72 proc CPU: {res['proc_cpu_pct']:.1f}% "
        f"(of 1 core) | sys CPU: {res['sys_cpu_pct']:.1f}% (of 2 cores)"
    )
    if extra:
        print("  hw_stats:", extra)
    return res


def bench_sw_isp(raw: bytes, w: int, h: int, iters: int, isp_dir: str):
    sys.path.insert(0, isp_dir)
    from isp import BayerIsp, IspSettings

    results = []

    # 1. Software ISP half-res 820x616 preview (current dual_cam_web path)
    isp = BayerIsp("RGGB", 10, 64)
    settings = IspSettings(awb=True, gamma=2.2)
    bgr, st = isp.process_preview(raw, w, h, settings)
    lats = []
    p0, sb0, st0 = read_cpu_times()
    t_wall0 = time.perf_counter()
    for _ in range(iters):
        t0 = time.perf_counter()
        bgr, _ = isp.process_preview(raw, w, h, settings)
        lats.append((time.perf_counter() - t0) * 1000.0)
    wall = time.perf_counter() - t_wall0
    p1, sb1, st1 = read_cpu_times()
    results.append(summarize("SW ISP (A72 NEON/NumPy, half-res 820x616 BGR)", lats, wall, p1 - p0, sb1 - sb0, st1 - st0))

    # 2. Software ISP full-res 1640x1232 (OpenCV cvtColor RGGB->BGR + AWB + sRGB LUT)
    raw_u16 = np.frombuffer(raw, dtype=np.uint16).reshape((h, w))
    r_gain, b_gain = st.r_gain, st.b_gain
    x = np.arange(1024, dtype=np.float32)
    lin = np.clip((x - 64.0) / 959.0, 0.0, 1.0)
    lut_r = (np.power(np.clip(lin * r_gain, 0.0, 1.0), 1.0 / 2.2) * 255.0 + 0.5).astype(np.uint8)
    lut_g = (np.power(lin, 1.0 / 2.2) * 255.0 + 0.5).astype(np.uint8)
    lut_b = (np.power(np.clip(lin * b_gain, 0.0, 1.0), 1.0 / 2.2) * 255.0 + 0.5).astype(np.uint8)

    def sw_fullres():
        # OpenCV BayerBG2BGR matches RGGB in OpenCV naming; convert 16-bit -> 8-bit via LUT after demosaic
        bgr16 = cv2.cvtColor(raw_u16, cv2.COLOR_BayerBG2BGR)
        bgr16 = np.minimum(bgr16, 1023)
        out = np.empty((h, w, 3), dtype=np.uint8)
        out[:, :, 0] = lut_b[bgr16[:, :, 0]]
        out[:, :, 1] = lut_g[bgr16[:, :, 1]]
        out[:, :, 2] = lut_r[bgr16[:, :, 2]]
        return out

    _ = sw_fullres()
    lats = []
    p0, sb0, st0 = read_cpu_times()
    t_wall0 = time.perf_counter()
    for _ in range(min(iters, 30)):
        t0 = time.perf_counter()
        _ = sw_fullres()
        lats.append((time.perf_counter() - t0) * 1000.0)
    wall = time.perf_counter() - t_wall0
    p1, sb1, st1 = read_cpu_times()
    results.append(summarize("SW ISP (A72 OpenCV, full-res 1640x1232 BGR)", lats, wall, p1 - p0, sb1 - sb0, st1 - st0))

    # 3. SW ISP half-res + JPEG Q=82 (end-to-end web frame)
    lats = []
    p0, sb0, st0 = read_cpu_times()
    t_wall0 = time.perf_counter()
    for _ in range(iters):
        t0 = time.perf_counter()
        bgr, _ = isp.process_preview(raw, w, h, settings)
        cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
        lats.append((time.perf_counter() - t0) * 1000.0)
    wall = time.perf_counter() - t_wall0
    p1, sb1, st1 = read_cpu_times()
    results.append(summarize("SW ISP half-res 820x616 + JPEG Q=82", lats, wall, p1 - p0, sb1 - sb0, st1 - st0))
    return results


def read_sysfs_stats(driver: str) -> dict:
    for p in (
        "/sys/devices/platform/ti-vpac-viss/stats",
        "/sys/devices/platform/ti-vpac-viss-r5f/stats",
    ):
        if os.path.exists(p):
            txt = Path(p).read_text().strip()
            return {"sysfs_path": p, "raw": txt}
    return {}


def bench_vpac(raw: bytes, w: int, h: int, iters: int, label: str):
    results = []
    arr = np.frombuffer(raw, dtype=np.uint16).reshape((h, w))
    r_m = max(float(arr[0::8, 0::8].mean()) - 64.0, 1.0)
    g_m = max(float(((arr[0::8, 1::8].astype(np.float32) + arr[1::8, 0::8].astype(np.float32)) * 0.5).mean()) - 64.0, 1.0)
    b_m = max(float(arr[1::8, 1::8].mean()) - 64.0, 1.0)
    r_gain = float(np.clip(g_m / r_m, 0.55, 2.8))
    b_gain = float(np.clip(g_m / b_m, 0.55, 3.0))

    with VpacVissM2M(width=w, height=h) as m2m:
        m2m.set_isp_params(r_gain=r_gain, b_gain=b_gain, black_level=64, gamma=True, ccm=True)
        # Pre-load input DMA buffer once for zero-copy DMABUF-equivalent benchmark
        m2m._out_mm.seek(0)
        m2m._out_mm.write(raw[: m2m.in_size])

        obuf = v4l2_buffer()
        obuf.type = V4L2_BUF_TYPE_VIDEO_OUTPUT
        obuf.memory = V4L2_MEMORY_MMAP
        obuf.index = 0
        obuf.bytesused = m2m.in_size

        cbuf = v4l2_buffer()
        cbuf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE
        cbuf.memory = V4L2_MEMORY_MMAP
        cbuf.index = 0

        def run_one_hw():
            fcntl.ioctl(m2m.fd, VIDIOC_QBUF, cbuf)
            fcntl.ioctl(m2m.fd, VIDIOC_QBUF, obuf)
            r, _, _ = select.select([m2m.fd], [], [], 1.0)
            if not r:
                raise TimeoutError("VPAC M2M timeout")
            fcntl.ioctl(m2m.fd, VIDIOC_DQBUF, cbuf)
            fcntl.ioctl(m2m.fd, VIDIOC_DQBUF, obuf)

        # Warmup (configures VISS LUTs/CFA once)
        run_one_hw()

        # 1. Pure Zero-Copy V4L2 M2M (1640x1232 RG10 -> YUYV)
        lats = []
        p0, sb0, st0 = read_cpu_times()
        t_wall0 = time.perf_counter()
        for _ in range(iters):
            t0 = time.perf_counter()
            run_one_hw()
            lats.append((time.perf_counter() - t0) * 1000.0)
        wall = time.perf_counter() - t_wall0
        p1, sb1, st1 = read_cpu_times()
        results.append(summarize(
            f"{label}: Zero-Copy V4L2 M2M (1640x1232 RG10->YUYV)",
            lats, wall, p1 - p0, sb1 - sb0, st1 - st0,
            extra=read_sysfs_stats(m2m.driver),
        ))

        # 2. Zero-Copy V4L2 M2M + YUYV->BGR full-res 1640x1232
        yuyv_view = np.frombuffer(m2m._cap_mm, dtype=np.uint8, count=m2m.out_size).reshape((h, w, 2))
        lats = []
        p0, sb0, st0 = read_cpu_times()
        t_wall0 = time.perf_counter()
        for _ in range(iters):
            t0 = time.perf_counter()
            run_one_hw()
            bgr = cv2.cvtColor(yuyv_view, cv2.COLOR_YUV2BGR_YUYV)
            lats.append((time.perf_counter() - t0) * 1000.0)
        wall = time.perf_counter() - t_wall0
        p1, sb1, st1 = read_cpu_times()
        results.append(summarize(
            f"{label}: Zero-Copy + YUYV->BGR (full-res 1640x1232)",
            lats, wall, p1 - p0, sb1 - sb0, st1 - st0,
        ))

        # 3. Zero-Copy V4L2 M2M + 2x subsample YUYV->BGR (820x616) + JPEG Q=82 (web stream path)
        # Note: YUYV 2x horizontal decimation keeps exact YUYV macro-pixels (every 2nd 4-byte pair, every 2nd row!)
        yuyv_u32 = np.frombuffer(m2m._cap_mm, dtype=np.uint32, count=w * h // 2).reshape((h, w // 2))
        lats = []
        p0, sb0, st0 = read_cpu_times()
        t_wall0 = time.perf_counter()
        for _ in range(iters):
            t0 = time.perf_counter()
            run_one_hw()
            # Fast 2x downscale in YUYV domain: (h/2, w/4) uint32 -> (h/2, w/2, 2) uint8 -> 820x616 BGR!
            sub_yuyv = np.ascontiguousarray(yuyv_u32[::2, ::2]).view(np.uint8).reshape((h // 2, w // 2, 2))
            bgr = cv2.cvtColor(sub_yuyv, cv2.COLOR_YUV2BGR_YUYV)
            cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, 82])
            lats.append((time.perf_counter() - t0) * 1000.0)
        wall = time.perf_counter() - t_wall0
        p1, sb1, st1 = read_cpu_times()
        results.append(summarize(
            f"{label}: Zero-Copy + 820x616 BGR + JPEG Q=82",
            lats, wall, p1 - p0, sb1 - sb0, st1 - st0,
        ))
        del yuyv_view, yuyv_u32
    return results


def capture_live_raw(out_path: str, width: int, height: int, isp_dir: str) -> bytes:
    """Discover CSI0 IMX219, configure media pads, and capture one live RG10 frame."""
    if isp_dir not in sys.path:
        sys.path.insert(0, isp_dir)
    from v4l2_capture import V4L2MmapCapture, configure_media_pipeline, discover_cameras

    cams = discover_cameras()
    if "csi0" not in cams:
        raise RuntimeError(f"CSI0 IMX219 not found via media-ctl (discovered: {list(cams)})")
    info = cams["csi0"]
    configure_media_pipeline(info, "SRGGB10_1X10", width, height)
    cap = V4L2MmapCapture(info.video_dev, width, height, "RG10", num_buffers=4)
    try:
        cap.open_and_start()
        raw = None
        for _ in range(5):
            raw = cap.read_frame(timeout_s=2.0)
    finally:
        cap.close()
    if raw is None or len(raw) < width * height * 2:
        raise RuntimeError(f"Failed to capture live RG10 frame from {info.video_dev}")
    raw = raw[: width * height * 2]
    Path(out_path).write_bytes(raw)
    print(f"[capture] Saved {len(raw)} bytes from {info.video_dev} ({info.sensor_entity}) -> {out_path}")
    return raw


if __name__ == "__main__":
    default_isp_dir = str(Path(__file__).resolve().parent.parent / "dual_cam_web")
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default="/tmp/imx219_live.raw", help="Path to 16-bit unpacked RG10 raw frame")
    ap.add_argument("--capture", action="store_true", help="Auto-discover CSI0 IMX219, configure media pads, and capture --raw first")
    ap.add_argument("--width", type=int, default=1640)
    ap.add_argument("--height", type=int, default=1232)
    ap.add_argument("--iters", type=int, default=100)
    ap.add_argument("--mode", choices=["sw", "vpac"], required=True)
    ap.add_argument("--label", default="VPAC")
    ap.add_argument("--isp-dir", default=default_isp_dir)
    ap.add_argument("--json-out", default="")
    args = ap.parse_args()

    if args.capture:
        raw = capture_live_raw(args.raw, args.width, args.height, args.isp_dir)
    else:
        raw = open(args.raw, "rb").read(args.width * args.height * 2)
    if args.mode == "sw":
        res = bench_sw_isp(raw, args.width, args.height, args.iters, args.isp_dir)
    else:
        res = bench_vpac(raw, args.width, args.height, args.iters, args.label)
    if args.json_out:
        Path(args.json_out).write_text(json.dumps(res, indent=2))
