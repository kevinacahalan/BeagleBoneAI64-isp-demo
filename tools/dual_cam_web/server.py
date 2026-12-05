#!/usr/bin/env python3
"""Dual CSI Camera Live Streaming Server for BeagleBone AI-64 (IMX219 + VD66GY)."""

from __future__ import annotations

import argparse
import json
import mimetypes
import os
import signal
import socket
import sys
import threading
import time
from datetime import datetime
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Optional
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

# Avoid competing OpenCV thread pools across two concurrent camera threads on dual-core A72
cv2.setNumThreads(1)

from isp import BayerIsp, FrameStats, Imx219SoftwareAE, IspSettings
from vpac_m2m import VpacVissM2M, find_vpac_m2m_device
from v4l2_capture import (
    MediaCameraInfo,
    SubdevControls,
    V4L2MmapCapture,
    V4L2_CID_ANALOGUE_GAIN,
    V4L2_CID_AUTO_EXPOSURE_BIAS,
    V4L2_CID_DIGITAL_GAIN,
    V4L2_CID_EXPOSURE,
    V4L2_CID_EXPOSURE_AUTO,
    V4L2_CID_VBLANK,
    configure_media_pipeline,
    discover_cameras,
)

STATIC_DIR = Path(__file__).resolve().parent / "static"


class CameraWorker:
    """Dedicated capture + ISP + AE thread for one CSI camera."""

    def __init__(self, info: MediaCameraInfo):
        self.info = info
        self.is_imx219 = info.driver == "imx219"

        if self.is_imx219:
            self.width = 1640
            self.height = 1232
            self.mbus_fmt = "SRGGB10_1X10"
            self.fourcc = "RG10"
            self.isp = BayerIsp(bayer="RGGB", bits=10, black_level=64)
            self.sw_ae: Optional[Imx219SoftwareAE] = Imx219SoftwareAE(target_luma=0.24)
            self.sensor_label = "Sony IMX219"
            self.port_label = "CSI0"
            self.shutter_type = "Rolling shutter"
            self.bit_depth = 10
        else:
            self.width = 1120
            self.height = 1360
            self.mbus_fmt = "SGRBG8_1X8"
            self.fourcc = "GRBG"
            self.isp = BayerIsp(bayer="GRBG", bits=8, black_level=0)
            self.sw_ae = None
            self.sensor_label = "ST VD66GY"
            self.port_label = "CSI1"
            self.shutter_type = "Global shutter"
            self.bit_depth = 8

        self.settings = IspSettings()
        self.ae_enabled: bool = True
        self.ae_target: float = 0.24
        self.ev_bias: int = 8  # VD66GY index 0..16 (8 = 0.0 EV)
        self.exposure: int = 1600 if self.is_imx219 else 1420
        self.analogue_gain: int = 160 if self.is_imx219 else 0
        self.vblank: int = 475 if self.is_imx219 else 804

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._subdev: Optional[SubdevControls] = None
        self._cap: Optional[V4L2MmapCapture] = None
        self._vpac: Optional[VpacVissM2M] = None

        self.hw_isp_available: bool = False
        self.hw_isp_enabled: bool = False
        self.hw_isp_backend: str = ""
        self.hw_vpac_ms: float = 0.0

        self.latest_jpeg: Optional[bytes] = None
        self.latest_raw: Optional[bytes] = None
        self.latest_hw_yuyv: Optional[bytes] = None
        self.latest_hw_bgr: Optional[np.ndarray] = None
        self._want_snapshot = threading.Event()
        self.latest_seq: int = 0
        self.latest_stats = FrameStats()
        self.fps: float = 0.0
        self.proc_ms: float = 0.0
        self.frame_count: int = 0
        self.timeout_count: int = 0
        self.status: str = "initializing"
        self.error: Optional[str] = None
        self.preview_res: tuple[int, int] = (0, 0)

    def start(self) -> None:
        self._thread = threading.Thread(target=self._run, name=f"cam-{self.info.cam_id}", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        with self._cond:
            self._cond.notify_all()
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=3.0)

    def _init_sensor_controls(self) -> None:
        assert self._subdev is not None
        if self.is_imx219:
            self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, 256)
            self._subdev.set_ctrl(V4L2_CID_VBLANK, self.vblank)
            self._subdev.set_ctrl(V4L2_CID_EXPOSURE, self.exposure)
            self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, self.analogue_gain)
            if self.sw_ae:
                self.sw_ae.sync_from_manual(self.exposure, self.vblank, self.analogue_gain)
        else:
            # VD66GY hardware AE enabled by default (0 = Auto Mode)
            self._subdev.set_ctrl(V4L2_CID_EXPOSURE_AUTO, 0 if self.ae_enabled else 1)
            self._subdev.set_ctrl(V4L2_CID_AUTO_EXPOSURE_BIAS, self.ev_bias)

    def _run(self) -> None:
        try:
            configure_media_pipeline(self.info, self.mbus_fmt, self.width, self.height)
            self._subdev = SubdevControls(self.info.sensor_subdev)
            self._init_sensor_controls()

            self._cap = V4L2MmapCapture(
                self.info.video_dev,
                self.width,
                self.height,
                self.fourcc,
                num_buffers=4,
                export_dmabuf=self.is_imx219,
            )
            self._cap.open_and_start()
            self.width = self._cap.width
            self.height = self._cap.height

            if self.is_imx219:
                found_vpac = find_vpac_m2m_device()
                if found_vpac is not None:
                    try:
                        self._vpac = VpacVissM2M(
                            dev_path=found_vpac[0],
                            width=self.width,
                            height=self.height,
                            in_fourcc=self.fourcc,
                            out_fourcc="YUYV",
                            dmabuf_in=True,
                            dmabuf_count=4,
                        )
                        with self._lock:
                            self.hw_isp_available = True
                            self.hw_isp_enabled = True
                            self.hw_isp_backend = self._vpac.card
                    except Exception as exc:
                        sys.stderr.write(f"[csi0] VPAC M2M init skipped: {exc}\n")
                        self._vpac = None

            with self._lock:
                self.status = "streaming"
                self.error = None

            last_t = time.monotonic()
            cached_stats = FrameStats()
            while not self._stop_event.is_set():
                grabbed = self._cap.grab_frame(timeout_s=1.5)
                if grabbed is None:
                    with self._lock:
                        self.timeout_count += 1
                    continue

                buf_idx, mm, nbytes, dmabuf_fd = grabbed
                raw: Optional[bytes] = None
                hw_bgr_full: Optional[np.ndarray] = None
                vpac_ms = 0.0
                try:
                    now = time.monotonic()
                    dt = now - last_t
                    last_t = now
                    inst_fps = 1.0 / max(dt, 1e-4)

                    with self._lock:
                        settings_copy = IspSettings(**self.settings.__dict__)
                        ae_on = self.ae_enabled
                        ae_target = self.ae_target
                        use_hw = self.hw_isp_enabled and (self._vpac is not None) and (dmabuf_fd >= 0)

                    t_proc0 = time.perf_counter()
                    if use_hw and self._vpac is not None:
                        # Lightweight 1/256th RAW10 subsample every 3rd frame for AE + AWB (<0.4 ms)
                        if (self.frame_count % 3 == 0) or (self.frame_count < 4):
                            raw_view = np.frombuffer(mm, dtype=np.uint16, count=self.width * self.height).reshape(
                                (self.height, self.width)
                            )
                            denom = 1023.0 - 64.0
                            rs = raw_view[0::16, 0::16]
                            gs = (raw_view[0::16, 1::16].astype(np.uint32) + raw_view[1::16, 0::16].astype(np.uint32)) >> 1
                            bs = raw_view[1::16, 1::16]
                            r_mean = max(float(rs.mean()) - 64.0, 0.5) / denom
                            g_mean = max(float(gs.mean()) - 64.0, 0.5) / denom
                            b_mean = max(float(bs.mean()) - 64.0, 0.5) / denom
                            p99 = max(float(np.percentile(gs, 99)) - 64.0, 0.0) / denom
                            clip_pct = float((gs >= 1019).mean() * 100.0)
                            del raw_view

                            r_gain, b_gain = self.isp._update_awb(r_mean, g_mean, b_mean, settings_copy)
                            cached_stats = FrameStats(
                                mean_luma=round(g_mean, 4),
                                p99_luma=round(p99, 4),
                                clip_pct=round(clip_pct, 2),
                                r_gain=round(r_gain, 3),
                                g_gain=1.0,
                                b_gain=round(b_gain, 3),
                            )
                        stats = cached_stats
                        cur_rg = self.isp.awb_r if settings_copy.awb else settings_copy.r_gain
                        cur_bg = self.isp.awb_b if settings_copy.awb else settings_copy.b_gain
                        self._vpac.set_isp_params(
                            r_gain=cur_rg,
                            b_gain=cur_bg,
                            black_level=settings_copy.black_level,
                            gamma=settings_copy.gamma,
                            contrast=settings_copy.contrast,
                            saturation=settings_copy.saturation,
                            sharpness=settings_copy.ee_strength,
                            nsf4_strength=settings_copy.nsf4_strength,
                            dpc_strength=settings_copy.dpc_strength,
                            lsc_strength=settings_copy.lsc_strength,
                            glbce_strength=settings_copy.glbce_strength,
                            ccm=settings_copy.ccm_enable,
                        )

                        t_hw0 = time.perf_counter()
                        cap_mm = self._vpac.process_dmabuf(dmabuf_fd, buf_index=buf_idx)
                        vpac_ms = (time.perf_counter() - t_hw0) * 1000.0

                        # Fast 2x preview from cacheable YUYV buffer (reads 1/4 pixels in cached L2!)
                        yuyv_u32 = np.frombuffer(
                            cap_mm, dtype=np.uint32, count=(self.width * self.height) // 2
                        ).reshape((self.height, self.width // 2))
                        sub_yuyv = np.ascontiguousarray(yuyv_u32[::2, ::2]).view(np.uint8).reshape(
                            (self.height // 2, self.width // 2, 2)
                        )
                        del yuyv_u32
                        bgr = cv2.cvtColor(sub_yuyv, cv2.COLOR_YUV2BGR_YUYV)
                        bgr = self.isp._apply_flips(bgr, settings_copy)

                        # Only copy full-res YUYV when a PNG snapshot is requested
                        if self._want_snapshot.is_set():
                            yuyv_full = np.frombuffer(
                                cap_mm, dtype=np.uint8, count=self.width * self.height * 2
                            ).reshape((self.height, self.width, 2))
                            hw_bgr_full = self.isp._apply_flips(
                                cv2.cvtColor(yuyv_full, cv2.COLOR_YUV2BGR_YUYV), settings_copy
                            )
                            del yuyv_full
                            self._want_snapshot.clear()
                    else:
                        raw = bytes(memoryview(mm)[:nbytes])
                        bgr, stats = self.isp.process_preview(raw, self.width, self.height, settings_copy)

                    ok, jpg_buf = cv2.imencode(
                        ".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), settings_copy.jpeg_quality]
                    )
                    proc_ms = (time.perf_counter() - t_proc0) * 1000.0
                finally:
                    self._cap.release_frame(buf_idx)

                if not ok:
                    continue
                jpg_bytes = jpg_buf.tobytes()

                # Run software AE for IMX219 or read back hardware AE telemetry for VD66GY
                if self.is_imx219 and ae_on and self.sw_ae is not None and self._subdev is not None:
                    self.sw_ae.target_luma = ae_target
                    changed, exp, vblank, again, dgain = self.sw_ae.step(stats.mean_luma, stats.p99_luma)
                    if changed:
                        # Update vblank before exposure when raising vblank
                        if vblank > self.vblank:
                            self._subdev.set_ctrl(V4L2_CID_VBLANK, vblank)
                            self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp)
                        else:
                            self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp)
                            self._subdev.set_ctrl(V4L2_CID_VBLANK, vblank)
                        self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, again)
                        self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, dgain)
                        with self._lock:
                            self.exposure = exp
                            self.vblank = vblank
                            self.analogue_gain = again
                elif (not self.is_imx219) and self._subdev is not None and (self.frame_count % 12 == 0):
                    hw_exp = self._subdev.get_ctrl(V4L2_CID_EXPOSURE)
                    hw_again = self._subdev.get_ctrl(V4L2_CID_ANALOGUE_GAIN)
                    with self._lock:
                        if hw_exp is not None:
                            self.exposure = hw_exp
                        if hw_again is not None:
                            self.analogue_gain = hw_again

                with self._cond:
                    self.latest_jpeg = jpg_bytes
                    self.latest_raw = raw
                    self.latest_hw_bgr = hw_bgr_full
                    self.latest_stats = stats
                    self.latest_seq += 1
                    self.frame_count += 1
                    self.preview_res = (int(bgr.shape[1]), int(bgr.shape[0]))
                    self.fps = inst_fps if self.fps == 0.0 else (0.85 * self.fps + 0.15 * inst_fps)
                    self.proc_ms = proc_ms if self.proc_ms == 0.0 else (0.85 * self.proc_ms + 0.15 * proc_ms)
                    if vpac_ms > 0.0:
                        self.hw_vpac_ms = vpac_ms if self.hw_vpac_ms == 0.0 else (0.85 * self.hw_vpac_ms + 0.15 * vpac_ms)
                    self._cond.notify_all()
        except Exception as exc:
            with self._cond:
                self.status = "error"
                self.error = str(exc)
                self._cond.notify_all()
        finally:
            if self._vpac is not None:
                self._vpac.close()
                self._vpac = None
            if self._cap is not None:
                self._cap.close()
                self._cap = None
            if self._subdev is not None:
                self._subdev.close()
                self._subdev = None

    def wait_for_frame(self, last_seq: int, timeout_s: float = 2.0) -> tuple[int, Optional[bytes]]:
        with self._cond:
            if self.latest_seq == last_seq and not self._stop_event.is_set():
                self._cond.wait(timeout=timeout_s)
            return self.latest_seq, self.latest_jpeg

    def render_snapshot_png(self) -> Optional[bytes]:
        with self._lock:
            use_hw = self.hw_isp_enabled and self.hw_isp_available
        if use_hw:
            self._want_snapshot.set()
            with self._cond:
                seq = self.latest_seq
                self._cond.wait_for(lambda: self.latest_seq > seq and not self._want_snapshot.is_set(), timeout=1.5)
        with self._lock:
            hw_bgr = self.latest_hw_bgr
            raw = self.latest_raw
            settings_copy = IspSettings(**self.settings.__dict__)
            w, h = self.width, self.height
        if use_hw and hw_bgr is not None:
            bgr_full = hw_bgr
        elif raw is not None:
            bgr_full = self.isp.process_full_snapshot(raw, w, h, settings_copy)
        else:
            return None
        ok, png_buf = cv2.imencode(".png", bgr_full, [int(cv2.IMWRITE_PNG_COMPRESSION), 3])
        return png_buf.tobytes() if ok else None

    def update_controls(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            if payload.get("reset"):
                self.settings = IspSettings()
                self.isp._awb_initialized = False
                self.ae_enabled = True
                self.ae_target = 0.24
                self.ev_bias = 8
                if self.is_imx219:
                    self.exposure = 1600
                    self.vblank = 475
                    self.analogue_gain = 160
                    if self.sw_ae:
                        self.sw_ae.target_luma = self.ae_target
                        self.sw_ae.sync_from_manual(self.exposure, self.vblank, self.analogue_gain)
                if self._subdev is not None:
                    self._init_sensor_controls()
                return self.get_status_unlocked()

            if "awb" in payload:
                self.settings.awb = bool(payload["awb"])
                if not self.settings.awb:
                    self.settings.r_gain = round(self.isp.awb_r, 3)
                    self.settings.b_gain = round(self.isp.awb_b, 3)
            if "r_gain" in payload:
                self.settings.r_gain = max(0.4, min(3.0, float(payload["r_gain"])))
            if "b_gain" in payload:
                self.settings.b_gain = max(0.4, min(3.0, float(payload["b_gain"])))
            if "gamma" in payload:
                self.settings.gamma = max(1.0, min(3.0, float(payload["gamma"])))
            if "flip_h" in payload:
                self.settings.flip_h = bool(payload["flip_h"])
            if "flip_v" in payload:
                self.settings.flip_v = bool(payload["flip_v"])
            if "jpeg_quality" in payload:
                self.settings.jpeg_quality = max(40, min(95, int(payload["jpeg_quality"])))

            if self.is_imx219:
                if "hw_isp" in payload and self.hw_isp_available:
                    self.hw_isp_enabled = bool(payload["hw_isp"])
                if "nsf4_strength" in payload:
                    self.settings.nsf4_strength = max(0, min(100, int(payload["nsf4_strength"])))
                if "ee_strength" in payload:
                    self.settings.ee_strength = max(0, min(100, int(payload["ee_strength"])))
                if "lsc_strength" in payload:
                    self.settings.lsc_strength = max(0, min(100, int(payload["lsc_strength"])))
                if "dpc_strength" in payload:
                    self.settings.dpc_strength = max(0, min(100, int(payload["dpc_strength"])))
                if "glbce_strength" in payload:
                    self.settings.glbce_strength = max(0, min(100, int(payload["glbce_strength"])))
                if "saturation" in payload:
                    self.settings.saturation = max(0, min(200, int(payload["saturation"])))
                if "contrast" in payload:
                    self.settings.contrast = max(50, min(150, int(payload["contrast"])))
                if "black_level" in payload:
                    self.settings.black_level = max(0, min(128, int(payload["black_level"])))
                if "ccm_enable" in payload:
                    self.settings.ccm_enable = bool(payload["ccm_enable"])
                if "ae" in payload:
                    self.ae_enabled = bool(payload["ae"])
                    if self.ae_enabled and self.sw_ae:
                        self.sw_ae.sync_from_manual(self.exposure, self.vblank, self.analogue_gain)
                if "ae_target" in payload:
                    self.ae_target = max(0.08, min(0.55, float(payload["ae_target"])))
                if not self.ae_enabled and self._subdev is not None:
                    if "vblank" in payload:
                        vb = max(32, min(5000, int(payload["vblank"])))
                        if self._subdev.set_ctrl(V4L2_CID_VBLANK, vb):
                            self.vblank = vb
                    if "exposure" in payload:
                        max_exp = self.height + self.vblank - 4
                        exp = max(4, min(max_exp, int(payload["exposure"])))
                        if exp > self.height + self.vblank - 4:
                            vb = max(32, exp - self.height + 8)
                            self._subdev.set_ctrl(V4L2_CID_VBLANK, vb)
                            self.vblank = vb
                        if self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp):
                            self.exposure = exp
                    if "analogue_gain" in payload:
                        ag = max(0, min(232, int(payload["analogue_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, ag):
                            self.analogue_gain = ag
            else:
                # VD66GY hardware AE / manual controls
                if "ae" in payload:
                    self.ae_enabled = bool(payload["ae"])
                    if self._subdev is not None:
                        self._subdev.set_ctrl(V4L2_CID_EXPOSURE_AUTO, 0 if self.ae_enabled else 1)
                if "ev_bias" in payload:
                    ev = max(0, min(16, int(payload["ev_bias"])))
                    self.ev_bias = ev
                    if self._subdev is not None:
                        self._subdev.set_ctrl(V4L2_CID_AUTO_EXPOSURE_BIAS, ev)
                if not self.ae_enabled and self._subdev is not None:
                    if "exposure" in payload:
                        exp = max(5, min(2093, int(payload["exposure"])))
                        if self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp):
                            self.exposure = exp
                    if "analogue_gain" in payload:
                        ag = max(0, min(28, int(payload["analogue_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, ag):
                            self.analogue_gain = ag

            return self.get_status_unlocked()

    def get_status_unlocked(self) -> dict[str, Any]:
        return {
            "id": self.info.cam_id,
            "port": self.port_label,
            "sensor": self.sensor_label,
            "display_name": self.info.display_name,
            "shutter": self.shutter_type,
            "driver": self.info.driver,
            "video_dev": self.info.video_dev,
            "media_dev": self.info.media_dev,
            "status": self.status,
            "error": self.error,
            "width": self.width,
            "height": self.height,
            "preview_width": self.preview_res[0],
            "preview_height": self.preview_res[1],
            "pixel_format": self.fourcc,
            "bit_depth": self.bit_depth,
            "fps": round(self.fps, 1),
            "proc_ms": round(self.proc_ms, 1),
            "hw_vpac_ms": round(self.hw_vpac_ms, 2) if (self.hw_isp_enabled and self.hw_isp_available) else None,
            "isp_mode": "VPAC0/VISS0" if (self.hw_isp_enabled and self.hw_isp_available) else "A72 SW",
            "hw_isp_available": self.hw_isp_available,
            "hw_isp_backend": self.hw_isp_backend,
            "frame_count": self.frame_count,
            "timeouts": self.timeout_count,
            "stats": {
                "mean_luma": self.latest_stats.mean_luma,
                "p99_luma": self.latest_stats.p99_luma,
                "clip_pct": self.latest_stats.clip_pct,
                "r_gain": self.latest_stats.r_gain,
                "g_gain": self.latest_stats.g_gain,
                "b_gain": self.latest_stats.b_gain,
            },
            "controls": {
                "ae": self.ae_enabled,
                "ae_mode": "Software AE" if self.is_imx219 else "Hardware AE",
                "ae_target": round(self.ae_target, 2),
                "ev_bias": self.ev_bias,
                "ev_bias_stops": round((self.ev_bias - 8) * 0.5, 1),
                "exposure": self.exposure,
                "exposure_min": 4 if self.is_imx219 else 5,
                "exposure_max": 5700 if self.is_imx219 else 2093,
                "analogue_gain": self.analogue_gain,
                "analogue_gain_max": 232 if self.is_imx219 else 28,
                "vblank": self.vblank,
                "awb": self.settings.awb,
                "hw_isp": self.hw_isp_enabled and self.hw_isp_available,
                "r_gain": round(self.isp.awb_r if self.settings.awb else self.settings.r_gain, 3),
                "b_gain": round(self.isp.awb_b if self.settings.awb else self.settings.b_gain, 3),
                "gamma": round(self.settings.gamma, 2),
                "flip_h": self.settings.flip_h,
                "flip_v": self.settings.flip_v,
                "nsf4_strength": self.settings.nsf4_strength,
                "ee_strength": self.settings.ee_strength,
                "lsc_strength": self.settings.lsc_strength,
                "dpc_strength": self.settings.dpc_strength,
                "glbce_strength": self.settings.glbce_strength,
                "saturation": self.settings.saturation,
                "contrast": self.settings.contrast,
                "black_level": self.settings.black_level,
                "ccm_enable": self.settings.ccm_enable,
            },
        }

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            return self.get_status_unlocked()


def get_primary_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.0.2.1", 80))
            return s.getsockname()[0]
    except OSError:
        return "127.0.0.1"


class DualCamHttpServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(self, server_address, handler_cls, workers: dict[str, CameraWorker]):
        super().__init__(server_address, handler_cls)
        self.workers = workers
        self.hostname = socket.gethostname()
        self.ip = get_primary_ip()
        self.started_at = time.time()


class DualCamHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args: Any) -> None:
        # Suppress noisy per-poll logs; log errors only
        if args and str(args[1]).startswith(("4", "5")):
            sys.stderr.write(f"[http] {self.address_string()} - {fmt % args}\n")

    def _send_json(self, data: Any, status: int = HTTPStatus.OK) -> None:
        body = json.dumps(data).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _serve_static(self, rel_path: str) -> None:
        if rel_path in ("", "/"):
            rel_path = "index.html"
        target = (STATIC_DIR / rel_path.lstrip("/")).resolve()
        if not str(target).startswith(str(STATIC_DIR.resolve())) or not target.is_file():
            self.send_error(HTTPStatus.NOT_FOUND, "File not found")
            return
        mime, _ = mimetypes.guess_type(str(target))
        body = target.read_bytes()
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", f"{mime or 'application/octet-stream'}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        self.wfile.write(body)

    def _serve_mjpeg(self, cam_id: str) -> None:
        server: DualCamHttpServer = self.server  # type: ignore[assignment]
        worker = server.workers.get(cam_id)
        if worker is None:
            self.send_error(HTTPStatus.NOT_FOUND, f"Camera {cam_id} not available")
            return

        boundary = b"frame"
        self.send_response(HTTPStatus.OK)
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
        self.send_header("Pragma", "no-cache")
        self.send_header("Connection", "close")
        self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={boundary.decode()}")
        self.end_headers()

        seq = 0
        try:
            while True:
                seq, jpg = worker.wait_for_frame(seq, timeout_s=2.0)
                if jpg is None:
                    continue
                header = (
                    b"--" + boundary + b"\r\n"
                    b"Content-Type: image/jpeg\r\n"
                    b"Content-Length: " + str(len(jpg)).encode() + b"\r\n\r\n"
                )
                self.wfile.write(header)
                self.wfile.write(jpg)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            return

    def _serve_snapshot(self, cam_id: str, query: dict[str, list[str]]) -> None:
        server: DualCamHttpServer = self.server  # type: ignore[assignment]
        worker = server.workers.get(cam_id)
        if worker is None:
            self.send_error(HTTPStatus.NOT_FOUND, f"Camera {cam_id} not available")
            return
        png = worker.render_snapshot_png()
        if png is None:
            self.send_error(HTTPStatus.SERVICE_UNAVAILABLE, f"Camera {cam_id} has no frame yet")
            return
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "image/png")
        self.send_header("Content-Length", str(len(png)))
        self.send_header("Cache-Control", "no-store")
        if query.get("download", ["0"])[0] == "1":
            ts = datetime.now().strftime("%Y%m%d-%H%M%S")
            fname = f"bbai64-{cam_id}-{worker.info.driver}-{ts}.png"
            self.send_header("Content-Disposition", f'attachment; filename="{fname}"')
        self.end_headers()
        self.wfile.write(png)

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        path = parsed.path
        query = parse_qs(parsed.query)
        server: DualCamHttpServer = self.server  # type: ignore[assignment]

        if path == "/api/status":
            self._send_json(
                {
                    "host": server.hostname,
                    "ip": server.ip,
                    "uptime_s": int(time.time() - server.started_at),
                    "cameras": {cid: w.get_status() for cid, w in server.workers.items()},
                }
            )
            return
        if path.startswith("/stream/"):
            cam_id = path.split("/", 2)[2]
            self._serve_mjpeg(cam_id)
            return
        if path.startswith("/snapshot/"):
            cam_id = path.split("/", 2)[2]
            self._serve_snapshot(cam_id, query)
            return
        self._serve_static(path)

    def do_POST(self) -> None:
        parsed = urlparse(self.path)
        path = parsed.path
        server: DualCamHttpServer = self.server  # type: ignore[assignment]

        if path.startswith("/api/control/"):
            cam_id = path.split("/", 3)[3]
            worker = server.workers.get(cam_id)
            if worker is None:
                self._send_json({"error": f"Unknown camera {cam_id}"}, HTTPStatus.NOT_FOUND)
                return
            length = int(self.headers.get("Content-Length", "0"))
            raw_body = self.rfile.read(length) if length > 0 else b"{}"
            try:
                payload = json.loads(raw_body.decode("utf-8"))
            except json.JSONDecodeError as exc:
                self._send_json({"error": f"Invalid JSON: {exc}"}, HTTPStatus.BAD_REQUEST)
                return
            updated = worker.update_controls(payload)
            self._send_json(updated)
            return

        self._send_json({"error": "Not found"}, HTTPStatus.NOT_FOUND)


def main() -> int:
    parser = argparse.ArgumentParser(description="BeagleBone AI-64 Dual CSI Camera Web Server")
    parser.add_argument("--host", default="0.0.0.0", help="Listen address (default 0.0.0.0)")
    parser.add_argument("--port", type=int, default=8080, help="HTTP port (default 8080)")
    args = parser.parse_args()

    cameras = discover_cameras()
    if not cameras:
        sys.stderr.write("ERROR: No TI CSI2RX cameras discovered on /dev/media*.\n")
        return 1

    workers: dict[str, CameraWorker] = {}
    for cid in ("csi0", "csi1"):
        if cid in cameras:
            info = cameras[cid]
            print(
                f"[{cid}] Discovered {info.display_name}: media={info.media_dev} "
                f"video={info.video_dev} subdev={info.sensor_subdev}",
                flush=True,
            )
            w = CameraWorker(info)
            w.start()
            workers[cid] = w

    httpd = DualCamHttpServer((args.host, args.port), DualCamHandler, workers)

    def _handle_sig(_signum, _frame):
        threading.Thread(target=httpd.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, _handle_sig)
    signal.signal(signal.SIGTERM, _handle_sig)

    print(
        f"Dual-camera server ready at http://{httpd.ip}:{args.port}/ "
        f"(or http://{httpd.hostname}.local:{args.port}/)",
        flush=True,
    )
    try:
        httpd.serve_forever()
    finally:
        for w in workers.values():
            w.stop()
        httpd.server_close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
