#!/usr/bin/env python3
"""Dual CSI Camera Live Streaming Server for BeagleBone AI-64 (IMX219 + IMX477 / VD66GY)."""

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

# Shared VPAC V4L2 M2M client lives in tools/vpac_isp/
_VPAC_ISP_DIR = Path(__file__).resolve().parent.parent / "vpac_isp"
if _VPAC_ISP_DIR.is_dir() and str(_VPAC_ISP_DIR) not in sys.path:
    sys.path.insert(0, str(_VPAC_ISP_DIR))

from isp import (
    BayerIsp,
    FrameStats,
    Imx219SoftwareAE,
    Imx477SoftwareAE,
    IspSettings,
    compute_h3a_stats,
    wb_highlight_global_gain,
)
from vpac_m2m import (
    VPAC_LSC_TABLE_BYTES,
    VpacMscM2M,
    VpacVissM2M,
    compute_flat_field_lsc,
    find_vpac_m2m_device,
    find_vpac_msc_device,
)
from v4l2_capture import (
    MediaCameraInfo,
    SubdevControls,
    V4L2MmapCapture,
    V4L2_CID_3A_LOCK,
    V4L2_CID_ANALOGUE_GAIN,
    V4L2_CID_AUTO_EXPOSURE_BIAS,
    V4L2_CID_DIGITAL_GAIN,
    V4L2_CID_EXPOSURE,
    V4L2_CID_EXPOSURE_AUTO,
    V4L2_CID_HBLANK,
    V4L2_CID_TEST_PATTERN,
    V4L2_CID_VBLANK,
    configure_media_pipeline,
    discover_cameras,
)

STATIC_DIR = Path(__file__).resolve().parent / "static"
STATE_DIR = Path(__file__).resolve().parent / "state"
SETTINGS_FILE = STATE_DIR / "settings.json"
_STATE_LOCK = threading.Lock()

IMX477_MODES: dict[str, dict[str, Any]] = {
    "4056x3040": {
        "width": 4056,
        "height": 3040,
        "bits": 10,
        "mbus_fmt": "SRGGB10_1X10",
        "fourcc": "RG10",
        "black_level": 64,
        "label": "12.3 MP Full 10-bit (4056×3040 · 60 fps)",
        "default_vblank": 64,
        "default_exposure": 2400,
        "exposure_max": 12000,
        "vblank_max": 12000,
        "min_fps": 24.0,
    },
    "4056x3040_12b": {
        "width": 4056,
        "height": 3040,
        "bits": 12,
        "mbus_fmt": "SRGGB12_1X12",
        "fourcc": "RG12",
        "black_level": 256,
        "label": "12.3 MP Full 12-bit (4056×3040 · 40 fps)",
        "default_vblank": 64,
        "default_exposure": 2400,
        "exposure_max": 12000,
        "vblank_max": 12000,
        "min_fps": 20.0,
    },
    "4056x2288": {
        "width": 4056,
        "height": 2288,
        "bits": 10,
        "mbus_fmt": "SRGGB10_1X10",
        "fourcc": "RG10",
        "black_level": 64,
        "label": "4K2K 16:9 10-bit (4056×2288 · 80 fps)",
        "default_vblank": 64,
        "default_exposure": 1800,
        "exposure_max": 12000,
        "vblank_max": 12000,
        "min_fps": 24.0,
    },
    "2028x1520": {
        "width": 2028,
        "height": 1520,
        "bits": 10,
        "mbus_fmt": "SRGGB10_1X10",
        "fourcc": "RG10",
        "black_level": 64,
        "label": "2×2 Binned 4:3 10-bit (2028×1520 · 180 fps)",
        "default_vblank": 64,
        "default_exposure": 1400,
        "exposure_max": 8000,
        "vblank_max": 12000,
        "min_fps": 30.0,
    },
    "2028x1128": {
        "width": 2028,
        "height": 1128,
        "bits": 10,
        "mbus_fmt": "SRGGB10_1X10",
        "fourcc": "RG10",
        "black_level": 64,
        "label": "1080p 16:9 Binning 10-bit (2028×1128 · 240 fps)",
        "default_vblank": 64,
        "default_exposure": 1000,
        "exposure_max": 8000,
        "vblank_max": 12000,
        "min_fps": 30.0,
    },
    "1348x750": {
        "width": 1348,
        "height": 750,
        "bits": 10,
        "mbus_fmt": "SRGGB10_1X10",
        "fourcc": "RG10",
        "black_level": 64,
        "label": "720p 16:9 Binning 10-bit (1348×750 · 240+ fps)",
        "default_vblank": 64,
        "default_exposure": 700,
        "exposure_max": 8000,
        "vblank_max": 12000,
        "min_fps": 30.0,
    },
}


def _nv16_to_bgr(nv16_mm, w: int, h: int) -> np.ndarray:
    buf = np.frombuffer(nv16_mm, dtype=np.uint8, count=w * h * 2)
    y = buf[: w * h].reshape((h, w))
    uv = buf[w * h : w * h * 2].reshape((h, w // 2, 2))
    yuyv = np.empty((h, w, 2), dtype=np.uint8)
    yuyv[:, :, 0] = y
    yuyv[:, 0::2, 1] = uv[:, :, 0]
    yuyv[:, 1::2, 1] = uv[:, :, 1]
    return cv2.cvtColor(yuyv, cv2.COLOR_YUV2BGR_YUYV)


def _atomic_write_bytes(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "wb") as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def load_persisted_settings() -> dict[str, Any]:
    try:
        if SETTINGS_FILE.is_file():
            return json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
    except Exception as exc:
        sys.stderr.write(f"[state] Failed to load {SETTINGS_FILE}: {exc}\n")
    return {}


def save_camera_state(cam_id: str, cam_state: dict[str, Any]) -> None:
    with _STATE_LOCK:
        all_state = load_persisted_settings()
        all_state[cam_id] = cam_state
        try:
            payload = json.dumps(all_state, indent=2, sort_keys=True).encode("utf-8")
            _atomic_write_bytes(SETTINGS_FILE, payload)
        except Exception as exc:
            sys.stderr.write(f"[state] Failed to save {SETTINGS_FILE}: {exc}\n")


class CameraWorker:
    """Dedicated capture + ISP + AE thread for one CSI camera."""

    def __init__(self, info: MediaCameraInfo):
        self.info = info
        self.is_imx219 = info.driver == "imx219"
        self.is_imx477 = info.driver == "imx477"
        self.is_sw_ae = self.is_imx219 or self.is_imx477

        if self.is_imx219:
            self.width = 1640
            self.height = 1232
            self.mbus_fmt = "SRGGB10_1X10"
            self.fourcc = "RG10"
            self.isp = BayerIsp(bayer="RGGB", bits=10, black_level=64)
            self.sw_ae: Optional[Any] = Imx219SoftwareAE(target_luma=0.24)
            self.sensor_label = "Sony IMX219"
            self.port_label = info.cam_id.upper()
            self.shutter_type = "Rolling shutter"
            self.bit_depth = 10
            self.pixel_rate = 364_800_000
            self.line_length = 3560
            self.sensor_mode = "1640x1232"
            self.available_modes: list[dict[str, str]] = []
            self.default_dpc_strength = 50
            self.default_exposure = 1600
            self.default_analogue_gain = 160
            self.default_vblank = 475
            self.exposure_min = 4
            self.exposure_max = 5700
            self.exposure_offset = 4
            self.analogue_gain_max = 232
            self.vblank_min = 32
            self.vblank_max = 5000
        elif self.is_imx477:
            self.sensor_mode = "4056x3040"
            mcfg = IMX477_MODES[self.sensor_mode]
            self.width = mcfg["width"]
            self.height = mcfg["height"]
            self.mbus_fmt = "SRGGB10_1X10"
            self.fourcc = "RG10"
            self.isp = BayerIsp(bayer="RGGB", bits=10, black_level=64)
            self.pixel_rate = 840_000_000
            self.line_length = 4460
            self.sw_ae = Imx477SoftwareAE(
                target_luma=0.24,
                height=self.height,
                line_length=self.line_length,
                min_fps=mcfg["min_fps"],
            )
            self.sensor_label = "Sony IMX477"
            self.port_label = info.cam_id.upper()
            self.shutter_type = "Rolling shutter (4-lane)"
            self.bit_depth = 10
            self.available_modes = [
                {"id": k, "label": v["label"]} for k, v in IMX477_MODES.items()
            ]
            self.default_dpc_strength = 30
            self.default_exposure = mcfg["default_exposure"]
            self.default_analogue_gain = 0
            self.default_vblank = mcfg["default_vblank"]
            self.exposure_min = 4
            self.exposure_max = mcfg["exposure_max"]
            self.exposure_offset = 22
            self.analogue_gain_max = 978
            self.vblank_min = 64
            self.vblank_max = mcfg["vblank_max"]
        else:
            self.width = 1120
            self.height = 1360
            self.mbus_fmt = "SGRBG10_1X10"
            self.fourcc = "BA10"
            self.isp = BayerIsp(bayer="GRBG", bits=10, black_level=64)
            self.sw_ae = None
            self.sensor_label = "ST VD66GY"
            self.port_label = info.cam_id.upper()
            self.shutter_type = "Global shutter"
            self.bit_depth = 10
            self.pixel_rate = 160_800_000
            self.line_length = 1236
            self.sensor_mode = "1120x1360"
            self.available_modes = []
            self.default_dpc_strength = 15
            self.default_exposure = 1420
            self.default_analogue_gain = 0
            self.default_vblank = 808
            self.exposure_min = 5
            self.exposure_max = 2093
            self.exposure_offset = 5
            self.analogue_gain_max = 28
            self.vblank_min = 110
            self.vblank_max = 12000

        self.default_black_level = 64
        self.settings = IspSettings(
            black_level=self.default_black_level,
            dpc_strength=self.default_dpc_strength,
        )
        self.ae_enabled: bool = True
        self.ae_lock: bool = False
        self.ae_target: float = 0.24
        self.ev_bias: int = 8  # VD66GY index 0..16 (8 = 0.0 EV)
        self.exposure: int = self.default_exposure
        self.analogue_gain: int = self.default_analogue_gain
        self.digital_gain: int = 256
        self.vblank: int = self.default_vblank
        self.test_pattern: int = 0
        self._pending_test_pattern: Optional[int] = None
        self._pending_mode: Optional[str] = None
        self._desired_hw_isp: bool = True

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._subdev: Optional[SubdevControls] = None
        self._cap: Optional[V4L2MmapCapture] = None
        self._vpac: Optional[VpacVissM2M] = None
        self._msc: Optional[VpacMscM2M] = None

        self.hw_isp_available: bool = False
        self.hw_isp_enabled: bool = False
        self.hw_isp_backend: str = ""
        self.hw_vpac_ms: float = 0.0
        self.hw_msc_ms: float = 0.0
        self.msc_active: bool = False
        self.h3a_active: bool = False
        self._viss_out_fourcc: str = "YUYV"

        self._lsc_path: Path = self._make_lsc_path()
        self._pending_lsc_bytes: Optional[bytes] = None
        self._pending_lsc_clear: bool = False
        self._want_lsc_cal = threading.Event()
        self._lsc_cal_done = threading.Event()
        self._lsc_cal_summary: Optional[dict[str, Any]] = None
        self._lsc_cal_error: Optional[str] = None
        self._lsc_gen: int = 1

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

        self._load_persisted()

    def _make_lsc_path(self) -> Path:
        return STATE_DIR / f"lsc_{self.info.cam_id}_{self.info.driver}_{self.width}x{self.height}.bin"

    def _apply_imx477_mode_params_unlocked(self, mode_id: str) -> None:
        mcfg = IMX477_MODES[mode_id]
        self.sensor_mode = mode_id
        self.width = mcfg["width"]
        self.height = mcfg["height"]
        self.bit_depth = int(mcfg.get("bits", 10))
        self.mbus_fmt = str(mcfg.get("mbus_fmt", "SRGGB10_1X10"))
        self.fourcc = str(mcfg.get("fourcc", "RG10"))
        self.default_black_level = int(mcfg.get("black_level", 64))
        self.settings.black_level = self.default_black_level
        self.isp = BayerIsp(bayer="RGGB", bits=self.bit_depth, black_level=self.default_black_level)
        self.default_exposure = mcfg["default_exposure"]
        self.default_vblank = mcfg["default_vblank"]
        self.exposure_max = mcfg["exposure_max"]
        self.vblank_max = mcfg["vblank_max"]
        self.exposure = max(self.exposure_min, min(self.exposure_max, self.default_exposure))
        self.vblank = max(self.vblank_min, min(self.vblank_max, self.default_vblank))
        self._lsc_path = self._make_lsc_path()
        self._pending_lsc_bytes = None
        self.settings.lsc_calibrated = False
        if self._lsc_path.is_file():
            try:
                blob = self._lsc_path.read_bytes()
                if len(blob) == VPAC_LSC_TABLE_BYTES:
                    self._pending_lsc_bytes = blob
                    self.settings.lsc_calibrated = True
            except Exception:
                pass

    def _export_state_unlocked(self) -> dict[str, Any]:
        return {
            "driver": self.info.driver,
            "sensor_mode": self.sensor_mode,
            "bit_depth": self.bit_depth,
            "settings": dict(self.settings.__dict__),
            "ae": self.ae_enabled,
            "ae_lock": self.ae_lock,
            "ae_target": self.ae_target,
            "ev_bias": self.ev_bias,
            "exposure": self.exposure,
            "analogue_gain": self.analogue_gain,
            "digital_gain": self.digital_gain,
            "vblank": self.vblank,
            "hw_isp": self._desired_hw_isp,
        }

    def _persist_unlocked(self) -> None:
        save_camera_state(self.info.cam_id, self._export_state_unlocked())

    def _load_persisted(self) -> None:
        all_state = load_persisted_settings()
        st = all_state.get(self.info.cam_id)
        legacy_driver = "imx219" if self.info.cam_id == "csi0" else "vd56g3"
        if isinstance(st, dict) and st.get("driver", legacy_driver) == self.info.driver:
            if self.is_imx477 and st.get("sensor_mode") in IMX477_MODES:
                self._apply_imx477_mode_params_unlocked(str(st["sensor_mode"]))
            prev_bits = int(st.get("bit_depth", 10 if self.is_sw_ae else 8))
            s = st.get("settings")
            if isinstance(s, dict):
                for k, v in s.items():
                    if hasattr(self.settings, k) and k != "lsc_calibrated":
                        setattr(self.settings, k, v)
            if "ae" in st:
                self.ae_enabled = bool(st["ae"])
            if "ae_lock" in st:
                self.ae_lock = bool(st["ae_lock"]) and self.ae_enabled
            if "ae_target" in st:
                self.ae_target = max(0.08, min(0.55, float(st["ae_target"])))
            if "ev_bias" in st:
                self.ev_bias = max(0, min(16, int(st["ev_bias"])))
            if "exposure" in st:
                self.exposure = max(self.exposure_min, min(self.exposure_max, int(st["exposure"])))
            if "analogue_gain" in st:
                self.analogue_gain = max(0, min(self.analogue_gain_max, int(st["analogue_gain"])))
            if "digital_gain" in st:
                self.digital_gain = max(256, min(2048, int(st["digital_gain"])))
            if "vblank" in st:
                vb = int(st["vblank"])
                self.vblank = max(self.vblank_min, min(self.vblank_max, vb))
            if "hw_isp" in st:
                self._desired_hw_isp = bool(st["hw_isp"])
            if self.settings.ae_metering not in ("average", "center"):
                self.settings.ae_metering = "average"
            # Migrate legacy 8-bit CSI1 state to 10-bit dark-cal pedestal (64) & lighter VPAC DPC (15)
            if (not self.is_sw_ae) and prev_bits < 10:
                self.settings.black_level = self.default_black_level
                self.settings.dpc_strength = self.default_dpc_strength
                self.vblank = self.default_vblank

        if self._lsc_path.is_file():
            try:
                blob = self._lsc_path.read_bytes()
                if len(blob) == VPAC_LSC_TABLE_BYTES:
                    self._pending_lsc_bytes = blob
                    self.settings.lsc_calibrated = True
            except Exception as exc:
                sys.stderr.write(f"[{self.info.cam_id}] Failed to load {self._lsc_path}: {exc}\n")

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
        if self.is_sw_ae:
            if self.is_imx477:
                hb = self._subdev.get_ctrl(V4L2_CID_HBLANK)
                if hb is not None and hb > 0:
                    self.line_length = self.width + hb
                if isinstance(self.sw_ae, Imx477SoftwareAE):
                    min_fps = IMX477_MODES.get(self.sensor_mode, {}).get("min_fps", 24.0)
                    self.sw_ae.configure_mode(self.height, self.line_length, min_fps=min_fps)
                self._subdev.set_ctrl(V4L2_CID_TEST_PATTERN, self.test_pattern)
            self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, self.digital_gain)
            self._subdev.set_ctrl(V4L2_CID_VBLANK, self.vblank)
            self._subdev.set_ctrl(V4L2_CID_EXPOSURE, self.exposure)
            self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, self.analogue_gain)
            if self.sw_ae:
                self.sw_ae.sync_from_manual(
                    self.exposure, self.vblank, self.analogue_gain, self.digital_gain
                )
        else:
            # VD66GY hardware AE, blanking, test pattern, and manual gain controls
            self._subdev.set_ctrl(V4L2_CID_TEST_PATTERN, self.test_pattern)
            self._subdev.set_ctrl(V4L2_CID_VBLANK, self.vblank)
            self._subdev.set_ctrl(V4L2_CID_EXPOSURE_AUTO, 0 if self.ae_enabled else 1)
            self._subdev.set_ctrl(V4L2_CID_AUTO_EXPOSURE_BIAS, self.ev_bias)
            self._subdev.set_ctrl(V4L2_CID_3A_LOCK, 1 if (self.ae_enabled and self.ae_lock) else 0)
            if not self.ae_enabled:
                self._subdev.set_ctrl(V4L2_CID_EXPOSURE, self.exposure)
                self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, self.analogue_gain)
                self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, self.digital_gain)

    def _open_pipeline(self) -> None:
        configure_media_pipeline(self.info, self.mbus_fmt, self.width, self.height)
        if self._subdev is None:
            self._subdev = SubdevControls(self.info.sensor_subdev)
        self._init_sensor_controls()

        self._cap = V4L2MmapCapture(
            self.info.video_dev,
            self.width,
            self.height,
            self.fourcc,
            num_buffers=4,
            export_dmabuf=True,
        )
        self._cap.open_and_start()
        self.width = self._cap.width
        self.height = self._cap.height

        found_vpac = find_vpac_m2m_device()
        found_msc = find_vpac_msc_device()
        if found_vpac is not None:
            use_nv16_msc = found_msc is not None
            out_fcc = "NV16" if use_nv16_msc else "YUYV"
            try:
                self._vpac = VpacVissM2M(
                    dev_path=found_vpac[0],
                    width=self.width,
                    height=self.height,
                    in_fourcc=self.fourcc,
                    out_fourcc=out_fcc,
                    dmabuf_in=True,
                    dmabuf_count=4,
                    export_cap_dmabuf=use_nv16_msc,
                )
                self._viss_out_fourcc = out_fcc
                if use_nv16_msc and self._vpac.cap_dmabuf_fd >= 0:
                    # Keep live browser preview <= ~1024px wide (4x for 12.3 MP, 2x for <=2028px)
                    scale = 4 if self.width > 2400 else 2
                    msc_out_w = ((self.width // scale) + 3) & ~3
                    msc_out_h = ((self.height // scale) + 1) & ~1
                    try:
                        self._msc = VpacMscM2M(
                            dev_path=found_msc[0],
                            in_width=self.width,
                            in_height=self.height,
                            out_width=msc_out_w,
                            out_height=msc_out_h,
                            in_fourcc="NV16",
                            out_fourcc="NV12",
                            dmabuf_in=True,
                        )
                    except Exception as msc_exc:
                        sys.stderr.write(f"[{self.info.cam_id}] VPAC MSC0 init skipped: {msc_exc}\n")
                        self._msc = None
                        self._vpac.close()
                        self._vpac = VpacVissM2M(
                            dev_path=found_vpac[0],
                            width=self.width,
                            height=self.height,
                            in_fourcc=self.fourcc,
                            out_fourcc="YUYV",
                            dmabuf_in=True,
                            dmabuf_count=4,
                        )
                        self._viss_out_fourcc = "YUYV"
                if self._pending_lsc_bytes is not None:
                    try:
                        self._vpac.set_lsc_table(self._pending_lsc_bytes)
                        self._pending_lsc_bytes = None
                    except Exception as lsc_exc:
                        sys.stderr.write(f"[{self.info.cam_id}] Saved LSC upload failed: {lsc_exc}\n")
                with self._lock:
                    self.hw_isp_available = True
                    self.hw_isp_enabled = self._desired_hw_isp
                    self.msc_active = self._msc is not None
                    self.hw_isp_backend = self._vpac.card
            except Exception as exc:
                sys.stderr.write(f"[{self.info.cam_id}] VPAC M2M init skipped: {exc}\n")
                self._vpac = None
                self._msc = None
                with self._lock:
                    self.hw_isp_available = False
                    self.hw_isp_enabled = False
                    self.msc_active = False

    def _close_stream_pipeline(self) -> None:
        if self._msc is not None:
            self._msc.close()
            self._msc = None
        if self._vpac is not None:
            self._vpac.close()
            self._vpac = None
        if self._cap is not None:
            self._cap.close()
            self._cap = None

    def _run(self) -> None:
        try:
            self._open_pipeline()

            with self._lock:
                self.status = "streaming"
                self.error = None

            last_t = time.monotonic()
            cached_stats = FrameStats()
            while not self._stop_event.is_set():
                # Handle live sensor resolution mode switching (IMX477 12.3 MP <-> 2x2 Binned)
                with self._lock:
                    pending_mode = self._pending_mode
                    self._pending_mode = None
                if pending_mode is not None and self.is_imx477 and pending_mode in IMX477_MODES:
                    try:
                        self._close_stream_pipeline()
                        with self._lock:
                            self._apply_imx477_mode_params_unlocked(pending_mode)
                            self.fps = 0.0
                            self.hw_vpac_ms = 0.0
                            self.hw_msc_ms = 0.0
                            self.latest_hw_bgr = None
                            self.latest_raw = None
                            self._persist_unlocked()
                        self._open_pipeline()
                        last_t = time.monotonic()
                    except Exception as mode_exc:
                        sys.stderr.write(f"[{self.info.cam_id}] mode switch to {pending_mode} failed: {mode_exc}\n")
                        with self._lock:
                            self.status = "error"
                            self.error = str(mode_exc)
                        break

                # Handle grabbed sensor controls (VD66GY test_pattern requires stream stop/start)
                with self._lock:
                    pending_tp = self._pending_test_pattern
                    self._pending_test_pattern = None
                if pending_tp is not None and (not self.is_sw_ae) and self._subdev is not None:
                    try:
                        self._cap.close()
                        ok_tp = self._subdev.set_ctrl(V4L2_CID_TEST_PATTERN, pending_tp)
                        self._cap.open_and_start()
                        with self._lock:
                            if ok_tp:
                                self.test_pattern = pending_tp
                            else:
                                cur_tp = self._subdev.get_ctrl(V4L2_CID_TEST_PATTERN)
                                if cur_tp is not None:
                                    self.test_pattern = cur_tp
                        last_t = time.monotonic()
                    except Exception as tp_exc:
                        sys.stderr.write(f"[{self.info.cam_id}] test_pattern switch failed: {tp_exc}\n")

                grabbed = self._cap.grab_frame(timeout_s=1.5)
                if grabbed is None:
                    with self._lock:
                        self.timeout_count += 1
                    continue

                buf_idx, mm, nbytes, dmabuf_fd = grabbed
                raw: Optional[bytes] = None
                hw_bgr_full: Optional[np.ndarray] = None
                vpac_ms = 0.0
                msc_ms = 0.0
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
                        lsc_clear_req = self._pending_lsc_clear
                        self._pending_lsc_clear = False

                    # Handle one-click Flat-Field 2D LSC calibration directly on the live Bayer frame
                    if self._want_lsc_cal.is_set() and self._vpac is not None:
                        try:
                            cal_raw = bytes(memoryview(mm)[:nbytes])
                            self._lsc_gen += 1
                            tbl, summary = compute_flat_field_lsc(
                                cal_raw,
                                self.width,
                                self.height,
                                bits=self.bit_depth,
                                black_level=settings_copy.black_level,
                                gen=self._lsc_gen,
                            )
                            self._vpac.set_lsc_table(tbl)
                            _atomic_write_bytes(self._lsc_path, tbl)
                            with self._lock:
                                self.settings.lsc_calibrated = True
                                self.settings.lsc_strength = 100
                                settings_copy.lsc_calibrated = True
                                settings_copy.lsc_strength = 100
                                self._lsc_cal_summary = summary
                                self._lsc_cal_error = None
                                self._persist_unlocked()
                        except Exception as cal_exc:
                            with self._lock:
                                self._lsc_cal_summary = None
                                self._lsc_cal_error = str(cal_exc)
                        finally:
                            self._want_lsc_cal.clear()
                            self._lsc_cal_done.set()

                    if lsc_clear_req and self._vpac is not None:
                        try:
                            self._vpac.set_lsc_table(None)
                        except Exception:
                            pass

                    t_proc0 = time.perf_counter()
                    if use_hw and self._vpac is not None:
                        cur_rg = self.isp.awb_r if settings_copy.awb else settings_copy.r_gain
                        cur_bg = self.isp.awb_b if settings_copy.awb else settings_copy.b_gain
                        cur_gg = wb_highlight_global_gain(cur_rg, cur_bg)
                        self._vpac.set_isp_params(
                            r_gain=cur_rg,
                            b_gain=cur_bg,
                            global_gain=cur_gg,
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

                        # Read Hardware VISS0 H3A 8x6 AE/AWB stats (0% A72 pixel touch!)
                        if (self.frame_count % 2 == 0) or (self.frame_count < 4):
                            h3a = self._vpac.get_h3a_stats()
                            if h3a is not None:
                                ae_luma, awb_r, awb_g, awb_b, p99, clip_pct = compute_h3a_stats(
                                    h3a,
                                    settings_copy.black_level,
                                    self.bit_depth,
                                    settings_copy.ae_metering,
                                )
                                r_gain, b_gain = self.isp._update_awb(awb_r, awb_g, awb_b, settings_copy)
                                cached_stats = FrameStats(
                                    mean_luma=round(ae_luma, 4),
                                    p99_luma=round(p99, 4),
                                    clip_pct=round(clip_pct, 2),
                                    r_gain=round(r_gain, 3),
                                    g_gain=1.0,
                                    b_gain=round(b_gain, 3),
                                )
                                self.h3a_active = True
                        stats = cached_stats

                        if self._msc is not None and self._viss_out_fourcc == "NV16":
                            t_m0 = time.perf_counter()
                            sc_mm = self._msc.scale_dmabuf(self._vpac.cap_dmabuf_fd)
                            msc_ms = (time.perf_counter() - t_m0) * 1000.0
                            ow, oh = self._msc.out_width, self._msc.out_height
                            nv12_view = np.frombuffer(sc_mm, dtype=np.uint8, count=(ow * oh * 3) // 2).reshape(
                                ((oh * 3) // 2, ow)
                            )
                            bgr = cv2.cvtColor(nv12_view, cv2.COLOR_YUV2BGR_NV12)
                            del nv12_view
                            bgr = self.isp._apply_flips(bgr, settings_copy)

                            if self._want_snapshot.is_set():
                                hw_bgr_full = self.isp._apply_flips(
                                    _nv16_to_bgr(cap_mm, self.width, self.height), settings_copy
                                )
                                self._want_snapshot.clear()
                        else:
                            # Fallback YUYV preview path if MSC0 is unavailable
                            yuyv_u32 = np.frombuffer(
                                cap_mm, dtype=np.uint32, count=(self.width * self.height) // 2
                            ).reshape((self.height, self.width // 2))
                            sub_yuyv = np.ascontiguousarray(yuyv_u32[::2, ::2]).view(np.uint8).reshape(
                                (self.height // 2, self.width // 2, 2)
                            )
                            del yuyv_u32
                            bgr = cv2.cvtColor(sub_yuyv, cv2.COLOR_YUV2BGR_YUYV)
                            bgr = self.isp._apply_flips(bgr, settings_copy)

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
                        self.h3a_active = False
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

                # Run software AE for Sony IMX219/IMX477 or read back hardware AE telemetry for VD66GY
                if self.is_sw_ae and ae_on and self.sw_ae is not None and self._subdev is not None:
                    self.sw_ae.target_luma = ae_target
                    changed, exp, vblank, again, dgain = self.sw_ae.step(stats.mean_luma, stats.p99_luma)
                    if changed:
                        # Update vblank before exposure when raising vblank
                        if vblank > self.vblank:
                            ok_vb = self._subdev.set_ctrl(V4L2_CID_VBLANK, vblank)
                            ok_ex = self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp)
                        else:
                            ok_ex = self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp)
                            ok_vb = self._subdev.set_ctrl(V4L2_CID_VBLANK, vblank)
                        ok_ag = self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, again)
                        ok_dg = self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, dgain)
                        with self._lock:
                            if ok_ex:
                                self.exposure = exp
                            if ok_vb:
                                self.vblank = vblank
                            if ok_ag:
                                self.analogue_gain = again
                            if ok_dg:
                                self.digital_gain = dgain
                elif (not self.is_sw_ae) and self._subdev is not None and (self.frame_count % 12 == 0):
                    hw_exp = self._subdev.get_ctrl(V4L2_CID_EXPOSURE)
                    hw_again = self._subdev.get_ctrl(V4L2_CID_ANALOGUE_GAIN)
                    hw_dgain = self._subdev.get_ctrl(V4L2_CID_DIGITAL_GAIN)
                    with self._lock:
                        if hw_exp is not None:
                            self.exposure = hw_exp
                        if hw_again is not None:
                            self.analogue_gain = hw_again
                        if hw_dgain is not None:
                            self.digital_gain = hw_dgain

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
                    if msc_ms > 0.0:
                        self.hw_msc_ms = msc_ms if self.hw_msc_ms == 0.0 else (0.85 * self.hw_msc_ms + 0.15 * msc_ms)
                    self._cond.notify_all()
        except Exception as exc:
            with self._cond:
                self.status = "error"
                self.error = str(exc)
                self._cond.notify_all()
        finally:
            if self._msc is not None:
                self._msc.close()
                self._msc = None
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

    def calibrate_lsc(self, timeout_s: float = 2.5) -> dict[str, Any]:
        with self._lock:
            if not self.hw_isp_available:
                return {"ok": False, "error": "VPAC hardware ISP not available"}
        self._lsc_cal_done.clear()
        self._want_lsc_cal.set()
        if not self._lsc_cal_done.wait(timeout=timeout_s):
            self._want_lsc_cal.clear()
            return {"ok": False, "error": "Timed out waiting for live frame"}
        with self._lock:
            if self._lsc_cal_error:
                return {"ok": False, "error": self._lsc_cal_error}
            return {
                "ok": True,
                "calibration": self._lsc_cal_summary,
                "camera": self.get_status_unlocked(),
            }

    def clear_lsc(self) -> dict[str, Any]:
        with self._lock:
            self.settings.lsc_calibrated = False
            self._pending_lsc_clear = True
            try:
                if self._lsc_path.exists():
                    self._lsc_path.unlink()
            except OSError:
                pass
            self._persist_unlocked()
            return {"ok": True, "camera": self.get_status_unlocked()}

    def update_controls(self, payload: dict[str, Any]) -> dict[str, Any]:
        with self._lock:
            if payload.get("reset"):
                keep_cal = self.settings.lsc_calibrated
                self.settings = IspSettings(
                    black_level=self.default_black_level,
                    dpc_strength=self.default_dpc_strength,
                    lsc_calibrated=keep_cal,
                )
                self.isp._awb_initialized = False
                self.ae_enabled = True
                self.ae_lock = False
                self.ae_target = 0.24
                self.ev_bias = 8
                self.digital_gain = 256
                self.exposure = self.default_exposure
                self.vblank = self.default_vblank
                self.analogue_gain = self.default_analogue_gain
                if self.is_sw_ae:
                    if self.is_imx477:
                        self.test_pattern = 0
                    if self.sw_ae:
                        self.sw_ae.target_luma = self.ae_target
                        self.sw_ae.sync_from_manual(
                            self.exposure, self.vblank, self.analogue_gain, self.digital_gain
                        )
                else:
                    if self.test_pattern != 0:
                        self.test_pattern = 0
                        self._pending_test_pattern = 0
                if self._subdev is not None:
                    self._init_sensor_controls()
                self._persist_unlocked()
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

            # VPAC0/VISS0 Hardware ISP controls (shared by both CSI0 and CSI1)
            if "hw_isp" in payload and self.hw_isp_available:
                self.hw_isp_enabled = bool(payload["hw_isp"])
                self._desired_hw_isp = self.hw_isp_enabled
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
                self.settings.black_level = max(0, min(1023, int(payload["black_level"])))
            if "ccm_enable" in payload:
                self.settings.ccm_enable = bool(payload["ccm_enable"])
            if "ae_metering" in payload:
                m = str(payload["ae_metering"]).lower()
                if m in ("average", "center"):
                    self.settings.ae_metering = m

            if self.is_sw_ae:
                if "ae" in payload:
                    self.ae_enabled = bool(payload["ae"])
                    if self.ae_enabled and self.sw_ae:
                        self.sw_ae.sync_from_manual(
                            self.exposure, self.vblank, self.analogue_gain, self.digital_gain
                        )
                if "ae_target" in payload:
                    self.ae_target = max(0.08, min(0.55, float(payload["ae_target"])))
                if self.is_imx477 and "sensor_mode" in payload:
                    want_mode = str(payload["sensor_mode"])
                    if want_mode in IMX477_MODES and want_mode != self.sensor_mode:
                        self._pending_mode = want_mode
                if self.is_imx477 and "test_pattern" in payload:
                    tp = max(0, min(4, int(payload["test_pattern"])))
                    if self._subdev is None or self._subdev.set_ctrl(V4L2_CID_TEST_PATTERN, tp):
                        self.test_pattern = tp
                if not self.ae_enabled and self._subdev is not None:
                    if "vblank" in payload:
                        vb = max(self.vblank_min, min(self.vblank_max, int(payload["vblank"])))
                        if self._subdev.set_ctrl(V4L2_CID_VBLANK, vb):
                            self.vblank = vb
                            max_exp = self.height + self.vblank - self.exposure_offset
                            if self.exposure > max_exp:
                                cur_exp = self._subdev.get_ctrl(V4L2_CID_EXPOSURE)
                                self.exposure = cur_exp if cur_exp is not None else max(self.exposure_min, max_exp)
                    if "exposure" in payload:
                        max_exp = self.height + self.vblank - self.exposure_offset
                        exp = max(self.exposure_min, min(self.exposure_max, int(payload["exposure"])))
                        if exp > max_exp:
                            vb = max(self.vblank_min, exp - self.height + self.exposure_offset + 4)
                            if self._subdev.set_ctrl(V4L2_CID_VBLANK, vb):
                                self.vblank = vb
                        if self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp):
                            self.exposure = exp
                    if "analogue_gain" in payload:
                        ag = max(0, min(self.analogue_gain_max, int(payload["analogue_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, ag):
                            self.analogue_gain = ag
                    if "digital_gain" in payload:
                        dg = max(256, min(2048, int(payload["digital_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, dg):
                            self.digital_gain = dg
            else:
                # VD66GY hardware AE, AE lock, vblank, manual exposure/gains, and test pattern
                if "ae" in payload:
                    self.ae_enabled = bool(payload["ae"])
                    if not self.ae_enabled:
                        self.ae_lock = False
                    if self._subdev is not None:
                        if not self.ae_enabled:
                            self._subdev.set_ctrl(V4L2_CID_3A_LOCK, 0)
                        self._subdev.set_ctrl(V4L2_CID_EXPOSURE_AUTO, 0 if self.ae_enabled else 1)
                        if self.ae_enabled:
                            self._subdev.set_ctrl(V4L2_CID_3A_LOCK, 1 if self.ae_lock else 0)
                if "ae_lock" in payload:
                    want_lock = bool(payload["ae_lock"]) and self.ae_enabled
                    if self._subdev is None or self._subdev.set_ctrl(V4L2_CID_3A_LOCK, 1 if want_lock else 0):
                        self.ae_lock = want_lock
                if "ev_bias" in payload:
                    ev = max(0, min(16, int(payload["ev_bias"])))
                    self.ev_bias = ev
                    if self._subdev is not None:
                        self._subdev.set_ctrl(V4L2_CID_AUTO_EXPOSURE_BIAS, ev)
                if "vblank" in payload:
                    vb = max(110, min(64175, int(payload["vblank"])))
                    if self._subdev is None or self._subdev.set_ctrl(V4L2_CID_VBLANK, vb):
                        self.vblank = vb
                if "test_pattern" in payload:
                    tp = max(0, min(6, int(payload["test_pattern"])))
                    if tp != self.test_pattern or self._pending_test_pattern is not None:
                        self.test_pattern = tp
                        self._pending_test_pattern = tp
                if not self.ae_enabled and self._subdev is not None:
                    if "exposure" in payload:
                        exp = max(5, min(2093, int(payload["exposure"])))
                        if self._subdev.set_ctrl(V4L2_CID_EXPOSURE, exp):
                            self.exposure = exp
                    if "analogue_gain" in payload:
                        ag = max(0, min(28, int(payload["analogue_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_ANALOGUE_GAIN, ag):
                            self.analogue_gain = ag
                    if "digital_gain" in payload:
                        dg = max(256, min(2048, int(payload["digital_gain"])))
                        if self._subdev.set_ctrl(V4L2_CID_DIGITAL_GAIN, dg):
                            self.digital_gain = dg

            self._persist_unlocked()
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
            "sensor_mode": self.sensor_mode,
            "available_modes": self.available_modes,
            "pixel_rate": self.pixel_rate,
            "line_length": self.line_length,
            "preview_width": self.preview_res[0],
            "preview_height": self.preview_res[1],
            "pixel_format": self.fourcc,
            "bit_depth": self.bit_depth,
            "fps": round(self.fps, 1),
            "proc_ms": round(self.proc_ms, 1),
            "hw_vpac_ms": round(self.hw_vpac_ms, 2) if (self.hw_isp_enabled and self.hw_isp_available) else None,
            "hw_msc_ms": round(self.hw_msc_ms, 2) if (self.hw_isp_enabled and self.hw_isp_available and self.msc_active) else None,
            "msc_active": self.hw_isp_enabled and self.hw_isp_available and self.msc_active,
            "h3a_active": self.hw_isp_enabled and self.hw_isp_available and self.h3a_active,
            "isp_mode": (
                "VPAC0 VISS+MSC"
                if (self.hw_isp_enabled and self.hw_isp_available and self.msc_active)
                else ("VPAC0/VISS0" if (self.hw_isp_enabled and self.hw_isp_available) else "A72 SW")
            ),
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
                "ae_lock": self.ae_lock,
                "ae_mode": "Software AE" if self.is_sw_ae else "Hardware AE",
                "ae_target": round(self.ae_target, 2),
                "ev_bias": self.ev_bias,
                "ev_bias_stops": round((self.ev_bias - 8) * 0.5, 1),
                "exposure": self.exposure,
                "exposure_min": self.exposure_min,
                "exposure_max": self.exposure_max,
                "analogue_gain": self.analogue_gain,
                "analogue_gain_max": self.analogue_gain_max,
                "digital_gain": self.digital_gain,
                "digital_gain_min": 256,
                "digital_gain_max": 2048,
                "vblank": self.vblank,
                "vblank_min": self.vblank_min,
                "vblank_max": self.vblank_max,
                "test_pattern": self.test_pattern,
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
                "ae_metering": self.settings.ae_metering,
                "lsc_calibrated": self.settings.lsc_calibrated,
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

        if path.startswith("/api/calibrate_lsc/"):
            cam_id = path.split("/", 3)[3]
            worker = server.workers.get(cam_id)
            if worker is None:
                self._send_json({"error": f"Unknown camera {cam_id}"}, HTTPStatus.NOT_FOUND)
                return
            res = worker.calibrate_lsc()
            self._send_json(res, HTTPStatus.OK if res.get("ok") else HTTPStatus.BAD_REQUEST)
            return

        if path.startswith("/api/clear_lsc/"):
            cam_id = path.split("/", 3)[3]
            worker = server.workers.get(cam_id)
            if worker is None:
                self._send_json({"error": f"Unknown camera {cam_id}"}, HTTPStatus.NOT_FOUND)
                return
            res = worker.clear_lsc()
            self._send_json(res)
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
