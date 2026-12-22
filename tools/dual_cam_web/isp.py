#!/usr/bin/env python3
"""Fast NEON/OpenCV Bayer ISP, smoothed AWB, and IMX219 software AE."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Tuple

import cv2
import numpy as np


@dataclass
class IspSettings:
    awb: bool = True
    r_gain: float = 1.0
    b_gain: float = 1.0
    gamma: float = 2.2
    flip_h: bool = False
    flip_v: bool = False
    jpeg_quality: int = 82
    # TI J721E VPAC0/VISS0 hardware ISP pipeline tuning controls (CSI0 & CSI1)
    nsf4_strength: int = 30
    ee_strength: int = 25
    lsc_strength: int = 45
    dpc_strength: int = 50
    glbce_strength: int = 0
    saturation: int = 100
    contrast: int = 100
    black_level: int = 64
    ccm_enable: bool = True
    ae_metering: str = "average"  # "average" or "center" (hardware H3A 8x6 grid)
    lsc_calibrated: bool = False


def wb_highlight_global_gain(r_gain: float, b_gain: float) -> float:
    """Normalize WB gains so min(R, G, B) >= 1.0, preventing colored highlight clipping.

    When a channel gain is < 1.0 (e.g. VD66GY red gain ~0.79 under indoor light),
    sensor-clipped white pixels cap that channel below 1.0 while green reaches 1.0,
    producing a green/cyan cast in bright whites. Scaling all three channels by
    1 / min(r, 1, b) ensures clipped whites reach neutral (255, 255, 255).
    """
    min_g = min(float(r_gain), 1.0, float(b_gain))
    return min(1.8, 1.0 / max(min_g, 0.5))


def compute_h3a_stats(
    h3a: dict,
    black_level: int,
    in_bits: int,
    metering: str = "average",
) -> Tuple[float, float, float, float, float, float]:
    """Compute (ae_luma, awb_r, awb_g, awb_b, p99_luma, clip_pct) from VISS0 H3A 8x6 paxels.

    Runs in <0.05 ms (0% A72 pixel touch!) using the 48 hardware-accumulated paxels.
    AE luma averages all paxels (optionally center-weighted), while AWB averages only
    unsaturated, non-dark, non-emitter paxels so clipped highlights or bright colored
    LEDs do not pull white balance off neutral.
    Note: RAWFE H3A always operates on 10-bit [0..1023] samples.
    """
    paxels = h3a.get("paxels") or []
    cols = int(h3a.get("cols", 8))
    rows = int(h3a.get("rows", 6))
    blk_per_win = max(1, int(h3a.get("blk_per_win", 1)))
    eff_bl = float(black_level * 4 if in_bits <= 8 else (black_level / 4.0 if in_bits >= 12 else black_level))
    denom = max(1023.0 - eff_bl, 1.0)
    center_mode = (metering == "center")

    w_sum = 0.0
    r_acc = 0.0
    g_acc = 0.0
    b_acc = 0.0
    awb_w = 0.0
    awb_r_acc = 0.0
    awb_g_acc = 0.0
    awb_b_acc = 0.0
    awb_cnt = 0
    g_vals = []
    unsat_sum = 0.0
    blk_sum = 0.0

    for idx, (rv, gv, bv, unsat) in enumerate(paxels):
        row = idx // cols
        col = idx % cols
        # Center-weighted gives 3x weight to the inner 4x4 paxels (rows 1..4, cols 2..5)
        w = 3.0 if (center_mode and 1 <= row <= rows - 2 and 2 <= col <= cols - 3) else 1.0
        r_acc += w * rv
        g_acc += w * gv
        b_acc += w * bv
        w_sum += w
        g_vals.append(gv)
        unsat_sum += float(unsat)
        blk_sum += float(blk_per_win)

        # Clean AWB paxel filter: exclude clipped, very dark, or pure-color LED paxels
        rl = max(float(rv) - eff_bl, 0.0) / denom
        gl = max(float(gv) - eff_bl, 0.0) / denom
        bl = max(float(bv) - eff_bl, 0.0) / denom
        if (
            unsat >= blk_per_win
            and gl >= 0.03
            and rl < 0.85
            and gl < 0.85
            and bl < 0.85
            and bl <= 1.8 * gl
            and rl <= 2.2 * gl
        ):
            awb_r_acc += rl
            awb_g_acc += gl
            awb_b_acc += bl
            awb_w += 1.0
            awb_cnt += 1

    if w_sum <= 0.0:
        return 0.2, 0.2, 0.2, 0.2, 0.2, 0.0

    r_all = max((r_acc / w_sum) - eff_bl, 0.5) / denom
    g_all = max((g_acc / w_sum) - eff_bl, 0.5) / denom
    b_all = max((b_acc / w_sum) - eff_bl, 0.5) / denom
    if awb_cnt >= 4 and awb_w > 0.0:
        awb_r = max(awb_r_acc / awb_w, 1e-4)
        awb_g = max(awb_g_acc / awb_w, 1e-4)
        awb_b = max(awb_b_acc / awb_w, 1e-4)
    else:
        awb_r, awb_g, awb_b = r_all, g_all, b_all

    g_vals.sort()
    p99_raw = float(g_vals[-1]) if g_vals else 0.0
    p99 = max(p99_raw - eff_bl, 0.0) / denom
    clip_pct = max(0.0, min(100.0, (1.0 - unsat_sum / max(blk_sum, 1.0)) * 100.0))
    return g_all, awb_r, awb_g, awb_b, p99, clip_pct


@dataclass
class FrameStats:
    mean_luma: float = 0.0
    p99_luma: float = 0.0
    clip_pct: float = 0.0
    r_gain: float = 1.0
    g_gain: float = 1.0
    b_gain: float = 1.0


class BayerIsp:
    """Fast lookup-table Bayer ISP supporting 8/10/12-bit RGGB and GRBG."""

    def __init__(self, bayer: str, bits: int, black_level: int = 0):
        assert bayer in ("RGGB", "GRBG"), f"Unsupported bayer pattern: {bayer}"
        assert bits in (8, 10, 12), f"Unsupported bit depth: {bits}"
        self.bayer = bayer
        self.bits = bits
        self.black_level = black_level
        self.max_val = (1 << bits) - 1
        self.awb_r = 1.0
        self.awb_b = 1.0
        self._awb_initialized = False

    def _build_luts(self, r_gain: float, b_gain: float, gamma: float) -> Tuple[np.ndarray, np.ndarray, np.ndarray]:
        n = 1 << self.bits
        x = np.arange(n, dtype=np.float32)
        denom = float(self.max_val - self.black_level)
        lin = np.clip((x - self.black_level) / denom, 0.0, 1.0)
        inv_g = 1.0 / max(gamma, 0.5)
        g_norm = wb_highlight_global_gain(r_gain, b_gain)

        lut_b = (np.power(np.clip(lin * (b_gain * g_norm), 0.0, 1.0), inv_g) * 255.0 + 0.5).astype(np.uint8)
        lut_g = (np.power(np.clip(lin * g_norm, 0.0, 1.0), inv_g) * 255.0 + 0.5).astype(np.uint8)
        lut_r = (np.power(np.clip(lin * (r_gain * g_norm), 0.0, 1.0), inv_g) * 255.0 + 0.5).astype(np.uint8)
        return lut_b, lut_g, lut_r

    def _update_awb(self, r_mean: float, g_mean: float, b_mean: float, settings: IspSettings) -> Tuple[float, float]:
        if not settings.awb:
            return settings.r_gain, settings.b_gain

        eps = 1e-3
        # Gray-world AWB anchored to green, clamped for stability (matches V4L2 4.0x limit)
        target_r = float(np.clip(g_mean / max(r_mean, eps), 0.55, 3.0))
        target_b = float(np.clip(g_mean / max(b_mean, eps), 0.55, 4.0))

        if not self._awb_initialized:
            self.awb_r = target_r
            self.awb_b = target_b
            self._awb_initialized = True
        else:
            alpha = 0.12
            self.awb_r = (1.0 - alpha) * self.awb_r + alpha * target_r
            self.awb_b = (1.0 - alpha) * self.awb_b + alpha * target_b
        return self.awb_r, self.awb_b

    def _apply_flips(self, img: np.ndarray, settings: IspSettings) -> np.ndarray:
        if settings.flip_h and settings.flip_v:
            return cv2.flip(img, -1)
        if settings.flip_h:
            return cv2.flip(img, 1)
        if settings.flip_v:
            return cv2.flip(img, 0)
        return img

    def process_preview(self, raw_bytes: bytes, width: int, height: int, settings: IspSettings) -> Tuple[np.ndarray, FrameStats]:
        """Fast preview demosaic + AWB + sRGB gamma returning BGR uint8 + stats."""
        denom = float(self.max_val - self.black_level)
        if self.bits > 8:
            raw = np.frombuffer(raw_bytes, dtype=np.uint16, count=width * height).reshape((height, width))
            # Exact 2x2 Bayer bin -> half-res RGB with full 10-bit linear precision before LUT
            if self.bayer == "RGGB":
                r = raw[0::2, 0::2]
                g = (raw[0::2, 1::2] + raw[1::2, 0::2]) >> 1
                b = raw[1::2, 1::2]
            else:  # GRBG
                g = (raw[0::2, 0::2] + raw[1::2, 1::2]) >> 1
                r = raw[0::2, 1::2]
                b = raw[1::2, 0::2]

            # Subsample 8x8 for super-fast stats & AWB
            rs = r[::4, ::4].astype(np.float32)
            gs = g[::4, ::4].astype(np.float32)
            bs = b[::4, ::4].astype(np.float32)
            r_mean = max(float(rs.mean()) - self.black_level, 0.5) / denom
            g_mean = max(float(gs.mean()) - self.black_level, 0.5) / denom
            b_mean = max(float(bs.mean()) - self.black_level, 0.5) / denom
            p99 = max(float(np.percentile(gs, 99)) - self.black_level, 0.0) / denom
            clip_pct = float((gs >= self.max_val - 4).mean() * 100.0)

            # Filter clipped, dark, and bright-LED pixels out of gray-world AWB
            lo_thr = self.black_level + 0.03 * denom
            hi_thr = self.black_level + 0.85 * denom
            rl_s = np.maximum(rs - self.black_level, 0.0)
            gl_s = np.maximum(gs - self.black_level, 0.0)
            bl_s = np.maximum(bs - self.black_level, 0.0)
            awb_mask = (
                (gs >= lo_thr)
                & (rs < hi_thr)
                & (gs < hi_thr)
                & (bs < hi_thr)
                & (bl_s <= 1.8 * gl_s)
                & (rl_s <= 2.2 * gl_s)
            )
            if int(awb_mask.sum()) >= 32:
                awb_r = max(float(rl_s[awb_mask].mean()), 0.5) / denom
                awb_g = max(float(gl_s[awb_mask].mean()), 0.5) / denom
                awb_b = max(float(bl_s[awb_mask].mean()), 0.5) / denom
            else:
                awb_r, awb_g, awb_b = r_mean, g_mean, b_mean

            r_gain, b_gain = self._update_awb(awb_r, awb_g, awb_b, settings)
            lut_b, lut_g, lut_r = self._build_luts(r_gain, b_gain, settings.gamma)

            bgr = np.empty((height // 2, width // 2, 3), dtype=np.uint8)
            bgr[:, :, 0] = lut_b[np.minimum(b, self.max_val)]
            bgr[:, :, 1] = lut_g[np.minimum(g, self.max_val)]
            bgr[:, :, 2] = lut_r[np.minimum(r, self.max_val)]
        else:
            raw = np.frombuffer(raw_bytes, dtype=np.uint8, count=width * height).reshape((height, width))
            if self.bayer == "GRBG":
                # OpenCV GRBG = COLOR_BAYER_GB2BGR
                cv_code = cv2.COLOR_BAYER_GB2BGR
                gs = raw[0::8, 0::8]
                rs = raw[0::8, 1::8]
                bs = raw[1::8, 0::8]
            else:  # RGGB -> OpenCV COLOR_BAYER_BG2BGR
                cv_code = cv2.COLOR_BAYER_BG2BGR
                rs = raw[0::8, 0::8]
                gs = raw[0::8, 1::8]
                bs = raw[1::8, 1::8]

            rs_f = rs.astype(np.float32)
            gs_f = gs.astype(np.float32)
            bs_f = bs.astype(np.float32)
            r_mean = max(float(rs_f.mean()) - self.black_level, 0.5) / denom
            g_mean = max(float(gs_f.mean()) - self.black_level, 0.5) / denom
            b_mean = max(float(bs_f.mean()) - self.black_level, 0.5) / denom
            p99 = max(float(np.percentile(gs_f, 99)) - self.black_level, 0.0) / denom
            clip_pct = float((gs >= 252).mean() * 100.0)

            lo_thr = self.black_level + 0.03 * denom
            hi_thr = self.black_level + 0.85 * denom
            rl_s = np.maximum(rs_f - self.black_level, 0.0)
            gl_s = np.maximum(gs_f - self.black_level, 0.0)
            bl_s = np.maximum(bs_f - self.black_level, 0.0)
            awb_mask = (
                (gs_f >= lo_thr)
                & (rs_f < hi_thr)
                & (gs_f < hi_thr)
                & (bs_f < hi_thr)
                & (bl_s <= 1.8 * gl_s)
                & (rl_s <= 2.2 * gl_s)
            )
            if int(awb_mask.sum()) >= 32:
                awb_r = max(float(rl_s[awb_mask].mean()), 0.5) / denom
                awb_g = max(float(gl_s[awb_mask].mean()), 0.5) / denom
                awb_b = max(float(bl_s[awb_mask].mean()), 0.5) / denom
            else:
                awb_r, awb_g, awb_b = r_mean, g_mean, b_mean

            r_gain, b_gain = self._update_awb(awb_r, awb_g, awb_b, settings)
            lut_b, lut_g, lut_r = self._build_luts(r_gain, b_gain, settings.gamma)

            bgr_full = cv2.cvtColor(raw, cv_code)
            # Scale down to crisp preview size (~640px wide) before LUT
            scale = min(1.0, 680.0 / float(width))
            if scale < 0.99:
                out_w = int(width * scale) & ~1
                out_h = int(height * scale) & ~1
                bgr_small = cv2.resize(bgr_full, (out_w, out_h), interpolation=cv2.INTER_LINEAR)
            else:
                bgr_small = bgr_full

            # Apply 3-channel LUT in one C++ call
            lut3 = np.dstack([lut_b, lut_g, lut_r])  # shape (1, 256, 3)
            bgr = cv2.LUT(bgr_small, lut3)

        bgr = self._apply_flips(bgr, settings)
        stats = FrameStats(
            mean_luma=round(0.299 * r_mean + 0.587 * g_mean + 0.114 * b_mean, 4),
            p99_luma=round(p99, 4),
            clip_pct=round(clip_pct, 2),
            r_gain=round(r_gain, 3),
            g_gain=1.0,
            b_gain=round(b_gain, 3),
        )
        return bgr, stats

    def process_full_snapshot(self, raw_bytes: bytes, width: int, height: int, settings: IspSettings) -> np.ndarray:
        """Full-resolution debayer + AWB + sRGB gamma for lossless PNG snapshots."""
        r_gain = self.awb_r if settings.awb else settings.r_gain
        b_gain = self.awb_b if settings.awb else settings.b_gain
        lut_b, lut_g, lut_r = self._build_luts(r_gain, b_gain, settings.gamma)

        if self.bits > 8:
            raw = np.frombuffer(raw_bytes, dtype=np.uint16, count=width * height).reshape((height, width))
            cv_code = cv2.COLOR_BAYER_BG2BGR if self.bayer == "RGGB" else cv2.COLOR_BAYER_GB2BGR
            bgr16 = cv2.cvtColor(raw, cv_code)
            bgr16 = np.minimum(bgr16, self.max_val)
            bgr = np.empty((height, width, 3), dtype=np.uint8)
            bgr[:, :, 0] = lut_b[bgr16[:, :, 0]]
            bgr[:, :, 1] = lut_g[bgr16[:, :, 1]]
            bgr[:, :, 2] = lut_r[bgr16[:, :, 2]]
        else:
            raw = np.frombuffer(raw_bytes, dtype=np.uint8, count=width * height).reshape((height, width))
            cv_code = cv2.COLOR_BAYER_GB2BGR if self.bayer == "GRBG" else cv2.COLOR_BAYER_BG2BGR
            bgr_full = cv2.cvtColor(raw, cv_code)
            lut3 = np.dstack([lut_b, lut_g, lut_r])
            bgr = cv2.LUT(bgr_full, lut3)

        return self._apply_flips(bgr, settings)


class Imx219SoftwareAE:
    """Damped software auto-exposure controller for Sony IMX219 (manual-only sensor).

    At 1640x1232 (pixel_rate=364.8 MHz, line_length=3560 px => 9.76 us/line):
      - vblank=475  (1707 lines) = 60.0 FPS
      - vblank=2184 (3416 lines) = 30.0 FPS

    Partitions total EV (exposure_lines * analog_gain * digital_gain) to hold
    a >= 30 FPS sensor floor (and 60 FPS in well-lit scenes):
      1) exposure 4..1700 lines at vblank=475 (60 FPS) and gain=1x
      2) exposure 1700..3400 lines (60 -> 30 FPS) at gain=1x
      3) analog gain up to 10.67x (reg=232) while locked at 30 FPS
      4) digital gain up to 4.0x (reg=1024) while still locked at 30 FPS
    """

    def __init__(self, target_luma: float = 0.24):
        self.target_luma = target_luma
        self.ev: float = 2400.0  # exposure_lines * analog_gain_x * digital_gain_x
        self.cooldown: int = 0
        self.last_exposure: int = 1200
        self.last_vblank: int = 475
        self.last_again: int = 128
        self.last_dgain: int = 256

    @staticmethod
    def gain_to_reg(gain_x: float) -> int:
        # IMX219 analog gain: gain = 256 / (256 - reg), reg in [0, 232]
        gain_x = max(1.0, min(gain_x, 10.67))
        return int(round(256.0 - 256.0 / gain_x))

    @staticmethod
    def reg_to_gain(reg: int) -> float:
        reg = max(0, min(reg, 232))
        return 256.0 / (256.0 - reg)

    def sync_from_manual(self, exposure: int, vblank: int, again: int, dgain: int = 256) -> None:
        self.last_exposure = exposure
        self.last_vblank = vblank
        self.last_again = again
        self.last_dgain = dgain
        self.ev = max(10.0, exposure * self.reg_to_gain(again) * (dgain / 256.0))

    def step(self, mean_luma: float, p99_luma: float) -> Tuple[bool, int, int, int, int]:
        """Return (should_update, exposure, vblank, analogue_gain_reg, digital_gain_reg)."""
        if self.cooldown > 0:
            self.cooldown -= 1
            return False, self.last_exposure, self.last_vblank, self.last_again, self.last_dgain

        # Avoid blowing out highlights on bright white ceilings
        eff_luma = max(mean_luma, 0.003)
        ratio = self.target_luma / eff_luma
        if p99_luma > 0.95 and ratio > 1.0:
            ratio = min(ratio, 0.90)

        # Deadband: +/- 8% around target prevents hunting
        if 0.92 <= ratio <= 1.08:
            return False, self.last_exposure, self.last_vblank, self.last_again, self.last_dgain

        # Damped multiplicative update
        step_factor = float(np.clip(ratio ** 0.55, 0.55, 1.85))
        self.ev = float(np.clip(self.ev * step_factor, 10.0, 3400.0 * 10.67 * 4.0))

        # Partition EV into (exposure, vblank, analog_gain, digital_gain) with 30 FPS floor
        dgain = 256
        if self.ev <= 1700.0:
            exp = max(4, int(round(self.ev)))
            vblank = 475
            again = 0
        elif self.ev <= 3400.0:
            exp = min(3400, int(round(self.ev)))
            vblank = max(475, exp - 1228)
            again = 0
        elif self.ev <= 3400.0 * 10.67:
            exp = 3400
            vblank = 2184
            again = self.gain_to_reg(self.ev / 3400.0)
        else:
            exp = 3400
            vblank = 2184
            again = 232
            dgain = int(np.clip(round(256.0 * (self.ev / (3400.0 * 10.67))), 256, 1024))

        changed = (
            abs(exp - self.last_exposure) >= 2
            or abs(vblank - self.last_vblank) >= 16
            or abs(again - self.last_again) >= 2
            or abs(dgain - self.last_dgain) >= 8
        )
        if changed:
            self.last_exposure = exp
            self.last_vblank = vblank
            self.last_again = again
            self.last_dgain = dgain
            self.cooldown = 3  # wait 3 frames for sensor register shadow latch
        return changed, exp, vblank, again, dgain


class Imx477SoftwareAE:
    """Mode-aware damped software auto-exposure controller for 4-lane Sony IMX477.

    Dynamically adapts to both full 12.3 MP (4056x3040) and 2x2 binned (2028x1520)
    modes and any configured CSI-2 link frequency / line_length:
      1) Holds minimum vblank (maximum theoretical FPS, e.g. 59.4 fps @ 12.3 MP or
         114+ fps @ 2028x1520 at 1050 MHz link) while ramping exposure up to max_fast
      2) Smoothly extends exposure/vblank down to the FPS floor (24 fps @ 12.3 MP,
         30 fps @ 2028x1520) at analog gain = 1x
      3) Ramps analog gain up to 22.26x (reg=978) while holding the FPS floor
      4) Ramps digital gain up to 4.0x (reg=1024) in very dark scenes
    """

    PIXEL_RATE = 840_000_000
    VBLANK_MIN = 64
    EXPOSURE_OFFSET = 22

    def __init__(
        self,
        target_luma: float = 0.24,
        height: int = 3040,
        line_length: int = 4460,
        min_fps: float = 24.0,
        fast_fps: bool = False,
    ):
        self.target_luma = target_luma
        self.height = height
        self.line_length = line_length
        self.min_fps = min_fps
        self.fast_fps = fast_fps
        self.vblank_fast = self.VBLANK_MIN
        self.exp_fast = 3066
        self.vblank_floor = 2626
        self.exp_floor = 5644
        self.ev: float = 2000.0
        self.cooldown: int = 0
        self.last_exposure: int = 1600
        self.last_vblank: int = self.VBLANK_MIN
        self.last_again: int = 0
        self.last_dgain: int = 256
        self.configure_mode(height, line_length, min_fps)

    def configure_mode(self, height: int, line_length: int, min_fps: Optional[float] = None) -> None:
        self.height = max(16, int(height))
        self.line_length = max(1000, int(line_length))
        if min_fps is not None:
            self.min_fps = max(5.0, float(min_fps))

        self.vblank_fast = self.VBLANK_MIN
        self.exp_fast = max(4, self.height + self.vblank_fast - self.EXPOSURE_OFFSET)

        floor_frame_lines = int(round(self.PIXEL_RATE / (self.line_length * self.min_fps)))
        self.vblank_floor = max(self.vblank_fast, floor_frame_lines - self.height)
        self.exp_floor = max(self.exp_fast, self.height + self.vblank_floor - self.EXPOSURE_OFFSET)
        self.cooldown = 0

    @staticmethod
    def gain_to_reg(gain_x: float) -> int:
        # IMX477 analog gain: gain = 1024 / (1024 - reg), reg in [0, 978]
        gain_x = max(1.0, min(gain_x, 22.26))
        return int(round(1024.0 - 1024.0 / gain_x))

    @staticmethod
    def reg_to_gain(reg: int) -> float:
        reg = max(0, min(reg, 978))
        return 1024.0 / (1024.0 - reg)

    def sync_from_manual(self, exposure: int, vblank: int, again: int, dgain: int = 256) -> None:
        self.last_exposure = exposure
        self.last_vblank = vblank
        self.last_again = again
        self.last_dgain = dgain
        self.ev = max(10.0, exposure * self.reg_to_gain(again) * (dgain / 256.0))

    def step(self, mean_luma: float, p99_luma: float) -> Tuple[bool, int, int, int, int]:
        """Return (should_update, exposure, vblank, analogue_gain_reg, digital_gain_reg)."""
        if self.cooldown > 0:
            self.cooldown -= 1
            return False, self.last_exposure, self.last_vblank, self.last_again, self.last_dgain

        eff_luma = max(mean_luma, 0.003)
        ratio = self.target_luma / eff_luma
        if p99_luma > 0.95 and ratio > 1.0:
            ratio = min(ratio, 0.90)

        if 0.92 <= ratio <= 1.08:
            return False, self.last_exposure, self.last_vblank, self.last_again, self.last_dgain

        max_ev = float(self.exp_floor) * 22.26 * 4.0
        step_factor = float(np.clip(ratio ** 0.55, 0.55, 1.85))
        self.ev = float(np.clip(self.ev * step_factor, 10.0, max_ev))

        dgain = 256
        if self.fast_fps:
            # High-FPS priority: hold minimum vblank (full 60..351 fps sensor rate)
            # and ramp analog gain 1x..22.26x FIRST before ever slowing frame rate.
            if self.ev <= float(self.exp_fast):
                exp = max(4, int(round(self.ev)))
                vblank = self.vblank_fast
                again = 0
            elif self.ev <= float(self.exp_fast) * 22.26:
                exp = self.exp_fast
                vblank = self.vblank_fast
                again = self.gain_to_reg(self.ev / float(self.exp_fast))
            elif self.ev <= float(self.exp_floor) * 22.26:
                exp = min(self.exp_floor, int(round(self.ev / 22.26)))
                vblank = max(self.vblank_fast, exp - self.height + self.EXPOSURE_OFFSET)
                again = 978
            else:
                exp = self.exp_floor
                vblank = self.vblank_floor
                again = 978
                dgain = int(
                    np.clip(round(256.0 * (self.ev / (float(self.exp_floor) * 22.26))), 256, 1024)
                )
        elif self.ev <= float(self.exp_fast):
            exp = max(4, int(round(self.ev)))
            vblank = self.vblank_fast
            again = 0
        elif self.ev <= float(self.exp_floor):
            exp = min(self.exp_floor, int(round(self.ev)))
            vblank = max(self.vblank_fast, exp - self.height + self.EXPOSURE_OFFSET)
            again = 0
        elif self.ev <= float(self.exp_floor) * 22.26:
            exp = self.exp_floor
            vblank = self.vblank_floor
            again = self.gain_to_reg(self.ev / float(self.exp_floor))
        else:
            exp = self.exp_floor
            vblank = self.vblank_floor
            again = 978
            dgain = int(
                np.clip(round(256.0 * (self.ev / (float(self.exp_floor) * 22.26))), 256, 1024)
            )

        changed = (
            abs(exp - self.last_exposure) >= 2
            or abs(vblank - self.last_vblank) >= 16
            or abs(again - self.last_again) >= 4
            or abs(dgain - self.last_dgain) >= 8
        )
        if changed:
            self.last_exposure = exp
            self.last_vblank = vblank
            self.last_again = again
            self.last_dgain = dgain
            self.cooldown = 3
        return changed, exp, vblank, again, dgain
