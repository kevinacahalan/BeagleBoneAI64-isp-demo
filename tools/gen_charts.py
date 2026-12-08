#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
Generate reproducible dark-mode and light-mode SVG benchmark charts for docs/assets/
from measured live BeagleBone AI-64 (TDA4VM / J721E) silicon results.

Apples-to-apples comparison on the same live Sony IMX219 1640x1232 10-bit RG10
frame on Yocto Poky 6.18 (linux-ti-staging 6.18.51-ti, OpenCV 4.13, cacheable
V4L2_MEMORY_FLAG_NON_COHERENT capture buffers).

Zero third-party dependencies (Python stdlib only).

Usage:
    python3 tools/gen_charts.py
"""

from __future__ import annotations

from pathlib import Path
from xml.sax.saxutils import escape

ROOT = Path(__file__).resolve().parent.parent
ASSETS = ROOT / "docs" / "assets"

THEMES = {
    "dark": {
        "bg": "#0d1117",
        "card": "#161b22",
        "border": "#30363d",
        "track": "#21262d",
        "fg": "#e6edf3",
        "muted": "#8b949e",
        "sw": "#6e7681",
        "vpac": "#2ea043",
        "accent": "#58a6ff",
    },
    "light": {
        "bg": "#ffffff",
        "card": "#f6f8fa",
        "border": "#d0d7de",
        "track": "#eaeef2",
        "fg": "#1f2328",
        "muted": "#656d76",
        "sw": "#8c959f",
        "vpac": "#1a7f37",
        "accent": "#0969da",
    },
}

# Same-OS, same-frame (1640x1232 live IMX219 RG10) benchmark data:
# (label, sw_ms, vpac_ms, sw_fps, vpac_fps, note)
LATENCY_ROWS = [
    (
        "ISP Stage Only (Zero-Copy)",
        86.91,
        4.45,
        11.5,
        224.6,
        "19.5× faster · 3.24 ms VISS0 silicon",
    ),
    (
        "Full-Res 1640×1232 → BGR8",
        86.91,
        9.96,
        11.5,
        100.3,
        "8.7× faster · 7-stage HW vs 1T SW",
    ),
    (
        "Preview 820×616 + JPEG Q=82",
        32.26,
        14.68,
        31.0,
        68.1,
        "2.2× faster · 2× decimated vs 2×2 bin",
    ),
]

# A72 single-core CPU usage (%) for the same 3 workloads:
# (label, sw_cpu, vpac_cpu, note)
CPU_ROWS = [
    ("ISP Stage Only (Zero-Copy)", 98.9, 11.2, "8.8× lower A72 CPU (2.9% in Debian run)"),
    ("Full-Res 1640×1232 → BGR8", 98.9, 60.2, "A72 only runs YUYV→BGR8 NEON conversion"),
    ("Preview 820×616 + JPEG Q=82", 99.1, 72.8, "A72 runs NEON color convert + JPEG encode"),
]


def render_chart(theme_name: str) -> str:
    t = THEMES[theme_name]
    W, H = 920, 420
    lines: list[str] = [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="BeagleBone AI-64 VPAC0/VISS0 Hardware ISP vs Cortex-A72 Software ISP Benchmark">',
        "  <defs>",
        "    <style>",
        "      .title { font: 700 16px -apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif; }",
        "      .subtitle { font: 400 12px -apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif; }",
        "      .sec { font: 600 13px -apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif; }",
        "      .lbl { font: 600 12px -apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif; }",
        "      .val { font: 600 11.5px ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }",
        "      .note { font: 400 11px -apple-system, BlinkMacSystemFont, 'Segoe UI', Helvetica, Arial, sans-serif; }",
        "    </style>",
        "  </defs>",
        f'  <rect x="0" y="0" width="{W}" height="{H}" rx="12" fill="{t["bg"]}" stroke="{t["border"]}"/>',
        f'  <text x="24" y="34" class="title" fill="{t["fg"]}">BeagleBone AI-64 Silicon: VPAC0/VISS0 Hardware vs. A72 Software ISP</text>',
        f'  <text x="24" y="54" class="subtitle" fill="{t["muted"]}">Same live IMX219 1640×1232 10-bit RG10 frame · Yocto Poky 6.18 (6.18.51-ti) · Lower is better</text>',
        # Legend (right-aligned, clear of title)
        f'  <rect x="652" y="22" width="12" height="12" rx="3" fill="{t["sw"]}"/>',
        f'  <text x="670" y="32" class="note" fill="{t["fg"]}">A72 SW ISP</text>',
        f'  <rect x="756" y="22" width="12" height="12" rx="3" fill="{t["vpac"]}"/>',
        f'  <text x="774" y="32" class="note" fill="{t["fg"]}">VPAC0 HW (Option 1)</text>',
    ]

    # Left card: Latency (ms)
    lx, ly, lw, lh = 24, 72, 430, 314
    lines.append(f'  <rect x="{lx}" y="{ly}" width="{lw}" height="{lh}" rx="8" fill="{t["card"]}" stroke="{t["border"]}"/>')
    lines.append(f'  <text x="{lx + 16}" y="{ly + 26}" class="sec" fill="{t["fg"]}">Frame Latency (ms) &amp; Throughput (FPS)</text>')

    max_ms = 95.0
    bar_x = lx + 16
    bar_w = lw - 32
    y = ly + 52
    for label, sw_ms, vpac_ms, sw_fps, vpac_fps, note in LATENCY_ROWS:
        lines.append(f'  <text x="{bar_x}" y="{y}" class="lbl" fill="{t["fg"]}">{escape(label)}</text>')
        lines.append(f'  <text x="{bar_x + bar_w}" y="{y}" text-anchor="end" class="note" fill="{t["accent"]}">{escape(note)}</text>')

        # SW bar
        y_sw = y + 8
        track_w = bar_w - 156
        w_sw = max(4.0, (sw_ms / max_ms) * track_w)
        lines.append(f'  <rect x="{bar_x}" y="{y_sw}" width="{track_w}" height="16" rx="4" fill="{t["track"]}"/>')
        lines.append(f'  <rect x="{bar_x}" y="{y_sw}" width="{w_sw:.1f}" height="16" rx="4" fill="{t["sw"]}"/>')
        lines.append(
            f'  <text x="{bar_x + bar_w}" y="{y_sw + 12}" text-anchor="end" class="val" fill="{t["muted"]}">{sw_ms:.2f} ms ({sw_fps:.1f} FPS)</text>'
        )

        # VPAC bar
        y_vp = y + 30
        w_vp = max(4.0, (vpac_ms / max_ms) * track_w)
        lines.append(f'  <rect x="{bar_x}" y="{y_vp}" width="{track_w}" height="16" rx="4" fill="{t["track"]}"/>')
        lines.append(f'  <rect x="{bar_x}" y="{y_vp}" width="{w_vp:.1f}" height="16" rx="4" fill="{t["vpac"]}"/>')
        lines.append(
            f'  <text x="{bar_x + bar_w}" y="{y_vp + 12}" text-anchor="end" class="val" fill="{t["vpac"]}">{vpac_ms:.2f} ms ({vpac_fps:.1f} FPS)</text>'
        )
        y += 86

    # Right card: A72 CPU usage (% of 1 core)
    rx, ry, rw, rh = 466, 72, 430, 314
    lines.append(f'  <rect x="{rx}" y="{ry}" width="{rw}" height="{rh}" rx="8" fill="{t["card"]}" stroke="{t["border"]}"/>')
    lines.append(f'  <text x="{rx + 16}" y="{ry + 26}" class="sec" fill="{t["fg"]}">Cortex-A72 CPU Load (% of 1 Core)</text>')

    rbar_x = rx + 16
    rbar_w = rw - 32
    y = ry + 52
    for label, sw_cpu, vpac_cpu, note in CPU_ROWS:
        lines.append(f'  <text x="{rbar_x}" y="{y}" class="lbl" fill="{t["fg"]}">{escape(label)}</text>')
        lines.append(f'  <text x="{rbar_x}" y="{y + 62}" class="note" fill="{t["muted"]}">{escape(note)}</text>')

        # SW bar
        y_sw = y + 8
        w_sw = max(4.0, (sw_cpu / 100.0) * (rbar_w - 78))
        lines.append(f'  <rect x="{rbar_x}" y="{y_sw}" width="{rbar_w - 78}" height="16" rx="4" fill="{t["track"]}"/>')
        lines.append(f'  <rect x="{rbar_x}" y="{y_sw}" width="{w_sw:.1f}" height="16" rx="4" fill="{t["sw"]}"/>')
        lines.append(f'  <text x="{rbar_x + rbar_w - 70}" y="{y_sw + 12}" class="val" fill="{t["muted"]}">{sw_cpu:5.1f}%</text>')

        # VPAC bar
        y_vp = y + 30
        w_vp = max(4.0, (vpac_cpu / 100.0) * (rbar_w - 78))
        lines.append(f'  <rect x="{rbar_x}" y="{y_vp}" width="{rbar_w - 78}" height="16" rx="4" fill="{t["track"]}"/>')
        lines.append(f'  <rect x="{rbar_x}" y="{y_vp}" width="{w_vp:.1f}" height="16" rx="4" fill="{t["vpac"]}"/>')
        lines.append(f'  <text x="{rbar_x + rbar_w - 70}" y="{y_vp + 12}" class="val" fill="{t["vpac"]}">{vpac_cpu:5.1f}%</text>')
        y += 86

    lines.append(
        f'  <text x="24" y="405" class="note" fill="{t["muted"]}">tools/vpac_isp/benchmark_isp.py (1T SW baseline; GLBCE off by default, +15 µs when on; rows 1–2 share 86.91 ms SW).</text>'
    )
    lines.append("</svg>\n")
    return "\n".join(lines)


def main() -> int:
    ASSETS.mkdir(parents=True, exist_ok=True)
    for theme in ("dark", "light"):
        out = ASSETS / f"isp-bench-{theme}.svg"
        out.write_text(render_chart(theme), encoding="utf-8")
        print(f"Wrote {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
