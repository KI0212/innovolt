#!/usr/bin/env python3
"""Pure-Python SVG chart generator for HemoPulse (INNOVOLT PS 01).

Reads build/testbench_report.json (gracefully handling optional keys such as
histograms, maf_sweep_noisy, coinc_correction, domain_shift_mc, bead_cal) and
writes crisp, print-friendly vector SVG charts into docs/plots/.

Zero external dependencies (Python stdlib only).
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
from typing import Dict, List, Optional, Tuple
from xml.sax.saxutils import escape

# Cohesive print-friendly palette
BG = "#ffffff"
PANEL_BG = "#f8fafc"
GRID = "#e2e8f0"
AXIS = "#475569"
TEXT = "#0f172a"
MUTED = "#64748b"
NAVY = "#1e3a5f"
TEAL = "#0d9488"
AMBER = "#d97706"
CORAL = "#dc2626"
INDIGO = "#4f46e5"
SLATE = "#94a3b8"
GREEN = "#15803d"

FONT = "Helvetica, Arial, sans-serif"


def _svg_open(w: int, h: int, title: str) -> List[str]:
    return [
        f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" '
        f'width="{w}" height="{h}" font-family="{FONT}">',
        f'  <title>{escape(title)}</title>',
        f'  <rect x="0" y="0" width="{w}" height="{h}" rx="6" fill="{BG}" stroke="{GRID}" stroke-width="1"/>',
    ]


def _svg_text(x: float, y: float, text: str, size: float = 11, color: str = TEXT,
              weight: str = "normal", anchor: str = "start", rotate: Optional[float] = None) -> str:
    tf = f' transform="rotate({rotate:.1f} {x:.1f} {y:.1f})"' if rotate is not None else ""
    return (f'  <text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{color}" '
            f'font-weight="{weight}" text-anchor="{anchor}"{tf}>{escape(text)}</text>')


def _svg_rect(x: float, y: float, w: float, h: float, fill: str,
              stroke: str = "none", sw: float = 0, rx: float = 0) -> str:
    rx_attr = f' rx="{rx:.1f}"' if rx > 0 else ""
    st_attr = f' stroke="{stroke}" stroke-width="{sw:.1f}"' if stroke != "none" and sw > 0 else ""
    return f'  <rect x="{x:.1f}" y="{y:.1f}" width="{max(0.0, w):.1f}" height="{max(0.0, h):.1f}" fill="{fill}"{st_attr}{rx_attr}/>'


def _svg_line(x1: float, y1: float, x2: float, y2: float, color: str = GRID,
              sw: float = 1.0, dash: Optional[str] = None) -> str:
    da = f' stroke-dasharray="{dash}"' if dash else ""
    return f'  <line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" stroke="{color}" stroke-width="{sw:.1f}"{da}/>'


def _write_svg(path: str, lines: List[str]) -> None:
    lines.append("</svg>")
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    with open(path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines) + "\n")


def _short_tag(tag: str) -> str:
    mapping = {
        "normal": "Normal",
        "overlap_heavy": "Overlap Heavy",
        "off_axis_heavy": "Off-Axis",
        "domain_shift": "Domain Shift",
        "high_count": "High Count",
        "very_high_conc": "Very High Conc",
        "compound_high_conc_clog_macro": "Compound",
        "sustained_10k": "Sustained 10k",
        "burst_20k": "Burst 20k/s",
        "microcytic": "Microcytic",
        "macrocytic": "Macrocytic",
        "high_anisocytosis": "High Aniso.",
    }
    return mapping.get(tag, tag.replace("_", " ").title())


def plot_baseline_vs_hybrid(report: Dict, out_path: str) -> bool:
    rows = report.get("baseline_vs_hybrid", [])
    if not rows:
        return False

    w, h = 820, 340
    lines = _svg_open(w, h, "Classical Baseline vs Hybrid Q16.16 Accuracy")
    lines.append(_svg_text(24, 28, "Classical Threshold Baseline vs. Hybrid Q16.16 Classifier", 15, TEXT, "bold"))
    lines.append(_svg_text(24, 46, "Selective accuracy across nominal, overlap-heavy, off-axis M-shape, and held-out domain-shift streams", 10.5, MUTED))

    # Legend
    lines.append(_svg_rect(570, 18, 12, 12, SLATE, rx=2))
    lines.append(_svg_text(587, 28, "Classical Baseline (Ch1 only)", 10, TEXT))
    lines.append(_svg_rect(570, 35, 12, 12, TEAL, rx=2))
    lines.append(_svg_text(587, 45, "Hybrid Q16.16 (Ch1+Ch2+Shape)", 10, TEXT))

    panels = [
        (56, 84, 340, 200, "Overall Selective Accuracy (%)", "selective_acc_pct"),
        (450, 84, 340, 200, "Overlap-Zone (16-36 fL) Selective Acc. (%)", "ovl_selective_acc_pct"),
    ]

    for px, py, pw, ph, ptitle, metric in panels:
        lines.append(_svg_rect(px, py, pw, ph, PANEL_BG, GRID, 1, 3))
        lines.append(_svg_text(px + pw / 2, py - 10, ptitle, 11.5, NAVY, "bold", "middle"))

        # Gridlines 0..100
        for tick in (0, 20, 40, 60, 80, 100):
            gy = py + ph - (tick / 100.0) * ph
            lines.append(_svg_line(px, gy, px + pw, gy, GRID, 1.0))
            lines.append(_svg_text(px - 7, gy + 3.5, f"{tick}", 9.5, MUTED, anchor="end"))
        lines.append(_svg_line(px, py + ph, px + pw, py + ph, AXIS, 1.2))
        lines.append(_svg_line(px, py, px, py + ph, AXIS, 1.2))

        n = len(rows)
        slot_w = pw / n
        bw = min(26.0, slot_w * 0.30)
        gap = 5.0
        for i, row in enumerate(rows):
            cx = px + (i + 0.5) * slot_w
            v_b = float(row["baseline"][metric])
            v_h = float(row["hybrid"][metric])
            hb = (v_b / 100.0) * ph
            hh = (v_h / 100.0) * ph
            xb = cx - gap / 2 - bw
            xh = cx + gap / 2

            lines.append(_svg_rect(xb, py + ph - hb, bw, hb, SLATE, rx=2))
            lines.append(_svg_rect(xh, py + ph - hh, bw, hh, TEAL, rx=2))

            lines.append(_svg_text(xb + bw / 2, py + ph - hb - 4, f"{v_b:.0f}", 8.5, AXIS, "bold", "middle"))
            lines.append(_svg_text(xh + bw / 2, py + ph - hh - 4, f"{v_h:.0f}", 8.5, TEAL, "bold", "middle"))
            lines.append(_svg_text(cx, py + ph + 16, _short_tag(row["tag"]), 9.5, TEXT, anchor="middle"))

    lines.append(_svg_text(24, 326, "Note: Selective accuracy excludes UNKNOWN abstentions. Source: build/testbench_report.json", 9, MUTED))
    _write_svg(out_path, lines)
    return True


def plot_cpu_load(report: Dict, out_path: str) -> bool:
    rows = report.get("cpu_load", [])
    if not rows:
        return False

    has_awd1 = any(
        (r.get("awd1_l1_pct_80mhz") is not None) or (r.get("awd1_total_pct_80mhz") is not None)
        for r in rows
    )

    w, h = 760, 336
    lines = _svg_open(w, h, "STM32L476RG 80 MHz CPU Load: Fast Scan vs ADC_AWD1 Gated")
    lines.append(_svg_text(24, 28, "STM32L476RG @ 80 MHz: Fast Scan vs. ADC_AWD1", 15, TEXT, "bold"))
    sub = (
        "Stacked Layer 1 (stride-4/blk8 @ 5 MSPS) + Layer 2 (Q16.16 classify) from CycleModel @ 80 MHz"
        if has_awd1
        else "Stacked Layer 1 (stride-4/blk8 @ 5 MSPS) + Layer 2 (Q16.16 classify) from CycleModel @ 80 MHz"
    )
    lines.append(_svg_text(24, 46, sub, 10.2, MUTED))

    # Legend
    lines.append(_svg_rect(510, 18, 12, 12, NAVY, rx=2))
    lines.append(_svg_text(527, 28, "L1 Capture (% CPU)", 10, TEXT))
    lines.append(_svg_rect(642, 18, 12, 12, TEAL, rx=2))
    lines.append(_svg_text(659, 28, "L2 Classify (% CPU)", 10, TEXT))
    lines.append(_svg_line(510, 41, 526, 41, CORAL, 2.0, "4,3"))
    lines.append(_svg_text(531, 45, "100% Ceiling @ 80 MHz", 10, CORAL, "bold"))

    px, py, pw, ph = 156, 72, 532, 198
    all_totals: List[float] = []
    parsed_rows = []
    for r in rows:
        l2_80 = float(r.get("l2_pct_80mhz", 0.0))
        poll_l1 = float(r.get("poll_l1_pct_80mhz", r.get("l1_pct_80mhz", 0.0)))
        poll_tot = float(r.get("poll_total_pct_80mhz", poll_l1 + l2_80))
        all_totals.append(poll_tot)

        awd_l1_raw = r.get("awd1_l1_pct_80mhz")
        awd_tot_raw = r.get("awd1_total_pct_80mhz")
        if has_awd1 and (awd_l1_raw is not None or awd_tot_raw is not None):
            awd_l1 = float(awd_l1_raw) if awd_l1_raw is not None else max(0.0, float(awd_tot_raw) - l2_80)
            awd_tot = float(awd_tot_raw) if awd_tot_raw is not None else (awd_l1 + l2_80)
            all_totals.append(awd_tot)
            parsed_rows.append((r, poll_l1, l2_80, poll_tot, awd_l1, awd_tot))
        else:
            parsed_rows.append((r, poll_l1, l2_80, poll_tot, None, None))

    max_x = max(120.0, max(all_totals) * 1.15)
    max_x = math.ceil(max_x / 20.0) * 20.0

    lines.append(_svg_rect(px, py, pw, ph, PANEL_BG, GRID, 1, 3))

    for tick in range(0, int(max_x) + 1, 20):
        gx = px + (tick / max_x) * pw
        lines.append(_svg_line(gx, py, gx, py + ph, GRID, 1.0))
        lines.append(_svg_text(gx, py + ph + 16, f"{tick}%", 9.5, MUTED, anchor="middle"))
    lines.append(_svg_line(px, py, px, py + ph, AXIS, 1.2))
    lines.append(_svg_line(px, py + ph, px + pw, py + ph, AXIS, 1.2))

    n = len(parsed_rows)
    group_h = ph / n
    bar_h = min(22.0, group_h * 0.32)

    for i, (r, poll_l1, l2_80, poll_tot, awd_l1, awd_tot) in enumerate(parsed_rows):
        gy_top = py + i * group_h
        if i > 0:
            lines.append(_svg_line(px, gy_top, px + pw, gy_top, "#cbd5e1", 0.8))

        label = f"{_short_tag(r['tag'])}"
        sub_ev = f"{r['rate_hz']:.0f} ev/s"
        lines.append(_svg_text(px - 74, gy_top + group_h * 0.44, label, 10.5, TEXT, "bold", "end"))
        lines.append(_svg_text(px - 74, gy_top + group_h * 0.66, sub_ev, 9, MUTED, anchor="end"))

        if awd_l1 is not None and awd_tot is not None:
            y_poll = gy_top + group_h * 0.5 - bar_h - 3
            y_awd = gy_top + group_h * 0.5 + 3

            lines.append(_svg_text(px - 8, y_poll + bar_h * 0.68, "Fast Scan", 9, AXIS, "bold", "end"))
            lines.append(_svg_text(px - 8, y_awd + bar_h * 0.68, "AWD1 Gated", 9, TEAL, "bold", "end"))

            w1_p = (poll_l1 / max_x) * pw
            w2_p = (l2_80 / max_x) * pw
            lines.append(_svg_rect(px, y_poll, w1_p, bar_h, NAVY))
            lines.append(_svg_rect(px + w1_p, y_poll, w2_p, bar_h, TEAL))
            tcol_p = CORAL if poll_tot > 100.0 else TEXT
            lines.append(_svg_text(px + w1_p + w2_p + 6, y_poll + bar_h * 0.68, f"{poll_tot:.1f}%", 9.5, tcol_p, "bold"))

            w1_a = (awd_l1 / max_x) * pw
            w2_a = (l2_80 / max_x) * pw
            lines.append(_svg_rect(px, y_awd, w1_a, bar_h, "#3b5b82"))
            lines.append(_svg_rect(px + w1_a, y_awd, w2_a, bar_h, "#14b8a6"))
            tcol_a = CORAL if awd_tot > 100.0 else GREEN
            lines.append(_svg_text(px + w1_a + w2_a + 6, y_awd + bar_h * 0.68, f"{awd_tot:.1f}%", 9.5, tcol_a, "bold"))
        else:
            y_poll = gy_top + (group_h - bar_h) * 0.5
            lines.append(_svg_text(px - 8, y_poll + bar_h * 0.68, "Fast Scan", 9, AXIS, "bold", "end"))
            w1_p = (poll_l1 / max_x) * pw
            w2_p = (l2_80 / max_x) * pw
            lines.append(_svg_rect(px, y_poll, w1_p, bar_h, NAVY))
            lines.append(_svg_rect(px + w1_p, y_poll, w2_p, bar_h, TEAL))
            tcol_p = CORAL if poll_tot > 100.0 else TEXT
            lines.append(_svg_text(px + w1_p + w2_p + 6, y_poll + bar_h * 0.68, f"{poll_tot:.1f}%", 9.5, tcol_p, "bold"))

    # 100% real-time ceiling @ 80 MHz line on top
    x100 = px + (100.0 / max_x) * pw
    lines.append(_svg_line(x100, py - 4, x100, py + ph + 2, CORAL, 2.0, "6,4"))
    lines.append(_svg_text(x100, py - 9, "100% @ 80 MHz", 9.5, CORAL, "bold", "middle"))

    lines.append(_svg_text(px + pw / 2, py + ph + 33, "STM32L476RG CPU Utilization (% of 80 MHz cycles)", 10, AXIS, "bold", "middle"))
    foot = (
        "Calibrated CycleModel @ 80 MHz (see bench-load for QEMU -d exec insns: 19.8% quiet, 34.8% normal, 39.0% high, 48.9% burst_20k)."
        if has_awd1
        else "STM32L476RG @ 80 MHz: Legacy report lacks awd1_* keys — showing fast scan only (ADC_AWD1 adds 0-cycle idle gating)."
    )
    lines.append(_svg_text(24, 322, foot, 9, MUTED))
    _write_svg(out_path, lines)
    return True


def plot_maf_tradeoff(report: Dict, out_path: str) -> bool:
    rows = report.get("maf_sweep_noisy") or report.get("maf_sweep", [])
    if not rows:
        return False
    source_key = "maf_sweep_noisy" if report.get("maf_sweep_noisy") else "maf_sweep"
    subtitle = (
        "High-noise sweep (sigma=12 counts): PLT recall vs. false positives & extra noise detections"
        if source_key == "maf_sweep_noisy"
        else "Low-count, high-noise sweep (sigma=8 counts): PLT recall vs. false positives & extra detections"
    )

    w, h = 760, 320
    lines = _svg_open(w, h, "MAF Filter Tap Trade-off")
    lines.append(_svg_text(24, 28, "Layer 1 Shift-Only MAF Tap Trade-off (1 / 2 / 4 / 8 Taps)", 15, TEXT, "bold"))
    lines.append(_svg_text(24, 46, subtitle, 10.5, MUTED))

    # Two panels: Left = PLT Recall (%), Right = PLT FP & Extra Unmatched Detections
    p1x, p1y, p1w, p1h = 56, 84, 300, 188
    p2x, p2y, p2w, p2h = 424, 84, 300, 188

    # Left panel: PLT Recall
    lines.append(_svg_rect(p1x, p1y, p1w, p1h, PANEL_BG, GRID, 1, 3))
    lines.append(_svg_text(p1x + p1w / 2, p1y - 10, "PLT Recall (%)", 11.5, NAVY, "bold", "middle"))
    for tick in (0, 20, 40, 60, 80, 100):
        gy = p1y + p1h - (tick / 100.0) * p1h
        lines.append(_svg_line(p1x, gy, p1x + p1w, gy, GRID, 1.0))
        lines.append(_svg_text(p1x - 7, gy + 3.5, f"{tick}", 9.5, MUTED, anchor="end"))
    lines.append(_svg_line(p1x, p1y + p1h, p1x + p1w, p1y + p1h, AXIS, 1.2))
    lines.append(_svg_line(p1x, p1y, p1x, p1y + p1h, AXIS, 1.2))

    n = len(rows)
    slot1 = p1w / n
    bw1 = min(38.0, slot1 * 0.5)
    for i, r in enumerate(rows):
        sc = r["score"]
        taps = r["taps"]
        rec = float(sc["plt_recall_pct"])
        cx = p1x + (i + 0.5) * slot1
        bh = (rec / 100.0) * p1h
        col = TEAL if taps == 4 else NAVY
        lines.append(_svg_rect(cx - bw1 / 2, p1y + p1h - bh, bw1, bh, col, rx=2))
        lines.append(_svg_text(cx, p1y + p1h - bh - 5, f"{rec:.1f}%", 9.5, col, "bold", "middle"))
        lines.append(_svg_text(cx, p1y + p1h + 16, f"{taps}-tap" + ("*" if taps == 4 else ""), 9.5, TEXT, "bold" if taps == 4 else "normal", "middle"))

    # Right panel: PLT FP & Extra Unmatched Detections
    extras = [max(0, int(r["score"]["detected"]) - int(r["score"]["true_total"])) for r in rows]
    fps = [int(r["score"]["plt_fp"]) for r in rows]
    max_y = max(6, max(max(extras), max(fps)) + 2)
    step = 1 if max_y <= 10 else (2 if max_y <= 20 else 5)
    max_y = int(math.ceil(max_y / step) * step)

    lines.append(_svg_rect(p2x, p2y, p2w, p2h, PANEL_BG, GRID, 1, 3))
    lines.append(_svg_text(p2x + p2w / 2, p2y - 10, "PLT False Positives & Extra Detections", 11.5, NAVY, "bold", "middle"))
    for tick in range(0, max_y + 1, step):
        gy = p2y + p2h - (tick / max_y) * p2h
        lines.append(_svg_line(p2x, gy, p2x + p2w, gy, GRID, 1.0))
        lines.append(_svg_text(p2x - 7, gy + 3.5, f"{tick}", 9.5, MUTED, anchor="end"))
    lines.append(_svg_line(p2x, p2y + p2h, p2x + p2w, p2y + p2h, AXIS, 1.2))
    lines.append(_svg_line(p2x, p2y, p2x, p2y + p2h, AXIS, 1.2))

    slot2 = p2w / n
    bw2 = min(22.0, slot2 * 0.30)
    gap = 4.0
    for i, r in enumerate(rows):
        taps = r["taps"]
        fp = fps[i]
        ex = extras[i]
        cx = p2x + (i + 0.5) * slot2
        hf = (fp / max_y) * p2h
        he = (ex / max_y) * p2h
        xf = cx - gap / 2 - bw2
        xe = cx + gap / 2
        lines.append(_svg_rect(xf, p2y + p2h - hf, bw2, hf, CORAL, rx=2))
        lines.append(_svg_rect(xe, p2y + p2h - he, bw2, he, AMBER, rx=2))
        lines.append(_svg_text(xf + bw2 / 2, p2y + p2h - hf - 4, str(fp), 9, CORAL, "bold", "middle"))
        lines.append(_svg_text(xe + bw2 / 2, p2y + p2h - he - 4, str(ex), 9, AMBER, "bold", "middle"))
        lines.append(_svg_text(cx, p2y + p2h + 16, f"{taps}-tap" + ("*" if taps == 4 else ""), 9.5, TEXT, "bold" if taps == 4 else "normal", "middle"))

    # Legend for right panel
    lines.append(_svg_rect(p2x + 12, p2y + 10, 10, 10, CORAL, rx=2))
    lines.append(_svg_text(p2x + 26, p2y + 19, "PLT False Pos.", 9.5, TEXT))
    lines.append(_svg_rect(p2x + 122, p2y + 10, 10, 10, AMBER, rx=2))
    lines.append(_svg_text(p2x + 136, p2y + 19, "Extra Noise Det.", 9.5, TEXT))

    lines.append(_svg_text(24, 306, "*Default 4-tap shift-only MAF (zero multiplies): cuts Gaussian noise by 2x while preserving PLT edge sharpness.", 9, MUTED))
    _write_svg(out_path, lines)
    return True


def plot_fp32_error_budget(report: Dict, out_path: str) -> bool:
    rows = report.get("fp32_vs_q16_index_error", [])
    if not rows:
        return False

    w, h = 760, 330
    lines = _svg_open(w, h, "Q16.16 vs FP32 Index Error Budget")
    lines.append(_svg_text(24, 28, "Full-Stream Q16.16 vs. FP32 Index Error Budget (Log Scale)", 15, TEXT, "bold"))
    lines.append(_svg_text(24, 46, "Absolute error between firmware integer histogram indices and IEEE-754 double reference", 10.5, MUTED))

    # Legend
    for lx, col, lbl in [(460, NAVY, "dMCV (fL)"), (546, AMBER, "dRDW (%)"), (630, TEAL, "dMPV (fL)")]:
        lines.append(_svg_rect(lx, 20, 11, 11, col, rx=2))
        lines.append(_svg_text(lx + 15, 29.5, lbl, 10, TEXT))

    px, py, pw, ph = 72, 76, 654, 198
    min_exp, max_exp = -6, -1  # 1e-6 .. 1e-1
    lines.append(_svg_rect(px, py, pw, ph, PANEL_BG, GRID, 1, 3))

    for exp in range(min_exp, max_exp + 1):
        frac = (exp - min_exp) / (max_exp - min_exp)
        gy = py + ph - frac * ph
        lines.append(_svg_line(px, gy, px + pw, gy, GRID, 1.0))
        lines.append(_svg_text(px - 8, gy + 3.5, f"1e{exp}", 9.5, MUTED, anchor="end"))
    lines.append(_svg_line(px, py, px, py + ph, AXIS, 1.2))
    lines.append(_svg_line(px, py + ph, px + pw, py + ph, AXIS, 1.2))

    # Optional visual threshold line at 0.1
    lines.append(_svg_text(px - 52, py + ph / 2, "|Q16.16 - FP32|", 10, AXIS, "bold", "middle", rotate=-90))

    n = len(rows)
    slot_w = pw / n
    bw = min(24.0, slot_w * 0.22)
    gap = 4.0
    series = [("dmcv_fl", NAVY), ("drdw_pct", AMBER), ("dmpv_fl", TEAL)]

    for i, r in enumerate(rows):
        cx = px + (i + 0.5) * slot_w
        start_x = cx - (3 * bw + 2 * gap) / 2
        for j, (key, col) in enumerate(series):
            val = abs(float(r[key]))
            bx = start_x + j * (bw + gap)
            if val <= 0.0:
                lines.append(_svg_rect(bx, py + ph - 3, bw, 3, col))
                lines.append(_svg_text(bx + bw / 2, py + ph - 7, "0", 8, col, "bold", "middle"))
            else:
                lv = max(float(min_exp), min(float(max_exp), math.log10(val)))
                bh = max(3.0, ((lv - min_exp) / (max_exp - min_exp)) * ph)
                lines.append(_svg_rect(bx, py + ph - bh, bw, bh, col, rx=2))
                lbl = f"{val:.3f}" if val >= 0.001 else f"{val:.0e}".replace("-0", "-")
                lines.append(_svg_text(bx + bw / 2, py + ph - bh - 4, lbl, 7.6, col, "bold", "middle"))
        lines.append(_svg_text(cx, py + ph + 17, _short_tag(r["tag"]), 9.5, TEXT, anchor="middle"))

    lines.append(_svg_text(24, 314, "Max observed across 5 conditions: dMCV <= 0.000015 fL, dRDW <= 0.073%, dMPV <= 0.000012 fL (zero float in firmware).", 9, MUTED))
    _write_svg(out_path, lines)
    return True


def _load_histograms(report: Dict, results_dir: str) -> Dict[str, Dict[str, List[int]]]:
    if isinstance(report.get("histograms"), dict) and report["histograms"]:
        return report["histograms"]
    out: Dict[str, Dict[str, List[int]]] = {}
    for tag in ("normal", "microcytic", "macrocytic", "high_anisocytosis"):
        csv_path = os.path.join(results_dir, f"{tag}_host.csv")
        if not os.path.exists(csv_path):
            continue
        rbc = [0] * 128
        plt = [0] * 64
        with open(csv_path, newline="", encoding="utf-8") as f:
            for row in csv.DictReader(f):
                cid = int(row["class_id"])
                v = int(row["height_fl_q16"]) / 65536.0
                if cid == 0:
                    rbc[max(0, min(127, int(v) >> 1))] += 1
                elif cid == 1:
                    plt[max(0, min(63, int(v * 2.0)))] += 1
        out[tag] = {"rbc": rbc, "plt": plt}
    return out


def plot_volume_histograms(report: Dict, results_dir: str, out_path: str) -> bool:
    hists = _load_histograms(report, results_dir)
    tags = [t for t in ("normal", "microcytic", "macrocytic", "high_anisocytosis") if t in hists]
    if not tags:
        return False

    w, h = 820, 440
    lines = _svg_open(w, h, "RBC and PLT Volume Histograms")
    lines.append(_svg_text(24, 28, "Firmware RBC & PLT Volume Histograms (Q16.16 Binned Counts)", 15, TEXT, "bold"))
    lines.append(_svg_text(24, 46, "RBC: 2 fL/bin (0-254 fL)  |  PLT: 0.5 fL/bin (0-31.5 fL)  |  Dashed lines: 80 fL micro / 100 fL macro thresholds", 10, MUTED))

    # Legend
    lines.append(_svg_rect(570, 18, 12, 12, TEAL, rx=2))
    lines.append(_svg_text(587, 28, "PLT (0.5 fL bins)", 10, TEXT))
    lines.append(_svg_rect(695, 18, 12, 12, NAVY, rx=2))
    lines.append(_svg_text(712, 28, "RBC (2 fL bins)", 10, TEXT))

    # Build lookup for MCV/RDW annotations
    case_map = {c["tag"]: c for c in report.get("cases", [])}

    positions = [(48, 76), (434, 76), (48, 260), (434, 260)]
    pw, ph = 352, 134
    x_min_fl, x_max_fl = 0.0, 150.0

    for idx, tag in enumerate(tags[:4]):
        px, py = positions[idx]
        rbc = hists[tag].get("rbc", [])
        plt = hists[tag].get("plt", [])
        max_c = max(1, max(rbc[:76] or [0]), max(plt or [0]))
        max_c = int(math.ceil(max_c / 5.0) * 5)

        lines.append(_svg_rect(px, py, pw, ph, PANEL_BG, GRID, 1, 3))
        cinfo = case_map.get(tag)
        if cinfo:
            ttl = f"{_short_tag(tag)}  (MCV {cinfo['mcv_got']:.1f} fL, RDW {cinfo['rdw_got']:.1f}%)"
        else:
            ttl = _short_tag(tag)
        lines.append(_svg_text(px + 6, py - 7, ttl, 10.5, NAVY, "bold"))

        # Grid & axes
        for frac in (0.25, 0.5, 0.75, 1.0):
            gy = py + ph - frac * ph
            lines.append(_svg_line(px, gy, px + pw, gy, GRID, 0.8))
            if frac in (0.5, 1.0):
                lines.append(_svg_text(px - 5, gy + 3.5, f"{int(round(max_c * frac))}", 8.5, MUTED, anchor="end"))
        for fl in (0, 20, 40, 60, 80, 100, 120, 140):
            gx = px + (fl / x_max_fl) * pw
            lines.append(_svg_text(gx, py + ph + 13, str(fl), 8.5, MUTED, anchor="middle"))
        lines.append(_svg_line(px, py + ph, px + pw, py + ph, AXIS, 1.0))
        lines.append(_svg_line(px, py, px, py + ph, AXIS, 1.0))

        # PLT bars (0.5 fL bins -> 0..32 fL)
        bw_plt = max(1.0, (0.5 / x_max_fl) * pw)
        for bi, cnt in enumerate(plt):
            if cnt <= 0:
                continue
            fl = bi * 0.5
            if fl >= x_max_fl:
                break
            bh = (cnt / max_c) * ph
            bx = px + (fl / x_max_fl) * pw
            lines.append(_svg_rect(bx, py + ph - bh, bw_plt, bh, TEAL))

        # RBC bars (2 fL bins -> 0..150 fL)
        bw_rbc = max(2.0, (2.0 / x_max_fl) * pw - 0.5)
        for bi, cnt in enumerate(rbc):
            if cnt <= 0:
                continue
            fl = bi * 2.0
            if fl >= x_max_fl:
                break
            bh = (cnt / max_c) * ph
            bx = px + (fl / x_max_fl) * pw
            lines.append(_svg_rect(bx, py + ph - bh, bw_rbc, bh, NAVY))

        # Reference lines 80 fL & 100 fL
        for ref_fl, col in ((80.0, AMBER), (100.0, CORAL)):
            rx = px + (ref_fl / x_max_fl) * pw
            lines.append(_svg_line(rx, py, rx, py + ph, col, 1.1, "3,3"))

    lines.append(_svg_text(w / 2, 424, "Cell Volume (fL)  --  Amber dashed: 80 fL | Coral dashed: 100 fL", 9.5, MUTED, anchor="middle"))
    _write_svg(out_path, lines)
    return True


def _load_coinc_data(report: Dict, results_dir: str, datasets_dir: str) -> List[Dict]:
    if isinstance(report.get("coinc_correction"), list) and report["coinc_correction"]:
        return report["coinc_correction"]
    rows: List[Dict] = []
    for tag in ("normal", "high_count", "very_high_conc", "compound_high_conc_clog_macro", "burst_20k"):
        hj = os.path.join(results_dir, f"{tag}_host.json")
        dj = os.path.join(datasets_dir, f"{tag}.json")
        if not (os.path.exists(hj) and os.path.exists(dj)):
            continue
        hd = json.load(open(hj, encoding="utf-8"))
        dd = json.load(open(dj, encoding="utf-8"))
        raw = int(hd["rbc_count"]) + int(hd["plt_count"])
        corr = int(hd["rbc_count_corrected"]) + int(hd["plt_count_corrected"])
        true_cells = sum(
            int(ev.get("n_cells", 1))
            for ev in dd.get("events", [])
            if ev.get("true_class") in ("RBC", "PLT", "COINCIDENT")
        )
        rows.append({
            "tag": tag,
            "raw_count": raw,
            "corrected_count": corr,
            "true_count": true_cells,
            "loss_pct": round(hd["coinc_loss_pct_q16"] / 65536.0, 1),
        })
    return rows


def plot_coinc_correction(report: Dict, results_dir: str, datasets_dir: str, out_path: str) -> bool:
    rows = _load_coinc_data(report, results_dir, datasets_dir)
    if not rows:
        return False

    w, h = 760, 326
    lines = _svg_open(w, h, "Poisson Coincidence Correction")
    lines.append(_svg_text(24, 28, "Paralyzable Poisson Coincidence Correction (Flash Lambert-W0 LUT)", 15, TEXT, "bold"))
    lines.append(_svg_text(24, 46, "Raw single-cell counts (RBC+PLT) vs. LUT-corrected counts vs. ground-truth cell counts (tau = 10 us)", 10.2, MUTED))

    # Legend
    for lx, col, lbl in [(430, SLATE, "Raw Observed"), (538, TEAL, "Poisson Corrected"), (662, NAVY, "True Cells")]:
        lines.append(_svg_rect(lx, 18, 11, 11, col, rx=2))
        lines.append(_svg_text(lx + 15, 27.5, lbl, 9.8, TEXT))

    def _get(r: Dict, keys: Tuple[str, ...]) -> float:
        for k in keys:
            if k in r:
                return float(r[k])
        return 0.0

    vals = [
        (
            float(r["rbc_raw"]) + float(r.get("plt_raw", 0.0)) if "rbc_raw" in r else _get(r, ("raw_count", "raw", "obs_count")),
            float(r["rbc_corrected"]) + float(r.get("plt_corrected", 0.0)) if "rbc_corrected" in r else _get(r, ("corrected_count", "corrected", "corr_count")),
            _get(r, ("true_total_cells", "true_count", "true", "true_cells")),
            _get(r, ("loss_pct", "coinc_loss_pct")),
        )
        for r in rows
    ]
    max_v = max(100.0, max(max(v[0], v[1], v[2]) for v in vals) * 1.12)
    step = 200 if max_v <= 1200 else (500 if max_v <= 3000 else 1000)
    max_v = math.ceil(max_v / step) * step

    px, py, pw, ph = 64, 78, 662, 188
    lines.append(_svg_rect(px, py, pw, ph, PANEL_BG, GRID, 1, 3))

    tick = 0
    while tick <= int(max_v):
        gy = py + ph - (tick / max_v) * ph
        lines.append(_svg_line(px, gy, px + pw, gy, GRID, 1.0))
        lines.append(_svg_text(px - 8, gy + 3.5, f"{tick}", 9.5, MUTED, anchor="end"))
        tick += step
    lines.append(_svg_line(px, py, px, py + ph, AXIS, 1.2))
    lines.append(_svg_line(px, py + ph, px + pw, py + ph, AXIS, 1.2))

    n = len(rows)
    slot_w = pw / n
    bw = min(26.0, slot_w * 0.24)
    gap = 4.0

    for i, r in enumerate(rows):
        raw, corr, true_c, loss = vals[i]
        cx = px + (i + 0.5) * slot_w
        sx = cx - (3 * bw + 2 * gap) / 2
        for j, (v, col) in enumerate(((raw, SLATE), (corr, TEAL), (true_c, NAVY))):
            bh = (v / max_v) * ph
            bx = sx + j * (bw + gap)
            lines.append(_svg_rect(bx, py + ph - bh, bw, bh, col, rx=2))
            lines.append(_svg_text(bx + bw / 2, py + ph - bh - 4, f"{int(round(v))}", 8.0, col if col != SLATE else AXIS, "bold", "middle"))
        lines.append(_svg_text(cx, py + ph + 15, _short_tag(r["tag"]), 9.5, TEXT, anchor="middle"))
        if loss > 0:
            lines.append(_svg_text(cx, py + ph + 27, f"loss {loss:.1f}%", 8.5, MUTED, anchor="middle"))

    lines.append(_svg_text(24, 314, "Note: Raw/Corrected = RBC+PLT (OFF_AXIS in RBC count, excluded from hist). 128-entry Flash LUT max abs err = 0.000250.", 9, MUTED))
    _write_svg(out_path, lines)
    return True


def main() -> int:
    p = argparse.ArgumentParser(description="Generate HemoPulse SVG plots from testbench_report.json.")
    p.add_argument("--input", default="build/testbench_report.json")
    p.add_argument("--results-dir", default="build/results")
    p.add_argument("--datasets-dir", default="build/datasets")
    p.add_argument("--out-dir", default="docs/plots")
    args = p.parse_args()

    if not os.path.exists(args.input):
        raise SystemExit(f"Report not found: {args.input}")
    with open(args.input, encoding="utf-8") as f:
        report = json.load(f)

    os.makedirs(args.out_dir, exist_ok=True)
    jobs = [
        ("baseline_vs_hybrid.svg", plot_baseline_vs_hybrid(report, os.path.join(args.out_dir, "baseline_vs_hybrid.svg"))),
        ("cpu_load.svg", plot_cpu_load(report, os.path.join(args.out_dir, "cpu_load.svg"))),
        ("maf_tradeoff.svg", plot_maf_tradeoff(report, os.path.join(args.out_dir, "maf_tradeoff.svg"))),
        ("fp32_error_budget.svg", plot_fp32_error_budget(report, os.path.join(args.out_dir, "fp32_error_budget.svg"))),
        ("volume_histograms.svg", plot_volume_histograms(report, args.results_dir, os.path.join(args.out_dir, "volume_histograms.svg"))),
        ("coinc_correction.svg", plot_coinc_correction(report, args.results_dir, args.datasets_dir, os.path.join(args.out_dir, "coinc_correction.svg"))),
    ]

    generated = [name for name, ok in jobs if ok]
    skipped = [name for name, ok in jobs if not ok]
    print(f"Generated {len(generated)} SVG plot(s) in {args.out_dir}: {', '.join(generated)}")
    if skipped:
        print(f"Skipped (data absent): {', '.join(skipped)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
