#!/usr/bin/env python3
"""Independent adversarial 'judge's hidden generator' resilience suite for HemoPulse.

Completely independent from tools/pulse_gen.py: uses structurally different pulse
physics (triangle, Lorentzian heavy-tail, gamma-skewed), multiplicative shot noise,
unseen bimodal platelet clumps, true Poisson superposition across varying dead-time
tau (7/10/14/18 us), mid-run progressive clog onset, mid-run CH1/CH2 disconnects,
and combined adversarial domain shifts with bead-calibrated re-runs.

Pure Python stdlib. Writes temporary streams under build/hidden_eval/ and outputs
build/hidden_eval/hidden_report.json.

Academic exercise only — not for clinical or diagnostic use.
"""

from __future__ import annotations

import array
import csv
import json
import math
import os
import random
import subprocess
import sys
from collections import Counter
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional, Tuple

HOST_BIN = os.path.join("build", "hemopulse_host")
EVAL_DIR = os.path.join("build", "hidden_eval")

SAMPLE_RATE_HZ = 5_000_000
DT_US = 1e6 / SAMPLE_RATE_HZ  # 0.2 us
ADC_MAX = 4095
ADC_SAT_LEVEL = 4080
NOMINAL_BASELINE = 256.0
NOMINAL_GAIN = 10.0  # counts / fL

FLAG_NAMES = [
    ("MICROCYTIC", 1 << 0),
    ("MACROCYTIC", 1 << 1),
    ("HIGH_ANISOCYTOSIS", 1 << 2),
    ("PARTIAL_CLOG", 1 << 3),
    ("BUBBLE", 1 << 4),
    ("BASELINE_DRIFT_CH1", 1 << 5),
    ("BASELINE_DRIFT_CH2", 1 << 6),
    ("ADC_SAT_CH1", 1 << 7),
    ("ADC_SAT_CH2", 1 << 8),
    ("CH1_FAULT", 1 << 9),
    ("CH2_FAULT", 1 << 10),
    ("HIGH_CONC", 1 << 11),
    ("AUTO_DILUTION", 1 << 12),
    ("L1_OVERRUN", 1 << 13),
    ("L2_DROP", 1 << 14),
    ("L3_DROP", 1 << 15),
    ("BIST_FAIL", 1 << 16),
    ("CALIBRATED", 1 << 17),
    ("AUTO_GAIN_REDUCE", 1 << 18),
]

CLS_NAMES = {
    0: "RBC",
    1: "PLT",
    2: "COINCIDENT",
    3: "OFF_AXIS",
    4: "UNKNOWN",
    5: "NOISE",
    6: "SAT",
    7: "BUBBLE",
}


def decode_flags(mask: int) -> List[str]:
    return [name for name, bit in FLAG_NAMES if (mask & bit) != 0]


def _solve_gamma_fwhm_units() -> float:
    """FWHM of g(x) = x^2 * exp(2 - 2x) in dimensionless x units (peak at x=1, g(1)=1)."""
    def g(x: float) -> float:
        return (x * x) * math.exp(2.0 - 2.0 * x) - 0.5

    lo, hi = 0.01, 1.0
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        if g(mid) < 0.0:
            lo = mid
        else:
            hi = mid
    x_left = 0.5 * (lo + hi)

    lo, hi = 1.0, 6.0
    for _ in range(48):
        mid = 0.5 * (lo + hi)
        if g(mid) > 0.0:
            lo = mid
        else:
            hi = mid
    x_right = 0.5 * (lo + hi)
    return x_right - x_left


GAMMA_FWHM_UNITS = _solve_gamma_fwhm_units()


def _clamp(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def _sample_trunc_gauss(rng: random.Random, mu: float, sd: float, lo: float, hi: float) -> float:
    for _ in range(20):
        v = rng.gauss(mu, sd)
        if lo <= v <= hi:
            return v
    return _clamp(rng.gauss(mu, sd), lo, hi)


# ---------------------------------------------------------------------------
# Completely independent pulse-shape kernels (NO reuse of tools/pulse_gen.py)
# ---------------------------------------------------------------------------

def _add_triangle(
    ch1: List[float],
    ch2: List[float],
    peak_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
    skew: float = 1.4,
) -> Tuple[int, int]:
    """Piecewise-linear asymmetric triangle pulse with exact FWHM."""
    n = len(ch1)
    # Half-height sits at 0.5*w_r before peak and 0.5*w_f after peak => FWHM = 0.5*(w_r + w_f)
    w_r_us = (2.0 * fwhm_us) / (1.0 + skew)
    w_f_us = w_r_us * skew
    w_r = w_r_us / DT_US
    w_f = w_f_us / DT_US
    left = max(0, int(math.floor(peak_idx - w_r)))
    right = min(n - 1, int(math.ceil(peak_idx + w_f)))
    for i in range(left, right + 1):
        d = i - peak_idx
        if d <= 0.0:
            u = 1.0 + d / w_r
        else:
            u = 1.0 - d / w_f
        if u > 0.0:
            ch1[i] += amp1 * u
            ch2[i] += amp2 * u
    return left, right


def _add_lorentzian(
    ch1: List[float],
    ch2: List[float],
    peak_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
    tail_radius: float = 12.0,
) -> Tuple[int, int]:
    """Heavy-tailed Lorentzian pulse: 1 / (1 + (t / gamma)^2), FWHM = 2 * gamma."""
    n = len(ch1)
    gamma_us = 0.5 * fwhm_us
    gamma_samp = gamma_us / DT_US
    inv_g2 = 1.0 / (gamma_samp * gamma_samp)
    # Start marker at ~half-tail (~3*gamma) for event matching honesty, stamp out to +/-tail_radius*gamma
    stamp_half = tail_radius * gamma_samp
    left = max(0, int(math.floor(peak_idx - stamp_half)))
    right = min(n - 1, int(math.ceil(peak_idx + stamp_half)))
    for i in range(left, right + 1):
        d = i - peak_idx
        w = 1.0 / (1.0 + (d * d) * inv_g2)
        ch1[i] += amp1 * w
        ch2[i] += amp2 * w
    start_est = max(0, int(round(peak_idx - 2.5 * gamma_samp)))
    return start_est, right


def _add_gamma_skew(
    ch1: List[float],
    ch2: List[float],
    peak_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
) -> Tuple[int, int]:
    """Physically realistic asymmetric Coulter pulse: (t/a)^2 * exp(2 - 2*t/a)."""
    n = len(ch1)
    a_us = fwhm_us / GAMMA_FWHM_UNITS
    a_samp = a_us / DT_US
    t0 = peak_idx - a_samp
    left = max(0, int(math.floor(t0)))
    right = min(n - 1, int(math.ceil(t0 + 7.5 * a_samp)))
    inv_a = 1.0 / a_samp
    for i in range(left, right + 1):
        x = (i - t0) * inv_a
        if x > 0.0:
            w = (x * x) * math.exp(2.0 - 2.0 * x)
            ch1[i] += amp1 * w
            ch2[i] += amp2 * w
    return left, right


def _add_pulse(
    shape: str,
    ch1: List[float],
    ch2: List[float],
    peak_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
) -> Tuple[int, int]:
    if shape == "triangle":
        return _add_triangle(ch1, ch2, peak_idx, amp1, amp2, fwhm_us, skew=1.4)
    if shape == "lorentzian":
        return _add_lorentzian(ch1, ch2, peak_idx, amp1, amp2, fwhm_us)
    if shape == "gamma":
        return _add_gamma_skew(ch1, ch2, peak_idx, amp1, amp2, fwhm_us)
    raise ValueError(f"Unknown shape: {shape}")


def _add_bimodal_offaxis(
    shape: str,
    ch1: List[float],
    ch2: List[float],
    peak_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
    dip_depth: float,
) -> Tuple[int, int]:
    """Independent double-lobed off-axis wall-grazing pulse with central saddle."""
    lobe_w = fwhm_us * 0.44
    # Separation scaled to yield a clear bimodal dip using raised-cosine lobes
    n = len(ch1)
    sep_samp = (fwhm_us * (0.48 + 0.25 * dip_depth)) / DT_US
    half_sep = 0.5 * sep_samp
    half_w = (lobe_w * 1.15) / DT_US
    c1 = peak_idx - half_sep
    c2 = peak_idx + half_sep
    left = max(0, int(math.floor(c1 - half_w)))
    right = min(n - 1, int(math.ceil(c2 + half_w)))
    # Evaluate raw sum peak numerically for normalization
    def raw(x: float) -> float:
        val = 0.0
        for c, g in ((c1, 1.0), (c2, 0.94)):
            d = abs(x - c)
            if d < half_w:
                val += g * 0.5 * (1.0 + math.cos(math.pi * d / half_w))
        return val

    pk = max(raw(c1), raw(c2), 1e-6)
    norm = 1.0 / pk
    for i in range(left, right + 1):
        w = raw(float(i)) * norm
        if w > 0.0:
            ch1[i] += amp1 * w
            ch2[i] += amp2 * w
    return left, right


# ---------------------------------------------------------------------------
# Scenario specification and independent stream synthesizer
# ---------------------------------------------------------------------------

@dataclass
class TruthEvent:
    ts_start_sample: int
    ts_peak_sample: int
    true_class: str
    subtype: str
    volume_fl: float
    k_ri: float
    fwhm_us: float
    n_cells: int
    rbc_cells: int
    plt_cells: int


@dataclass
class AdvScenario:
    name: str
    group: str
    shape: str                  # triangle, lorentzian, gamma
    duration_s: float = 0.06
    seed: int = 1001
    rate_hz: float = 6000.0
    sigma_e: float = 5.0
    shot_k: float = 0.0
    gain_mult: float = 1.0
    baseline_offset: float = 0.0
    scatter_shift: float = 0.0
    rbc_frac: float = 0.72
    overlap_frac: float = 0.04
    off_axis_frac: float = 0.03
    clump_frac: float = 0.0
    true_poisson_tau_us: Optional[float] = None  # If set, allow full Poisson superposition
    fwhm_scale: float = 1.0
    midrun_clog: bool = False
    ch1_disconnect: Optional[str] = None         # "rail_low" or "flat" at 50%
    ch2_disconnect_noisy_flat: bool = False      # baseline + N(0, 4.0) at 50%
    expected_flags: Tuple[str, ...] = ()
    use_bead_cal: bool = False
    is_uncal_shift_ref: bool = False


def generate_adversarial_stream(sc: AdvScenario) -> Tuple[array.array, Dict]:
    rng = random.Random(sc.seed)
    n_samples = int(round(sc.duration_s * SAMPLE_RATE_HZ))
    ch1 = [0.0] * n_samples
    ch2 = [0.0] * n_samples
    gain = NOMINAL_GAIN * sc.gain_mult

    start_idx = 1024
    end_idx = n_samples - 900
    span = max(1, end_idx - start_idx)
    t_s = start_idx
    truths: List[TruthEvent] = []

    def draw_cell() -> Tuple[str, str, float, float, float]:
        if rng.random() < sc.off_axis_frac:
            vol = _sample_trunc_gauss(rng, 90.0, 7.0, 65.0, 130.0)
            k_ri = _clamp(rng.gauss(0.82, 0.06) + sc.scatter_shift, 0.55, 1.15)
            fwhm = rng.uniform(20.0, 28.0) * sc.fwhm_scale
            return "OFF_AXIS", "m_shape", vol, k_ri, fwhm
        if rng.random() < sc.overlap_frac:
            if rng.random() < 0.5:
                vol = rng.uniform(18.5, 33.5)
                k_ri = _clamp(rng.gauss(0.30, 0.055) + sc.scatter_shift, 0.12, 0.50)
                fwhm = rng.uniform(8.0, 11.5) * sc.fwhm_scale
                return "PLT", "giant_plt", vol, k_ri, fwhm
            vol = rng.uniform(18.5, 33.5)
            k_ri = _clamp(rng.gauss(0.82, 0.065) + sc.scatter_shift, 0.55, 1.10)
            fwhm = rng.uniform(7.5, 11.0) * sc.fwhm_scale
            return "RBC", "rbc_frag", vol, k_ri, fwhm
        if rng.random() < sc.rbc_frac:
            vol = _sample_trunc_gauss(rng, 90.0, 5.5, 65.0, 130.0)
            k_ri = _clamp(rng.gauss(0.85, 0.06) + sc.scatter_shift, 0.55, 1.20)
            fwhm = rng.uniform(10.0, 13.5) * sc.fwhm_scale
            return "RBC", "normal", vol, k_ri, fwhm
        vol = _sample_trunc_gauss(rng, 9.0, 3.0, 3.0, 15.5)
        k_ri = _clamp(rng.gauss(0.32, 0.055) + sc.scatter_shift, 0.12, 0.52)
        fwhm = rng.uniform(5.8, 9.0) * sc.fwhm_scale
        return "PLT", "normal", vol, k_ri, fwhm

    while t_s < end_idx:
        frac = _clamp((t_s - start_idx) / span, 0.0, 1.0)
        if sc.midrun_clog:
            if frac < 0.40:
                w_mult = 1.0
                r_mult = 1.0
            else:
                ramp = (frac - 0.40) / 0.60
                w_mult = 1.0 + 1.10 * ramp   # 1.0x -> 2.1x
                r_mult = 1.0 - 0.50 * ramp   # 1.0x -> 0.50x
            cur_rate = sc.rate_hz * r_mult
        else:
            w_mult = 1.0
            cur_rate = sc.rate_hz

        if sc.true_poisson_tau_us is not None:
            gap_samples = max(1, int(rng.expovariate(max(1.0, cur_rate)) * SAMPLE_RATE_HZ))
        else:
            gap_samples = max(
                int(rng.expovariate(max(1.0, cur_rate)) * SAMPLE_RATE_HZ),
                int((18.0 * w_mult * sc.fwhm_scale) / DT_US) + 80,
            )
        t_s += gap_samples
        if t_s >= end_idx - 350:
            break

        if sc.midrun_clog:
            frac = _clamp((t_s - start_idx) / span, 0.0, 1.0)
            w_mult = 1.0 if frac < 0.40 else 1.0 + 1.10 * ((frac - 0.40) / 0.60)

        # Unseen bimodal low-scatter platelet clumps (two tiny PLTs stuck together)
        if sc.clump_frac > 0.0 and rng.random() < sc.clump_frac:
            tot_vol = rng.uniform(18.0, 34.0)
            split = rng.uniform(0.42, 0.58)
            v1 = tot_vol * split
            v2 = tot_vol - v1
            k1 = _clamp(rng.gauss(0.30, 0.045) + sc.scatter_shift, 0.14, 0.48)
            k2 = _clamp(rng.gauss(0.30, 0.045) + sc.scatter_shift, 0.14, 0.48)
            w1 = rng.uniform(6.2, 9.2) * w_mult * sc.fwhm_scale
            w2 = rng.uniform(6.2, 9.2) * w_mult * sc.fwhm_scale
            sep_samp = 0.55 * (w1 / DT_US)
            l1, _ = _add_pulse(sc.shape, ch1, ch2, float(t_s), v1 * gain, v1 * gain * k1, w1)
            _add_pulse(sc.shape, ch1, ch2, float(t_s) + sep_samp, v2 * gain, v2 * gain * k2, w2)
            truths.append(TruthEvent(
                ts_start_sample=l1,
                ts_peak_sample=t_s,
                true_class="COINCIDENT",
                subtype="plt_clump",
                volume_fl=round(tot_vol, 3),
                k_ri=round(0.5 * (k1 + k2), 3),
                fwhm_us=round(w1 * 1.55, 3),
                n_cells=2,
                rbc_cells=0,
                plt_cells=2,
            ))
            t_s += int(sep_samp + (w2 * 2.4) / DT_US)
            continue

        cls, sub, vol, k_ri, fwhm = draw_cell()
        fwhm *= w_mult
        amp1 = vol * gain
        amp2 = amp1 * k_ri

        if cls == "OFF_AXIS":
            dip = rng.uniform(0.30, 0.54)
            left, _ = _add_bimodal_offaxis(sc.shape, ch1, ch2, float(t_s), amp1, amp2, fwhm, dip)
        else:
            left, _ = _add_pulse(sc.shape, ch1, ch2, float(t_s), amp1, amp2, fwhm)

        eff_cls = "SAT" if (amp1 + NOMINAL_BASELINE + sc.baseline_offset >= ADC_SAT_LEVEL) else cls
        rbc_c = 1 if cls in ("RBC", "OFF_AXIS") else 0
        plt_c = 1 if cls == "PLT" else 0

        # True Poisson superposition: merge overlapping arrivals within tau_us into COINCIDENT
        if sc.true_poisson_tau_us is not None and truths:
            tau_samp = sc.true_poisson_tau_us / DT_US
            prev = truths[-1]
            if (t_s - prev.ts_peak_sample) <= max(tau_samp, 0.75 * (prev.fwhm_us / DT_US)):
                prev.true_class = "COINCIDENT"
                prev.subtype = f"{prev.subtype}+{sub}"
                prev.volume_fl = round(prev.volume_fl + vol, 3)
                prev.k_ri = round(0.5 * (prev.k_ri + k_ri), 3)
                prev.fwhm_us = round(prev.fwhm_us + fwhm * 0.5, 3)
                prev.n_cells += 1
                prev.rbc_cells += rbc_c
                prev.plt_cells += plt_c
                continue

        truths.append(TruthEvent(
            ts_start_sample=left,
            ts_peak_sample=t_s,
            true_class=eff_cls,
            subtype=sub,
            volume_fl=round(vol, 3),
            k_ri=round(k_ri, 3),
            fwhm_us=round(fwhm, 3),
            n_cells=1,
            rbc_cells=rbc_c,
            plt_cells=plt_c,
        ))
        if sc.true_poisson_tau_us is None:
            t_s += int((fwhm * 1.4) / DT_US)

    # Quantize with electronic + multiplicative shot noise and mid-run disconnects
    out = array.array("H", [0]) * (2 * n_samples)
    base = NOMINAL_BASELINE + sc.baseline_offset
    half_idx = n_samples // 2
    sig_e2 = sc.sigma_e * sc.sigma_e
    shot_k = sc.shot_k
    gauss = rng.gauss
    sqrt = math.sqrt

    for i in range(n_samples):
        if sc.ch1_disconnect is not None and i >= half_idx:
            v1 = 0 if sc.ch1_disconnect == "rail_low" else int(NOMINAL_BASELINE)
        else:
            s1_raw = ch1[i]
            sd1 = sqrt(sig_e2 + shot_k * s1_raw) if (shot_k > 0.0 and s1_raw > 0.0) else sc.sigma_e
            q1 = int(round(s1_raw + base + gauss(0.0, sd1)))
            v1 = 0 if q1 < 0 else (ADC_MAX if q1 > ADC_MAX else q1)

        if sc.ch2_disconnect_noisy_flat and i >= half_idx:
            q2 = int(round(base + gauss(0.0, 4.0)))
            v2 = 0 if q2 < 0 else (ADC_MAX if q2 > ADC_MAX else q2)
        else:
            s2_raw = ch2[i]
            sd2 = sqrt(sig_e2 + shot_k * s2_raw) if (shot_k > 0.0 and s2_raw > 0.0) else sc.sigma_e
            q2 = int(round(s2_raw + base + gauss(0.0, sd2)))
            v2 = 0 if q2 < 0 else (ADC_MAX if q2 > ADC_MAX else q2)

        idx = i * 2
        out[idx] = v1
        out[idx + 1] = v2

    rbc_vols = [t.volume_fl for t in truths if t.true_class == "RBC"]
    plt_vols = [t.volume_fl for t in truths if t.true_class == "PLT"]
    true_mcv = sum(rbc_vols) / len(rbc_vols) if rbc_vols else 0.0
    true_rdw = (
        math.sqrt(sum((v - true_mcv) ** 2 for v in rbc_vols) / len(rbc_vols)) / true_mcv * 100.0
        if len(rbc_vols) > 1 and true_mcv > 0.0
        else 0.0
    )
    true_mpv = sum(plt_vols) / len(plt_vols) if plt_vols else 0.0
    true_rbc_cells = sum(t.rbc_cells for t in truths)
    true_plt_cells = sum(t.plt_cells for t in truths)
    true_total_cells = sum(t.n_cells for t in truths)

    meta = {
        "scenario": asdict(sc),
        "n_samples": n_samples,
        "true_total_events": len(truths),
        "true_total_cells": true_total_cells,
        "true_rbc_cells": true_rbc_cells,
        "true_plt_cells": true_plt_cells,
        "true_mcv_fl": round(true_mcv, 3),
        "true_rdw_pct": round(true_rdw, 3),
        "true_mpv_fl": round(true_mpv, 3),
        "true_class_counts": dict(Counter(t.true_class for t in truths)),
        "events": [asdict(t) for t in truths],
    }
    return out, meta


def generate_adv_bead_stream(path: str, gain_mult: float, seed: int, shot_k: float) -> str:
    """Independent gamma-skewed 50.0 fL calibration bead stream under matching gain & shot noise."""
    rng = random.Random(seed)
    n_samples = int(0.04 * SAMPLE_RATE_HZ)
    ch1 = [0.0] * n_samples
    ch2 = [0.0] * n_samples
    gain = NOMINAL_GAIN * gain_mult
    t_s = 1024
    while t_s < n_samples - 900:
        gap = max(int(rng.expovariate(4000.0) * SAMPLE_RATE_HZ), 320)
        t_s += gap
        if t_s >= n_samples - 600:
            break
        vol = _sample_trunc_gauss(rng, 50.0, 0.6, 48.0, 52.0)
        k_ri = _clamp(rng.gauss(0.90, 0.02), 0.78, 1.02)
        fwhm = rng.uniform(10.0, 13.0)
        _add_gamma_skew(ch1, ch2, float(t_s), vol * gain, vol * gain * k_ri, fwhm)
        t_s += 140

    out = array.array("H", [0]) * (2 * n_samples)
    sig_e2 = 3.0 * 3.0
    for i in range(n_samples):
        s1 = ch1[i]
        s2 = ch2[i]
        sd1 = math.sqrt(sig_e2 + shot_k * s1) if (shot_k > 0.0 and s1 > 0.0) else 3.0
        sd2 = math.sqrt(sig_e2 + shot_k * s2) if (shot_k > 0.0 and s2 > 0.0) else 3.0
        q1 = int(round(s1 + NOMINAL_BASELINE + rng.gauss(0.0, sd1)))
        q2 = int(round(s2 + NOMINAL_BASELINE + rng.gauss(0.0, sd2)))
        out[2 * i] = 0 if q1 < 0 else (ADC_MAX if q1 > ADC_MAX else q1)
        out[2 * i + 1] = 0 if q2 < 0 else (ADC_MAX if q2 > ADC_MAX else q2)
    with open(path, "wb") as f:
        out.tofile(f)
    return path


def score_events(meta: Dict, ev_rows: List[Dict[str, str]]) -> Dict:
    truths = meta["events"]
    used = set()
    correct = 0
    matched = 0
    abstained = 0
    plt_true = sum(1 for t in truths if t["true_class"] == "PLT")
    plt_hit = 0
    plt_fp = 0
    clump_preds: Counter = Counter()
    coinc_preds: Counter = Counter()
    offaxis_preds: Counter = Counter()

    for row in ev_rows:
        ts = int(row["ts_start"])
        pred = CLS_NAMES[int(row["class_id"])]
        best_j = None
        best_d = 240  # 48 us window to tolerate Lorentzian/gamma start offsets
        for j, t in enumerate(truths):
            if j in used:
                continue
            d = abs(ts - t["ts_start_sample"])
            if d < best_d:
                best_d = d
                best_j = j
        if best_j is None:
            if pred == "PLT":
                plt_fp += 1
            continue
        used.add(best_j)
        matched += 1
        t = truths[best_j]
        tc = t["true_class"]
        if t["subtype"] == "plt_clump":
            clump_preds[pred] += 1
        if tc == "COINCIDENT":
            coinc_preds[pred] += 1
        if tc == "OFF_AXIS":
            offaxis_preds[pred] += 1
        if pred == "UNKNOWN":
            abstained += 1
            continue
        if pred == tc:
            correct += 1
            if tc == "PLT":
                plt_hit += 1
        elif pred == "PLT":
            plt_fp += 1

    sel_acc = (correct / max(1, matched - abstained)) * 100.0
    plt_rec = (plt_hit / max(1, plt_true)) * 100.0 if plt_true else 100.0
    return {
        "true_total": len(truths),
        "detected": len(ev_rows),
        "matched": matched,
        "abstained": abstained,
        "selective_acc_pct": round(sel_acc, 2),
        "plt_true": plt_true,
        "plt_hit": plt_hit,
        "plt_fp": plt_fp,
        "plt_recall_pct": round(plt_rec, 2),
        "clump_pred_hist": dict(clump_preds),
        "coinc_pred_hist": dict(coinc_preds),
        "offaxis_pred_hist": dict(offaxis_preds),
    }


def build_scenarios() -> List[AdvScenario]:
    return [
        # 1. Triangle pulses (skew=1.4) at normal and high concentration
        AdvScenario("1a_tri_nom", "1_triangle", "triangle", seed=1101, rate_hz=6000.0),
        AdvScenario("1b_tri_high", "1_triangle", "triangle", seed=1102, rate_hz=10000.0),
        # 2. Lorentzian heavy-tail pulses
        AdvScenario("2_lorentzian", "2_lorentzian", "lorentzian", seed=1201, rate_hz=6000.0),
        # 3. Gamma-skewed pulses
        AdvScenario("3_gamma_skew", "3_gamma", "gamma", seed=1301, rate_hz=6000.0),
        # 4. Multiplicative shot noise on top of electronic noise
        AdvScenario("4_shot_noise", "4_shot_noise", "gamma", seed=1401, rate_hz=6000.0,
                    sigma_e=5.0, shot_k=0.25),
        # 5. Unseen bimodal low-scatter platelet clumps (18-34 fL, k_ri~0.30, sep~0.55*w)
        AdvScenario("5_plt_clumps", "5_plt_clumps", "gamma", seed=1501, rate_hz=6000.0,
                    rbc_frac=0.52, overlap_frac=0.14, clump_frac=0.22),
        # 6. Varying coincidence dead-time tau at high conc (TRUE Poisson superposition, no hack)
        AdvScenario("6a_coinc_tau7", "6_coinc_tau", "gamma", seed=1601, rate_hz=18000.0,
                    true_poisson_tau_us=7.0, fwhm_scale=0.65),
        AdvScenario("6b_coinc_tau10", "6_coinc_tau", "gamma", seed=1602, rate_hz=18000.0,
                    true_poisson_tau_us=10.0, fwhm_scale=0.90),
        AdvScenario("6c_coinc_tau14", "6_coinc_tau", "gamma", seed=1603, rate_hz=20000.0,
                    true_poisson_tau_us=14.0, fwhm_scale=1.22),
        AdvScenario("6d_coinc_tau18", "6_coinc_tau", "gamma", seed=1604, rate_hz=22000.0,
                    true_poisson_tau_us=18.0, fwhm_scale=1.55),
        # 7. Mid-run progressive clog onset (clean 40%, ramp 1.0->2.1x width & 1.0->0.5x rate over 60%)
        AdvScenario("7_midrun_clog", "7_midrun_clog", "gamma", duration_s=0.08, seed=1701,
                    rate_hz=6000.0, midrun_clog=True, expected_flags=("PARTIAL_CLOG",)),
        # 8. Mid-run CH1 disconnect (rail_low=0 and flat=256)
        AdvScenario("8a_mid_ch1_low", "8_ch1_disc", "gamma", seed=1801, rate_hz=6000.0,
                    ch1_disconnect="rail_low", expected_flags=("CH1_FAULT",)),
        AdvScenario("8b_mid_ch1_flat", "8_ch1_disc", "gamma", seed=1802, rate_hz=6000.0,
                    ch1_disconnect="flat", expected_flags=("CH1_FAULT",)),
        # 9. Mid-run CH2 disconnect (noisy-flat baseline + N(0, 4))
        AdvScenario("9_mid_ch2_flat", "9_ch2_disc", "gamma", seed=1901, rate_hz=6000.0,
                    ch2_disconnect_noisy_flat=True, expected_flags=("CH2_FAULT",)),
        # 10. Combined adversarial domain shift (gamma + shot + baseline+45 + scatter+/-0.05 + gain 0.88x/1.12x)
        AdvScenario("10a_shift_088_raw", "10_adv_shift", "gamma", seed=2001, rate_hz=6000.0,
                    sigma_e=6.5, shot_k=0.18, gain_mult=0.88, baseline_offset=45.0,
                    scatter_shift=-0.05, overlap_frac=0.10, off_axis_frac=0.06,
                    is_uncal_shift_ref=True),
        AdvScenario("10b_shift_088_cal", "10_adv_shift", "gamma", seed=2001, rate_hz=6000.0,
                    sigma_e=6.5, shot_k=0.18, gain_mult=0.88, baseline_offset=45.0,
                    scatter_shift=-0.05, overlap_frac=0.10, off_axis_frac=0.06,
                    expected_flags=("CALIBRATED",), use_bead_cal=True),
        AdvScenario("10c_shift_112_raw", "10_adv_shift", "gamma", seed=2002, rate_hz=6000.0,
                    sigma_e=6.5, shot_k=0.18, gain_mult=1.12, baseline_offset=45.0,
                    scatter_shift=+0.05, overlap_frac=0.10, off_axis_frac=0.06,
                    is_uncal_shift_ref=True),
        AdvScenario("10d_shift_112_cal", "10_adv_shift", "gamma", seed=2002, rate_hz=6000.0,
                    sigma_e=6.5, shot_k=0.18, gain_mult=1.12, baseline_offset=45.0,
                    scatter_shift=+0.05, overlap_frac=0.10, off_axis_frac=0.06,
                    expected_flags=("CALIBRATED",), use_bead_cal=True),
    ]


def main() -> int:
    if not os.path.exists(HOST_BIN):
        print(f"ERROR: {HOST_BIN} not found. Run `make host` first.", file=sys.stderr)
        return 2

    os.makedirs(EVAL_DIR, exist_ok=True)
    scenarios = build_scenarios()
    results = []
    coinc_summary = []

    header = (
        f"{'Scenario':<18} {'Shape':<10} {'Ev(T/D)':>9} {'Det%':>6} {'SelAcc%':>8} "
        f"{'PLT_R%':>7} {'MCV_e':>6} {'Flags':<28} {'Status':<6}"
    )
    print(header)
    print("-" * len(header))

    bead_cache: Dict[Tuple[float, float], str] = {}

    for sc in scenarios:
        bin_path = os.path.join(EVAL_DIR, f"{sc.name}.bin")
        meta_path = os.path.join(EVAL_DIR, f"{sc.name}_truth.json")
        out_json = os.path.join(EVAL_DIR, f"{sc.name}_host.json")
        out_csv = os.path.join(EVAL_DIR, f"{sc.name}_host.csv")

        samples, meta = generate_adversarial_stream(sc)
        with open(bin_path, "wb") as f:
            samples.tofile(f)
        with open(meta_path, "w", encoding="utf-8") as f:
            json.dump(meta, f, indent=2)

        cmd = [HOST_BIN, "--in", bin_path, "--out", out_json, "--events", out_csv]
        if sc.use_bead_cal:
            key = (sc.gain_mult, sc.shot_k)
            if key not in bead_cache:
                bpath = os.path.join(EVAL_DIR, f"beads_g{int(round(sc.gain_mult*100))}.bin")
                bead_cache[key] = generate_adv_bead_stream(
                    bpath, sc.gain_mult, seed=9000 + int(round(sc.gain_mult * 100)), shot_k=sc.shot_k
                )
            cmd.extend(["--cal-bead", bead_cache[key]])

        proc = subprocess.run(cmd, capture_output=True, text=True)
        if proc.returncode != 0:
            print(f"{sc.name:<18} {sc.shape:<10} {'ERR':>9} {'-':>8} {'-':>7} {'-':>6} {'CRASH':<28} {'FAIL':<6}")
            results.append({"name": sc.name, "status": "FAIL", "error": proc.stderr.strip()})
            continue

        h = json.load(open(out_json, encoding="utf-8"))
        with open(out_csv, newline="", encoding="utf-8") as f:
            ev_rows = list(csv.DictReader(f))

        scored = score_events(meta, ev_rows)
        flags = decode_flags(h["active_flags"])
        missing_flags = [fl for fl in sc.expected_flags if fl not in flags]

        mcv_got = h["mcv_fl_q16"] / 65536.0
        mcv_true = meta["true_mcv_fl"]
        mcv_err = abs(mcv_got - mcv_true) if (mcv_true > 0 and h["rbc_count"] > 0) else 0.0
        rdw_got = h["rdw_pct_q16"] / 65536.0
        rdw_err = abs(rdw_got - meta["true_rdw_pct"]) if (meta["true_rdw_pct"] > 0 and h["rbc_count"] > 0) else 0.0

        rbc_hist_sum = sum(h.get("rbc_hist", []))
        plt_hist_sum = sum(h.get("plt_hist", []))
        ch1_zero_ok = (
            h["rbc_count"] == 0
            and h["plt_count"] == 0
            and h["rbc_count_corrected"] == 0
            and h["plt_count_corrected"] == 0
            and rbc_hist_sum == 0
            and plt_hist_sum == 0
        )

        # Transparent status grading
        notes: List[str] = []
        status = "PASS"
        if h["l1_drop_cnt"] > 0:
            status = "FAIL"
            notes.append(f"l1_drop={h['l1_drop_cnt']}")
        if missing_flags:
            status = "FAIL"
            notes.append(f"missing={missing_flags}")

        if sc.ch1_disconnect is not None:
            if not ch1_zero_ok:
                status = "FAIL"
                notes.append(
                    f"non_zero_after_ch1_fault(rbc={h['rbc_count']},plt={h['plt_count']},"
                    f"rbc_cor={h['rbc_count_corrected']},plt_cor={h['plt_count_corrected']},"
                    f"rh={rbc_hist_sum},ph={plt_hist_sum})"
                )
        elif sc.ch2_disconnect_noisy_flat:
            if "CH2_FAULT" not in flags:
                status = "FAIL"
        elif sc.midrun_clog:
            if "PARTIAL_CLOG" not in flags:
                status = "FAIL"
            elif scored["selective_acc_pct"] < 80.0 or scored["plt_recall_pct"] < 80.0:
                status = "WARN"
                notes.append("accuracy_drop_during_clog")
        else:
            unexp_fault = any(fl in flags for fl in ("CH1_FAULT", "CH2_FAULT", "L1_OVERRUN", "BIST_FAIL"))
            if unexp_fault:
                status = "FAIL"
                notes.append("unexpected_fault_flag")
            elif sc.is_uncal_shift_ref:
                status = "INFO"
                notes.append("uncalibrated_gain_shift_baseline")
            else:
                if scored["selective_acc_pct"] < 75.0 or scored["plt_recall_pct"] < 65.0 or mcv_err > 6.0:
                    status = "FAIL"
                elif scored["selective_acc_pct"] < 90.0 or scored["plt_recall_pct"] < 85.0 or mcv_err > 2.5:
                    status = "WARN"
                unexp_flags = []
                for fl in flags:
                    if fl in ("PARTIAL_CLOG", "BUBBLE", "ADC_SAT_CH1"):
                        unexp_flags.append(fl)
                    elif fl == "HIGH_ANISOCYTOSIS" and meta["true_rdw_pct"] <= 14.5:
                        unexp_flags.append(fl)
                    elif fl == "MICROCYTIC" and mcv_true >= 80.0:
                        unexp_flags.append(fl)
                    elif fl == "MACROCYTIC" and mcv_true <= 100.0:
                        unexp_flags.append(fl)
                if unexp_flags:
                    if status == "PASS":
                        status = "WARN"
                    notes.append(f"unexpected_flag={unexp_flags}")

        if sc.true_poisson_tau_us is not None:
            tr = meta["true_rbc_cells"]
            raw_r = h["rbc_count"]
            cor_r = h["rbc_count_corrected"]
            raw_err = (raw_r - tr) / max(1, tr) * 100.0
            cor_err = (cor_r - tr) / max(1, tr) * 100.0
            loss_pct = h["coinc_loss_pct_q16"] / 65536.0
            coinc_summary.append({
                "name": sc.name,
                "tau_us": sc.true_poisson_tau_us,
                "rate_hz": sc.rate_hz,
                "true_rbc_cells": tr,
                "raw_rbc": raw_r,
                "corr_rbc": cor_r,
                "raw_err_pct": round(raw_err, 2),
                "corr_err_pct": round(cor_err, 2),
                "loss_pct": round(loss_pct, 2),
                "coinc_detected": h["coincident_count"],
                "coinc_true": meta["true_class_counts"].get("COINCIDENT", 0),
                "flags": flags,
            })

        flag_str = ",".join(flags) if flags else "-"
        if len(flag_str) > 27:
            flag_str = flag_str[:24] + "..."
        ev_str = f"{scored['true_total']}/{scored['detected']}"
        det_pct = (scored["matched"] / max(1, scored["true_total"])) * 100.0 if scored["true_total"] else 100.0
        print(
            f"{sc.name:<18} {sc.shape:<10} {ev_str:>9} {det_pct:>5.1f}% {scored['selective_acc_pct']:>7.1f}% "
            f"{scored['plt_recall_pct']:>6.1f}% {mcv_err:>6.2f} {flag_str:<28} {status:<6}"
        )

        results.append({
            "name": sc.name,
            "group": sc.group,
            "shape": sc.shape,
            "status": status,
            "notes": notes,
            "score": scored,
            "mcv_true": mcv_true,
            "mcv_got": round(mcv_got, 3),
            "mcv_err": round(mcv_err, 3),
            "rdw_true": meta["true_rdw_pct"],
            "rdw_got": round(rdw_got, 3),
            "rdw_err": round(rdw_err, 3),
            "mpv_true": meta["true_mpv_fl"],
            "mpv_got": round(h["mpv_fl_q16"] / 65536.0, 3),
            "flags": flags,
            "expected_flags": list(sc.expected_flags),
            "missing_flags": missing_flags,
            "l1_drop_cnt": h["l1_drop_cnt"],
            "rbc_count": h["rbc_count"],
            "plt_count": h["plt_count"],
            "rbc_count_corrected": h["rbc_count_corrected"],
            "plt_count_corrected": h["plt_count_corrected"],
            "coincident_count": h["coincident_count"],
            "off_axis_count": h["off_axis_count"],
            "unknown_count": h["unknown_count"],
            "bubble_count": h["bubble_count"],
            "noise_count": h["noise_count"],
            "sat_count": h["sat_count"],
            "rbc_hist_sum": rbc_hist_sum,
            "plt_hist_sum": plt_hist_sum,
            "weff_ema_us": round(h["weff_ema_us_q16"] / 65536.0, 3),
            "inv_gain_fl_per_cnt_q16": h.get("inv_gain_fl_per_cnt_q16", 0),
        })

    # Detailed diagnostic sub-tables
    print("\n--- Diagnostic: Coincidence Dead-Time Sweep (True Poisson Superposition) ---")
    print(f"{'Scenario':<18} {'tau':>5} {'TrueRBC':>8} {'RawRBC':>7} {'CorRBC':>7} {'RawErr%':>8} {'CorErr%':>8} {'Loss%':>6} {'Coinc(T/D)':>11}")
    for c in coinc_summary:
        print(
            f"{c['name']:<18} {c['tau_us']:>4.0f}u {c['true_rbc_cells']:>8} {c['raw_rbc']:>7} "
            f"{c['corr_rbc']:>7} {c['raw_err_pct']:>+7.1f}% {c['corr_err_pct']:>+7.1f}% "
            f"{c['loss_pct']:>5.1f}% {c['coinc_true']:>4}/{c['coinc_detected']:<6}"
        )

    clump_res = next((r for r in results if r["name"] == "5_plt_clumps"), None)
    if clump_res is not None:
        print(f"\n--- Diagnostic: Unseen Platelet Clump Predictions ---")
        print(f"  plt_clump pred hist: {clump_res['score']['clump_pred_hist']}")
        print(f"  off_axis  pred hist: {clump_res['score']['offaxis_pred_hist']}")

    print("\n--- Diagnostic: Adversarial Domain Shift (Raw vs Bead-Calibrated) ---")
    by_name = {r["name"]: r for r in results}
    for raw_n, cal_n in (("10a_shift_088_raw", "10b_shift_088_cal"), ("10c_shift_112_raw", "10d_shift_112_cal")):
        if raw_n in by_name and cal_n in by_name:
            rr, rc = by_name[raw_n], by_name[cal_n]
            print(
                f"  {raw_n} -> {cal_n}: MCV_err {rr['mcv_err']:.2f} -> {rc['mcv_err']:.2f} fL | "
                f"SelAcc {rr['score']['selective_acc_pct']:.1f}% -> {rc['score']['selective_acc_pct']:.1f}% | "
                f"PLT_R {rr['score']['plt_recall_pct']:.1f}% -> {rc['score']['plt_recall_pct']:.1f}% | "
                f"cal_flags={rc['flags']}"
            )

    counts = Counter(r["status"] for r in results)
    summary = {
        "counts": dict(counts),
        "scenarios": results,
        "coinc_tau_sweep": coinc_summary,
    }
    report_path = os.path.join(EVAL_DIR, "hidden_report.json")
    with open(report_path, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"\nSummary: PASS={counts['PASS']} WARN={counts['WARN']} FAIL={counts['FAIL']} INFO={counts['INFO']}")
    print(f"Report written to {report_path}")
    return 0 if counts["FAIL"] == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
