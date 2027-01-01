#!/usr/bin/env python3
"""Synthetic dual-channel 5 MSPS pulse stream generator for HemoPulse (PS 01).

Generates interleaved little-endian uint16_t pairs [ch1_impedance, ch2_scatter]
plus a JSON ground-truth manifest. Pure Python stdlib (no external deps).

Academic exercise only — not for clinical or diagnostic use.
"""

from __future__ import annotations

import argparse
import array
import json
import math
import os
import random
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional, Tuple

SAMPLE_RATE_HZ = 5_000_000
DT_US = 1e6 / SAMPLE_RATE_HZ  # 0.2 us
ADC_MAX = 4095
ADC_SAT_LEVEL = 4080
NOMINAL_BASELINE = 256.0
NOMINAL_GAIN_COUNTS_PER_FL = 10.0
COINC_TAU_US = 10.0

NOISE_LEVELS = {
    "low": 3.0,
    "med": 5.0,
    "high": 8.0,
}

CONC_LEVELS = {
    "low": 2000.0,
    "nom": 6000.0,
    "high": 10000.0,
}


@dataclass
class PulseTruth:
    ts_start_sample: int
    ts_peak_sample: int
    true_class: str       # RBC, PLT, COINCIDENT, OFF_AXIS, BUBBLE, SAT, UNKNOWN
    subtype: str          # normal, micro, macro, giant_plt, rbc_frag, m_shape, bead, ...
    volume_fl: float
    k_ri: float
    fwhm_us: float
    n_cells: int
    rbc_cells: int = 0
    plt_cells: int = 0


@dataclass
class StreamSpec:
    condition: str
    duration_s: float = 0.05
    seed: int = 42
    noise_level: str = "med"
    conc_level: str = "nom"
    rate_hz_override: Optional[float] = None
    gain_counts_per_fl: float = NOMINAL_GAIN_COUNTS_PER_FL
    baseline_offset: float = 0.0
    scatter_shift: float = 0.0
    drift_linear_counts: float = 0.0
    drift_sine_amp: float = 0.0
    drift_sine_cycles: float = 1.0
    clog_width_mult: float = 1.0
    clog_rate_mult: float = 1.0
    progressive_clog: bool = False
    clog_width_end_mult: float = 1.0
    clog_rate_end_mult: float = 1.0
    rbc_frac: float = 0.72
    rbc_mean_fl: float = 90.0
    rbc_std_fl: float = 5.5
    rbc_min_fl: float = 65.0
    rbc_max_fl: float = 130.0
    rbc_k_ri_mean: float = 0.85
    rbc_k_ri_std: float = 0.06
    plt_mean_fl: float = 9.0
    plt_std_fl: float = 3.0
    plt_min_fl: float = 3.0
    plt_max_fl: float = 15.5
    noise_sigma_override: Optional[float] = None
    overlap_frac: float = 0.04
    off_axis_frac: float = 0.03
    bubble_frac: float = 0.0
    coinc_force_frac: float = 0.0
    ch1_fault_mode: str = "none"  # none, flat, rail_low, rail_high
    ch2_fault_mode: str = "none"  # none, flat, rail_low, rail_high, noisy_flat
    expected_flags: Optional[List[str]] = None
    ch1_fault_start_frac: float = 0.0
    ch2_fault_start_frac: float = 0.0
    clump_frac: float = 0.0


def _clip(x: float, lo: float, hi: float) -> float:
    return lo if x < lo else (hi if x > hi else x)


def _trunc_gauss(rng: random.Random, mu: float, sd: float, lo: float, hi: float) -> float:
    for _ in range(16):
        v = rng.gauss(mu, sd)
        if lo <= v <= hi:
            return v
    return _clip(rng.gauss(mu, sd), lo, hi)


def _stamp_skew_gauss(
    ch1: List[float],
    ch2: List[float],
    center_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
    skew: float = 1.35,
) -> Tuple[int, int]:
    """Add an asymmetric Gaussian pulse (faster rise, slightly slower tail)."""
    n = len(ch1)
    # FWHM = sqrt(2 ln 2) * (sigma_r + sigma_f) = 1.17741 * (sigma_r + sigma_f)
    sum_sig_us = fwhm_us / 1.17741
    sig_r = (sum_sig_us / (1.0 + skew)) / DT_US
    sig_f = sig_r * skew
    left = max(0, int(center_idx - 3.8 * sig_r))
    right = min(n - 1, int(center_idx + 3.8 * sig_f))
    inv_2sr2 = -0.5 / (sig_r * sig_r)
    inv_2sf2 = -0.5 / (sig_f * sig_f)
    for i in range(left, right + 1):
        dx = i - center_idx
        inv = inv_2sr2 if dx < 0.0 else inv_2sf2
        w = math.exp(dx * dx * inv)
        ch1[i] += amp1 * w
        ch2[i] += amp2 * w
    return left, right


def _stamp_m_shape(
    ch1: List[float],
    ch2: List[float],
    center_idx: float,
    amp1: float,
    amp2: float,
    fwhm_us: float,
    dip_ratio: float,
) -> Tuple[int, int]:
    """Add an off-axis bimodal M-shaped pulse with symmetric peaks and central dip."""
    n = len(ch1)
    # Two Gaussians separated by sep; tune sigma relative to sep for desired dip.
    sep_us = fwhm_us * 0.56
    half_sep = (0.5 * sep_us) / DT_US
    # At center: 2 * exp(-half_sep^2 / (2*sig^2)) = 1 - dip_ratio (approx)
    target_mid = _clip(1.0 - dip_ratio, 0.25, 0.85)
    sig = half_sep / math.sqrt(2.0 * math.log(2.0 / target_mid))
    # Slight asymmetry allowed (realistic wall-grazing cell)
    a1_l = amp1 * 1.00
    a1_r = amp1 * 0.96
    a2_l = amp2 * 1.00
    a2_r = amp2 * 0.96
    left = max(0, int(center_idx - half_sep - 3.6 * sig))
    right = min(n - 1, int(center_idx + half_sep + 3.6 * sig))
    inv_2s2 = -0.5 / (sig * sig)
    # Normalize peak height so max stays close to amp1
    c_l = center_idx - half_sep
    c_r = center_idx + half_sep
    raw_pk = 1.0 + math.exp(((2.0 * half_sep) ** 2) * inv_2s2)
    norm = 1.0 / raw_pk
    for i in range(left, right + 1):
        dl = i - c_l
        dr = i - c_r
        wl = math.exp(dl * dl * inv_2s2) * norm
        wr = math.exp(dr * dr * inv_2s2) * norm
        ch1[i] += a1_l * wl + a1_r * wr
        ch2[i] += a2_l * wl + a2_r * wr
    return left, right


def make_condition_spec(
    condition: str,
    noise_level: str = "med",
    conc_level: str = "nom",
    seed: int = 42,
    duration_s: float = 0.05,
    gain_override: Optional[float] = None,
) -> StreamSpec:
    s = StreamSpec(condition=condition, duration_s=duration_s, seed=seed,
                   noise_level=noise_level, conc_level=conc_level)
    if condition == "normal":
        s.expected_flags = []
    elif condition == "low_count":
        s.rate_hz_override = 2000.0
        s.expected_flags = []
    elif condition == "high_count":
        s.rate_hz_override = 10000.0
        s.expected_flags = []
    elif condition == "sustained_10k":
        s.duration_s = 0.10
        s.rate_hz_override = 10000.0
        s.expected_flags = []
    elif condition == "microcytic":
        s.rbc_mean_fl = 68.0
        s.rbc_std_fl = 4.5
        s.rbc_min_fl = 48.0
        s.rbc_max_fl = 84.0
        s.expected_flags = ["MICROCYTIC"]
    elif condition == "macrocytic":
        s.rbc_mean_fl = 114.0
        s.rbc_std_fl = 6.0
        s.rbc_min_fl = 94.0
        s.rbc_max_fl = 136.0
        s.expected_flags = ["MACROCYTIC"]
    elif condition == "high_anisocytosis":
        s.rbc_mean_fl = 90.0
        s.rbc_std_fl = 18.0
        s.rbc_min_fl = 52.0
        s.rbc_max_fl = 136.0
        s.expected_flags = ["HIGH_ANISOCYTOSIS"]
    elif condition == "overlap_heavy":
        s.rbc_frac = 0.45
        s.overlap_frac = 0.35
        s.expected_flags = []
    elif condition == "off_axis_heavy":
        s.off_axis_frac = 0.25
        s.expected_flags = []
    elif condition == "partial_clog":
        s.clog_width_mult = 1.85
        s.clog_rate_mult = 0.55
        s.expected_flags = ["PARTIAL_CLOG"]
    elif condition == "progressive_clog":
        s.progressive_clog = True
        s.clog_width_mult = 1.0
        s.clog_width_end_mult = 2.10
        s.clog_rate_mult = 1.0
        s.clog_rate_end_mult = 0.50
        s.expected_flags = ["PARTIAL_CLOG"]
    elif condition == "bubble":
        s.bubble_frac = 0.06
        s.expected_flags = ["BUBBLE"]
    elif condition == "baseline_drift":
        s.drift_linear_counts = 300.0
        s.drift_sine_amp = 45.0
        s.expected_flags = ["BASELINE_DRIFT_CH1", "BASELINE_DRIFT_CH2"]
    elif condition == "adc_sat":
        s.gain_counts_per_fl = 42.0
        s.expected_flags = ["ADC_SAT_CH1"]
    elif condition == "ch1_fault":
        s.ch1_fault_mode = "rail_high"
        s.expected_flags = ["CH1_FAULT"]
    elif condition == "ch2_fault":
        s.ch2_fault_mode = "flat"
        s.expected_flags = ["CH2_FAULT"]
    elif condition == "very_high_conc":
        s.rate_hz_override = 22000.0
        s.coinc_force_frac = 0.18
        s.expected_flags = ["HIGH_CONC", "AUTO_DILUTION"]
    elif condition == "compound_high_conc_clog_macro":
        s.rate_hz_override = 22000.0
        s.coinc_force_frac = 0.18
        s.clog_width_mult = 1.75
        s.clog_rate_mult = 0.90  # still high effective count with clog widening
        s.rbc_mean_fl = 114.0
        s.rbc_std_fl = 6.0
        s.rbc_min_fl = 96.0
        s.rbc_max_fl = 136.0
        s.expected_flags = ["MACROCYTIC", "PARTIAL_CLOG", "HIGH_CONC", "AUTO_DILUTION"]
    elif condition == "compound_drift_bubble_clog":
        s.drift_linear_counts = 300.0
        s.drift_sine_amp = 45.0
        s.bubble_frac = 0.06
        s.clog_width_mult = 1.85
        s.clog_rate_mult = 0.55
        s.expected_flags = ["BASELINE_DRIFT_CH1", "BASELINE_DRIFT_CH2", "BUBBLE", "PARTIAL_CLOG"]
    elif condition == "compound_micro_offaxis_highconc":
        s.rbc_mean_fl = 68.0
        s.rbc_std_fl = 4.5
        s.rbc_min_fl = 48.0
        s.rbc_max_fl = 84.0
        s.off_axis_frac = 0.20
        s.rate_hz_override = 22000.0
        s.coinc_force_frac = 0.18
        s.expected_flags = ["MICROCYTIC", "HIGH_CONC", "AUTO_DILUTION"]
    elif condition == "compound_ch2fault_macro_clog":
        s.ch2_fault_mode = "flat"
        s.rbc_mean_fl = 114.0
        s.rbc_std_fl = 6.0
        s.rbc_min_fl = 94.0
        s.rbc_max_fl = 136.0
        s.clog_width_mult = 1.85
        s.clog_rate_mult = 0.55
        s.expected_flags = ["CH2_FAULT", "MACROCYTIC", "PARTIAL_CLOG"]
    elif condition == "tiny_plt_noisy":
        # Reveals real MAF recall-vs-FP trade-off on small platelets buried in sigma=12 noise.
        s.noise_sigma_override = 12.0
        s.rbc_frac = 0.50
        s.overlap_frac = 0.0
        s.off_axis_frac = 0.0
        s.plt_mean_fl = 4.0
        s.plt_std_fl = 0.9
        s.plt_min_fl = 2.5
        s.plt_max_fl = 6.0
        s.expected_flags = []
    elif condition == "bead_cal":
        # Known 50.0 fL calibration beads with shifted gain 1.15x (11.5 cnt/fL).
        s.noise_level = "low"
        s.noise_sigma_override = 3.0
        s.gain_counts_per_fl = NOMINAL_GAIN_COUNTS_PER_FL * 1.15
        s.rate_hz_override = 4000.0
        s.rbc_frac = 1.0
        s.overlap_frac = 0.0
        s.off_axis_frac = 0.0
        s.bubble_frac = 0.0
        s.coinc_force_frac = 0.0
        s.rbc_mean_fl = 50.0
        s.rbc_std_fl = 0.6
        s.rbc_min_fl = 48.0
        s.rbc_max_fl = 52.0
        s.rbc_k_ri_mean = 0.90
        s.rbc_k_ri_std = 0.02
        s.expected_flags = []
    elif condition == "domain_shift":
        s.seed = seed + 1337
        s.noise_level = "high"
        s.gain_counts_per_fl = 10.6
        s.baseline_offset = 38.0
        s.scatter_shift = -0.04
        s.rbc_mean_fl = 93.0
        s.rbc_std_fl = 7.0
        s.plt_mean_fl = 10.2
        s.overlap_frac = 0.12
        s.off_axis_frac = 0.08
        s.expected_flags = []
    elif condition == "ambiguous_overlap":
        # Borderline scatter ratio (~0.54) in 16-36 fL overlap zone to trigger UNKNOWN abstention.
        s.rbc_frac = 0.0
        s.overlap_frac = 1.0
        s.off_axis_frac = 0.0
        s.expected_flags = []
    elif condition == "burst_20k":
        s.duration_s = 0.10
        s.rate_hz_override = 20000.0
        s.expected_flags = []
    elif condition == "midrun_ch1_disconnect":
        s.ch1_fault_mode = "rail_low"
        s.ch1_fault_start_frac = 0.5
        s.expected_flags = ["CH1_FAULT"]
    elif condition == "midrun_ch2_disconnect":
        s.ch2_fault_mode = "noisy_flat"
        s.ch2_fault_start_frac = 0.5
        s.expected_flags = ["CH2_FAULT"]
    elif condition == "clump_overlap":
        s.rbc_frac = 0.50
        s.overlap_frac = 0.20
        s.clump_frac = 0.22
        s.off_axis_frac = 0.03
        s.expected_flags = []
    else:
        raise ValueError(f"Unknown condition: {condition}")

    if gain_override is not None:
        s.gain_counts_per_fl = gain_override
    return s


ALL_CONDITIONS = [
    "normal",
    "low_count",
    "high_count",
    "sustained_10k",
    "microcytic",
    "macrocytic",
    "high_anisocytosis",
    "overlap_heavy",
    "ambiguous_overlap",
    "off_axis_heavy",
    "partial_clog",
    "progressive_clog",
    "bubble",
    "baseline_drift",
    "adc_sat",
    "ch1_fault",
    "ch2_fault",
    "very_high_conc",
    "compound_high_conc_clog_macro",
    "compound_drift_bubble_clog",
    "compound_micro_offaxis_highconc",
    "compound_ch2fault_macro_clog",
    "tiny_plt_noisy",
    "bead_cal",
    "domain_shift",
    "burst_20k",
    "midrun_ch1_disconnect",
    "midrun_ch2_disconnect",
    "clump_overlap",
]


def generate_stream(spec: StreamSpec) -> Tuple[array.array, Dict]:
    rng = random.Random(spec.seed)
    n_samples = int(round(spec.duration_s * SAMPLE_RATE_HZ))
    sigma_n = spec.noise_sigma_override if spec.noise_sigma_override is not None else NOISE_LEVELS[spec.noise_level]
    base_rate = spec.rate_hz_override if spec.rate_hz_override is not None else CONC_LEVELS[spec.conc_level]
    eff_rate = base_rate * spec.clog_rate_mult

    # Start with zeroed pulse signal buffers (add baseline + drift + noise at quantization).
    ch1 = [0.0] * n_samples
    ch2 = [0.0] * n_samples

    # Reserve leading idle margin (1,024 samples = 204.8 us) for adaptive baseline settling,
    # and trailing margin (600 samples = 120 us) so final pulse finishes cleanly.
    start_sample = 1024
    end_sample = n_samples - 600
    span_samples = max(1, end_sample - start_sample)
    t_s = start_sample
    truths: List[PulseTruth] = []

    def sample_cell(force_kind: Optional[str] = None) -> Tuple[str, str, float, float, float]:
        r = rng.random()
        if force_kind == "bubble" or (force_kind is None and r < spec.bubble_frac):
            vol = rng.uniform(190.0, 360.0)
            k_ri = rng.uniform(0.06, 0.20)
            fwhm = rng.uniform(22.0, 38.0)
            return "BUBBLE", "bubble", vol, k_ri, fwhm
        r2 = rng.random()
        if force_kind == "off_axis" or (force_kind is None and r2 < spec.off_axis_frac):
            vol = _trunc_gauss(rng, spec.rbc_mean_fl, spec.rbc_std_fl + 2.0, spec.rbc_min_fl, spec.rbc_max_fl)
            k_ri = _clip(rng.gauss(0.82, 0.06) + spec.scatter_shift, 0.55, 1.15)
            fwhm = rng.uniform(20.0, 28.0)
            return "OFF_AXIS", "m_shape", vol, k_ri, fwhm
        r3 = rng.random()
        if force_kind == "overlap" or (force_kind is None and r3 < spec.overlap_frac):
            if spec.condition == "ambiguous_overlap":
                vol = rng.uniform(20.0, 32.0)
                k_ri = _clip(rng.gauss(0.54, 0.025), 0.46, 0.62)
                fwhm = rng.uniform(8.5, 11.0)
                return "UNKNOWN", "ambiguous", vol, k_ri, fwhm
            if rng.random() < 0.5:
                vol = rng.uniform(18.5, 33.5)
                k_ri = _clip(rng.gauss(0.30, 0.055) + spec.scatter_shift, 0.12, 0.50)
                fwhm = rng.uniform(8.0, 12.0)
                return "PLT", "giant_plt", vol, k_ri, fwhm
            vol = rng.uniform(18.5, 33.5)
            k_ri = _clip(rng.gauss(0.82, 0.065) + spec.scatter_shift, 0.55, 1.10)
            fwhm = rng.uniform(7.5, 11.0)
            return "RBC", "rbc_frag", vol, k_ri, fwhm
        if force_kind == "rbc" or (force_kind is None and rng.random() < spec.rbc_frac):
            vol = _trunc_gauss(rng, spec.rbc_mean_fl, spec.rbc_std_fl, spec.rbc_min_fl, spec.rbc_max_fl)
            k_ri = _clip(rng.gauss(spec.rbc_k_ri_mean, spec.rbc_k_ri_std) + spec.scatter_shift, 0.55, 1.20)
            fwhm = rng.uniform(10.0, 14.0)
            sub = "bead" if spec.condition == "bead_cal" else "normal"
            return "RBC", sub, vol, k_ri, fwhm
        vol = _trunc_gauss(rng, spec.plt_mean_fl, spec.plt_std_fl, spec.plt_min_fl, spec.plt_max_fl)
        k_ri = _clip(rng.gauss(0.32, 0.055) + spec.scatter_shift, 0.12, 0.52)
        fwhm = rng.uniform(5.8, 9.2)
        return "PLT", "normal", vol, k_ri, fwhm

    while t_s < end_sample:
        frac = _clip((t_s - start_sample) / span_samples, 0.0, 1.0)
        if spec.progressive_clog:
            w_mult = spec.clog_width_mult + (spec.clog_width_end_mult - spec.clog_width_mult) * frac
            r_mult = spec.clog_rate_mult + (spec.clog_rate_end_mult - spec.clog_rate_mult) * frac
            cur_rate = base_rate * r_mult
        else:
            w_mult = spec.clog_width_mult
            cur_rate = eff_rate

        # True exponential inter-arrival (Poisson process — natural coincidences occur).
        # Only monodisperse dilute calibration beads keep an isolation gap.
        if spec.condition == "bead_cal":
            gap_samples = max(int(rng.expovariate(max(1.0, cur_rate)) * SAMPLE_RATE_HZ), 320)
        elif spec.condition == "burst_20k":
            gap_samples = max(1, int(rng.expovariate(20000.0) * SAMPLE_RATE_HZ))
        else:
            gap_samples = max(1, int(rng.expovariate(max(1.0, cur_rate)) * SAMPLE_RATE_HZ))
        t_s += gap_samples
        if t_s >= end_sample - 350:
            break

        # Recompute width multiplier at actual event time for progressive clog.
        if spec.progressive_clog:
            frac = _clip((t_s - start_sample) / span_samples, 0.0, 1.0)
            w_mult = spec.clog_width_mult + (spec.clog_width_end_mult - spec.clog_width_mult) * frac

        # Bimodal low-scatter platelet clumps (two tiny PLTs stuck together, 18-34 fL total)
        if spec.clump_frac > 0.0 and rng.random() < spec.clump_frac:
            tot_vol = rng.uniform(18.0, 34.0)
            split = rng.uniform(0.42, 0.58)
            v1 = tot_vol * split
            v2 = tot_vol - v1
            k1 = _clip(rng.gauss(0.30, 0.045) + spec.scatter_shift, 0.14, 0.48)
            k2 = _clip(rng.gauss(0.30, 0.045) + spec.scatter_shift, 0.14, 0.48)
            w1 = rng.uniform(6.0, 9.0) * w_mult
            w2 = rng.uniform(6.0, 9.0) * w_mult
            sep_samples = 0.55 * (w1 / DT_US)
            l1, _ = _stamp_skew_gauss(
                ch1, ch2, float(t_s), v1 * spec.gain_counts_per_fl,
                v1 * spec.gain_counts_per_fl * k1, w1
            )
            _stamp_skew_gauss(
                ch1, ch2, float(t_s) + sep_samples, v2 * spec.gain_counts_per_fl,
                v2 * spec.gain_counts_per_fl * k2, w2
            )
            truths.append(PulseTruth(
                ts_start_sample=l1,
                ts_peak_sample=t_s,
                true_class="COINCIDENT",
                subtype="plt_clump",
                volume_fl=round(tot_vol, 3),
                k_ri=round(0.5 * (k1 + k2), 3),
                fwhm_us=round(w1 + 0.55 * w1, 3),
                n_cells=2,
                rbc_cells=0,
                plt_cells=2,
            ))
            t_s += int(sep_samples + (w2 * 2.2) / DT_US)
            continue

        # Forced coincidence (high concentration) vs natural single event
        if rng.random() < spec.coinc_force_frac:
            c1_cls, _, v1, k1, w1 = sample_cell("rbc")
            c2_cls, _, v2, k2, w2 = sample_cell("rbc" if rng.random() < 0.7 else "overlap")
            w1 *= w_mult
            w2 *= w_mult
            # Offset between 0.35 and 0.90 of FWHM: forms either broad plateau or asymmetric twin
            sep_samples = rng.uniform(0.35, 0.90) * (w1 / DT_US)
            l1, _ = _stamp_skew_gauss(
                ch1, ch2, float(t_s), v1 * spec.gain_counts_per_fl,
                v1 * spec.gain_counts_per_fl * k1, w1
            )
            _stamp_skew_gauss(
                ch1, ch2, float(t_s) + sep_samples, v2 * spec.gain_counts_per_fl,
                v2 * spec.gain_counts_per_fl * k2, w2
            )
            truths.append(PulseTruth(
                ts_start_sample=l1,
                ts_peak_sample=t_s,
                true_class="COINCIDENT",
                subtype=f"{c1_cls}+{c2_cls}",
                volume_fl=round(v1 + v2, 3),
                k_ri=round(0.5 * (k1 + k2), 3),
                fwhm_us=round(w1 + w2 * 0.5, 3),
                n_cells=2,
                rbc_cells=int(c1_cls == "RBC") + int(c2_cls == "RBC"),
                plt_cells=int(c1_cls == "PLT") + int(c2_cls == "PLT"),
            ))
            t_s += int(sep_samples + (w2 * 2.5) / DT_US)
            continue

        cls, sub, vol, k_ri, fwhm = sample_cell()
        fwhm *= w_mult
        amp1 = vol * spec.gain_counts_per_fl
        amp2 = amp1 * k_ri

        if cls == "OFF_AXIS":
            dip = rng.uniform(0.28, 0.52)
            left, _ = _stamp_m_shape(ch1, ch2, float(t_s), amp1, amp2, fwhm, dip)
        else:
            left, _ = _stamp_skew_gauss(ch1, ch2, float(t_s), amp1, amp2, fwhm)

        if cls == "BUBBLE" or (amp1 + NOMINAL_BASELINE + spec.baseline_offset >= ADC_SAT_LEVEL):
            truth_cls = "BUBBLE" if cls == "BUBBLE" else "SAT"
        else:
            truth_cls = cls

        rbc_c = 1 if cls in ("RBC", "OFF_AXIS") else 0
        plt_c = 1 if cls == "PLT" else 0

        # Merge true Poisson overlapping arrivals into COINCIDENT ground truth.
        if spec.condition != "bead_cal" and truths:
            prev = truths[-1]
            merge_samp = max(COINC_TAU_US / DT_US, 0.75 * (prev.fwhm_us / DT_US))
            if (t_s - prev.ts_peak_sample) <= merge_samp:
                prev.true_class = "COINCIDENT"
                prev.subtype = f"{prev.subtype}+{sub}"
                prev.volume_fl = round(prev.volume_fl + vol, 3)
                prev.k_ri = round(0.5 * (prev.k_ri + k_ri), 3)
                prev.fwhm_us = round(prev.fwhm_us + fwhm * 0.5, 3)
                prev.n_cells += 1
                prev.rbc_cells += rbc_c
                prev.plt_cells += plt_c
                continue

        truths.append(PulseTruth(
            ts_start_sample=left,
            ts_peak_sample=t_s,
            true_class=truth_cls,
            subtype=sub,
            volume_fl=round(vol, 3),
            k_ri=round(k_ri, 3),
            fwhm_us=round(fwhm, 3),
            n_cells=1,
            rbc_cells=rbc_c,
            plt_cells=plt_c,
        ))
        if spec.condition == "bead_cal":
            t_s += int((fwhm * 1.2) / DT_US)

    # Quantize interleaved uint16 [ch1, ch2] with baseline, drift, noise, faults.
    out = array.array("H", [0]) * (2 * n_samples)
    base0 = NOMINAL_BASELINE + spec.baseline_offset
    drift_lin_step = spec.drift_linear_counts / max(1, n_samples - 1)
    two_pi_f = (2.0 * math.pi * spec.drift_sine_cycles) / max(1, n_samples)
    has_drift = (spec.drift_linear_counts != 0.0) or (spec.drift_sine_amp != 0.0)
    gauss = rng.gauss
    ch1_fault_start = int(n_samples * spec.ch1_fault_start_frac)
    ch2_fault_start = int(n_samples * spec.ch2_fault_start_frac)

    for i in range(n_samples):
        drift = (drift_lin_step * i + spec.drift_sine_amp * math.sin(two_pi_f * i)) if has_drift else 0.0
        b = base0 + drift

        if spec.ch1_fault_mode != "none" and i >= ch1_fault_start:
            if spec.ch1_fault_mode == "flat":
                v1 = int(NOMINAL_BASELINE)
            elif spec.ch1_fault_mode == "rail_low":
                v1 = 0
            elif spec.ch1_fault_mode == "rail_high":
                v1 = ADC_MAX
            else:
                s1 = int(round(ch1[i] + b + gauss(0.0, sigma_n)))
                v1 = 0 if s1 < 0 else (ADC_MAX if s1 > ADC_MAX else s1)
        else:
            s1 = int(round(ch1[i] + b + gauss(0.0, sigma_n)))
            v1 = 0 if s1 < 0 else (ADC_MAX if s1 > ADC_MAX else s1)

        if spec.ch2_fault_mode != "none" and i >= ch2_fault_start:
            if spec.ch2_fault_mode == "flat":
                v2 = int(NOMINAL_BASELINE)
            elif spec.ch2_fault_mode == "rail_low":
                v2 = 0
            elif spec.ch2_fault_mode == "rail_high":
                v2 = ADC_MAX
            elif spec.ch2_fault_mode == "noisy_flat":
                s2 = int(round(b + gauss(0.0, sigma_n)))
                v2 = 0 if s2 < 0 else (ADC_MAX if s2 > ADC_MAX else s2)
            else:
                s2 = int(round(ch2[i] + b + gauss(0.0, sigma_n)))
                v2 = 0 if s2 < 0 else (ADC_MAX if s2 > ADC_MAX else s2)
        else:
            s2 = int(round(ch2[i] + b + gauss(0.0, sigma_n)))
            v2 = 0 if s2 < 0 else (ADC_MAX if s2 > ADC_MAX else s2)

        idx = i * 2
        out[idx] = v1
        out[idx + 1] = v2

    counts: Dict[str, int] = {}
    rbc_vols = []
    plt_vols = []
    for t in truths:
        counts[t.true_class] = counts.get(t.true_class, 0) + 1
        if t.true_class == "RBC":
            rbc_vols.append(t.volume_fl)
        elif t.true_class == "PLT":
            plt_vols.append(t.volume_fl)

    def _mean(xs: List[float]) -> float:
        return sum(xs) / len(xs) if xs else 0.0

    def _std(xs: List[float], mu: float) -> float:
        return math.sqrt(sum((x - mu) ** 2 for x in xs) / len(xs)) if len(xs) > 1 else 0.0

    rbc_mcv = _mean(rbc_vols)
    rbc_rdw = (_std(rbc_vols, rbc_mcv) / rbc_mcv * 100.0) if rbc_mcv > 0 else 0.0
    plt_mpv = _mean(plt_vols)

    meta = {
        "spec": asdict(spec),
        "sample_rate_hz": SAMPLE_RATE_HZ,
        "n_samples": n_samples,
        "sigma_noise_counts": sigma_n,
        "effective_rate_hz": eff_rate,
        "true_counts": counts,
        "true_total_events": len(truths),
        "true_total_cells": sum(t.n_cells for t in truths),
        "true_rbc_cells": sum(t.rbc_cells for t in truths),
        "true_plt_cells": sum(t.plt_cells for t in truths),
        "true_mcv_fl": round(rbc_mcv, 3),
        "true_rdw_pct": round(rbc_rdw, 3),
        "true_mpv_fl": round(plt_mpv, 3),
        "expected_flags": spec.expected_flags or [],
        "events": [asdict(t) for t in truths],
    }
    return out, meta


def write_stream(path_prefix: str, spec: StreamSpec) -> Tuple[str, str]:
    os.makedirs(os.path.dirname(path_prefix) or ".", exist_ok=True)
    samples, meta = generate_stream(spec)
    bin_path = path_prefix + ".bin"
    json_path = path_prefix + ".json"
    with open(bin_path, "wb") as f:
        samples.tofile(f)
    with open(json_path, "w", encoding="utf-8") as f:
        json.dump(meta, f, indent=2)
    return bin_path, json_path


def main() -> None:
    p = argparse.ArgumentParser(description="Generate HemoPulse synthetic dual-channel streams.")
    p.add_argument("--condition", choices=ALL_CONDITIONS, default="normal")
    p.add_argument("--noise", choices=list(NOISE_LEVELS.keys()), default="med")
    p.add_argument("--conc", choices=list(CONC_LEVELS.keys()), default="nom")
    p.add_argument("--duration", type=float, default=0.05, help="Duration in seconds (default 0.05 s)")
    p.add_argument("--seed", type=int, default=42)
    p.add_argument("--gain-override", type=float, default=None, help="Override ADC gain (counts/fL)")
    p.add_argument("--out", required=True, help="Output path prefix (.bin and .json created)")
    args = p.parse_args()

    spec = make_condition_spec(
        args.condition, args.noise, args.conc, args.seed, args.duration,
        gain_override=args.gain_override,
    )
    bin_path, json_path = write_stream(args.out, spec)
    print(f"Wrote {bin_path} and {json_path}")


if __name__ == "__main__":
    main()
