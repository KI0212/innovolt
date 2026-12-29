#!/usr/bin/env python3
"""Automated HemoPulse test bench (PS 01).

Generates datasets, runs Host C firmware + C++ behavioural model, verifies:
  - 100% bit-exact C-vs-C++ equivalence (summary + per-event CSV)
  - Hybrid Q16.16 vs Classical Baseline accuracy & PLT recall/FP trade-off
  - MCV / RDW / MPV index errors & expected anomaly flags (incl. compound)
  - UART CRC-16/CCITT frame integrity & monotonic sequence numbers
  - Burst (20k/s 100 ms) & forced L2/L3 stall zero-drop checks
  - Cycle-cost & CPU load report vs 15 us (1,200 cycle @ 80 MHz) limit
"""

from __future__ import annotations

import csv
import json
import os
import struct
import subprocess
import sys
from typing import Dict, List, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pulse_gen  # noqa: E402

HOST_BIN = os.path.join("build", "hemopulse_host")
MODEL_BIN = os.path.join("build", "hemopulse_model")
DATA_DIR = os.path.join("build", "datasets")
OUT_DIR = os.path.join("build", "results")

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


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def verify_uart_frames(path: str) -> Tuple[int, int]:
    if not os.path.exists(path):
        return 0, 0
    raw = open(path, "rb").read()
    pos = 0
    frames = 0
    bad = 0
    prev_seq = None
    while pos + 10 <= len(raw):
        if raw[pos] != 0xA5 or raw[pos + 1] != 0x5A:
            bad += 1
            pos += 1
            continue
        _ver, _mtype, seq, plen = struct.unpack_from("<BBHH", raw, pos + 2)
        end = pos + 8 + plen + 2
        if end > len(raw):
            bad += 1
            break
        body = raw[pos + 2:pos + 8 + plen]
        got_crc = struct.unpack_from("<H", raw, pos + 8 + plen)[0]
        exp_crc = crc16_ccitt(body)
        if got_crc != exp_crc:
            bad += 1
        if prev_seq is not None and seq != ((prev_seq + 1) & 0xFFFF):
            bad += 1
        prev_seq = seq
        frames += 1
        pos = end
    return frames, bad


def read_events_csv(path: str) -> List[Dict[str, str]]:
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def compare_c_vs_cpp(c_sum: Dict, cpp_sum: Dict, c_csv: str, cpp_csv: str) -> Tuple[bool, str]:
    keys = [
        "samples_processed", "total_events", "rbc_count", "plt_count",
        "rbc_count_corrected", "plt_count_corrected", "coincident_count",
        "off_axis_count", "unknown_count", "noise_count", "sat_count",
        "bubble_count", "active_flags", "mcv_fl_q16", "rdw_pct_q16",
        "mpv_fl_q16", "coinc_loss_pct_q16", "weff_ema_us_q16",
    ]
    for k in keys:
        if c_sum[k] != cpp_sum[k]:
            return False, f"summary mismatch on {k}: host={c_sum[k]} cpp={cpp_sum[k]}"
    c_rows = read_events_csv(c_csv)
    cpp_rows = read_events_csv(cpp_csv)
    if len(c_rows) != len(cpp_rows):
        return False, f"event count mismatch: host={len(c_rows)} cpp={len(cpp_rows)}"
    for i, (r1, r2) in enumerate(zip(c_rows, cpp_rows)):
        if r1 != r2:
            return False, f"event #{i} mismatch: host={r1} cpp={r2}"
    return True, "exact match"


def score_events(meta: Dict, ev_rows: List[Dict[str, str]]) -> Dict:
    """Match detected events to ground truth by nearest ts_start within 180 samples (36 us)."""
    truths = meta["events"]
    used = set()
    correct = 0
    matched = 0
    abstained = 0
    plt_true = sum(1 for t in truths if t["true_class"] == "PLT")
    plt_hit = 0
    plt_fp = 0
    ovl_tot = 0
    ovl_ok = 0
    ovl_abs = 0

    for row in ev_rows:
        ts = int(row["ts_start"])
        pred = CLS_NAMES[int(row["class_id"])]
        best_j = None
        best_d = 180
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
        is_ovl = t["subtype"] in ("giant_plt", "rbc_frag")
        if is_ovl:
            ovl_tot += 1
        if pred == "UNKNOWN":
            abstained += 1
            if is_ovl:
                ovl_abs += 1
            continue
        if pred == tc:
            correct += 1
            if tc == "PLT":
                plt_hit += 1
            if is_ovl:
                ovl_ok += 1
        elif pred == "PLT":
            plt_fp += 1

    acc_sel = (correct / max(1, matched - abstained)) * 100.0
    plt_rec = (plt_hit / max(1, plt_true)) * 100.0 if plt_true else 100.0
    ovl_acc = (ovl_ok / max(1, ovl_tot - ovl_abs)) * 100.0 if ovl_tot else 100.0
    return {
        "true_total": len(truths),
        "detected": len(ev_rows),
        "matched": matched,
        "abstained": abstained,
        "selective_acc_pct": round(acc_sel, 2),
        "plt_true": plt_true,
        "plt_hit": plt_hit,
        "plt_fp": plt_fp,
        "plt_recall_pct": round(plt_rec, 2),
        "ovl_total": ovl_tot,
        "ovl_abstained": ovl_abs,
        "ovl_selective_acc_pct": round(ovl_acc, 2),
    }


def run_case(tag: str, bin_path: str, extra_host: List[str] | None = None,
             extra_model: List[str] | None = None, run_model: bool = True) -> Tuple[Dict, Dict | None, str, str, str]:
    c_json = os.path.join(OUT_DIR, f"{tag}_host.json")
    c_csv = os.path.join(OUT_DIR, f"{tag}_host.csv")
    uart_bin = os.path.join(OUT_DIR, f"{tag}_uart.bin")
    cmd_c = [HOST_BIN, "--in", bin_path, "--out", c_json, "--events", c_csv, "--uart-out", uart_bin]
    if extra_host:
        cmd_c.extend(extra_host)
    subprocess.run(cmd_c, check=True)
    c_sum = json.load(open(c_json, encoding="utf-8"))

    cpp_sum = None
    cpp_csv = os.path.join(OUT_DIR, f"{tag}_cpp.csv")
    if run_model:
        cpp_json = os.path.join(OUT_DIR, f"{tag}_cpp.json")
        cmd_m = [MODEL_BIN, "--in", bin_path, "--out", cpp_json, "--events", cpp_csv]
        if extra_model:
            cmd_m.extend(extra_model)
        subprocess.run(cmd_m, check=True)
        cpp_sum = json.load(open(cpp_json, encoding="utf-8"))
    return c_sum, cpp_sum, c_csv, cpp_csv, uart_bin


def main() -> int:
    os.makedirs(DATA_DIR, exist_ok=True)
    os.makedirs(OUT_DIR, exist_ok=True)

    # 1. Core condition suite (18 conditions) + 3 noise-level normal sweeps
    cases: List[Tuple[str, pulse_gen.StreamSpec]] = []
    for cond in pulse_gen.ALL_CONDITIONS:
        dur = 0.10 if cond == "burst_20k" else 0.05
        cases.append((cond, pulse_gen.make_condition_spec(cond, "med", "nom", seed=42, duration_s=dur)))
    for nl in ("low", "high"):
        cases.append((f"normal_{nl}_noise", pulse_gen.make_condition_spec("normal", nl, "nom", seed=77, duration_s=0.05)))
        cases.append((f"low_count_{nl}_noise", pulse_gen.make_condition_spec("low_count", nl, "low", seed=88, duration_s=0.05)))

    all_ok = True
    eq_pass = 0
    flag_pass = 0
    uart_total = 0
    uart_bad = 0
    max_l2_cyc = 0
    max_l1_cps = 0.0
    report_cases = []

    print(f"{'Condition':<30} {'Ev(T/D)':>9} {'SelAcc':>7} {'PLT_R':>6} {'MCV_e':>6} {'RDW_e':>6} {'Eq':>4} {'Flags':<30}")
    print("-" * 112)

    for tag, spec in cases:
        prefix = os.path.join(DATA_DIR, tag)
        bin_path, json_path = pulse_gen.write_stream(prefix, spec)
        meta = json.load(open(json_path, encoding="utf-8"))

        c_sum, cpp_sum, c_csv, cpp_csv, uart_bin = run_case(tag, bin_path)
        eq_ok, eq_msg = compare_c_vs_cpp(c_sum, cpp_sum, c_csv, cpp_csv)
        if eq_ok:
            eq_pass += 1
        else:
            all_ok = False
            print(f"  [EQUIV FAIL] {tag}: {eq_msg}")

        uf, ub = verify_uart_frames(uart_bin)
        uart_total += uf
        uart_bad += ub
        if ub > 0:
            all_ok = False

        ev_rows = read_events_csv(c_csv)
        sc = score_events(meta, ev_rows)

        got_flags = decode_flags(c_sum["active_flags"])
        exp_flags = meta["expected_flags"]
        missing_flags = [f for f in exp_flags if f not in got_flags]
        f_ok = len(missing_flags) == 0
        if f_ok:
            flag_pass += 1
        else:
            all_ok = False

        mcv_got = c_sum["mcv_fl_q16"] / 65536.0
        rdw_got = c_sum["rdw_pct_q16"] / 65536.0
        mpv_got = c_sum["mpv_fl_q16"] / 65536.0
        mcv_err = abs(mcv_got - meta["true_mcv_fl"]) if meta["true_mcv_fl"] > 0 and c_sum["rbc_count"] > 0 else 0.0
        rdw_err = abs(rdw_got - meta["true_rdw_pct"]) if meta["true_rdw_pct"] > 0 and c_sum["rbc_count"] > 0 else 0.0

        max_l2_cyc = max(max_l2_cyc, cpp_sum["l2_max_cycles_est"])
        max_l1_cps = max(max_l1_cps, cpp_sum["l1_cycles_per_sample_est"])

        flag_str = ",".join(got_flags) if got_flags else "-"
        if missing_flags:
            flag_str += f" [MISS:{','.join(missing_flags)}]"
        print(f"{tag:<30} {sc['true_total']:>4}/{sc['detected']:<4} "
              f"{sc['selective_acc_pct']:>6.1f}% {sc['plt_recall_pct']:>5.1f}% "
              f"{mcv_err:>6.2f} {rdw_err:>6.2f} {'OK' if eq_ok else 'NO':>4} {flag_str}")

        # Ch1 fault MUST report zero counts
        if tag == "ch1_fault" and (c_sum["rbc_count"] != 0 or c_sum["plt_count"] != 0):
            print("  [FAIL] ch1_fault reported non-zero counts!")
            all_ok = False
        if tag == "ambiguous_overlap":
            unk_rows = [r for r in ev_rows if int(r["class_id"]) == 4]
            bad_unk = [r for r in unk_rows if int(r["confidence_q8"]) >= 160 or (int(r["feature_mask"]) & (1 << 8)) == 0]
            if c_sum["unknown_count"] == 0 or bad_unk:
                print(f"  [FAIL] ambiguous_overlap: unknown={c_sum['unknown_count']} bad_unk={len(bad_unk)}")
                all_ok = False
            else:
                avg_c = sum(int(r["confidence_q8"]) for r in unk_rows) / len(unk_rows) / 2.55
                print(f"  [INFO] ambiguous_overlap: {len(unk_rows)} UNKNOWN events, mean conf={avg_c:.1f}%, margin-low flag=OK")

        report_cases.append({
            "tag": tag,
            "equiv": eq_ok,
            "score": sc,
            "mcv_got": round(mcv_got, 2),
            "mcv_true": meta["true_mcv_fl"],
            "rdw_got": round(rdw_got, 2),
            "rdw_true": meta["true_rdw_pct"],
            "mpv_got": round(mpv_got, 2),
            "mpv_true": meta["true_mpv_fl"],
            "flags_got": got_flags,
            "flags_expected": exp_flags,
            "flags_ok": f_ok,
            "l1_drop_cnt": c_sum["l1_drop_cnt"],
            "l1_cycles_per_sample_est": cpp_sum["l1_cycles_per_sample_est"],
            "l2_mean_cycles_est": cpp_sum["l2_mean_cycles_est"],
            "l2_max_cycles_est": cpp_sum["l2_max_cycles_est"],
            "uart_frames": uf,
            "uart_bad": ub,
        })

    # 2. Baseline vs Hybrid comparison on overlap_heavy, off_axis_heavy, domain_shift
    print("\n=== Classical Baseline vs Hybrid Q16.16 Comparison ===")
    print(f"{'Condition':<22} {'BaseAcc':>8} {'HybAcc':>8} {'OvlBase':>8} {'OvlHyb':>8} {'OvlAbst':>8} {'MCV_e(B/H)':>12}")
    comp_rows = []
    for tag in ("normal", "overlap_heavy", "off_axis_heavy", "domain_shift"):
        bin_path = os.path.join(DATA_DIR, f"{tag}.bin")
        meta = json.load(open(os.path.join(DATA_DIR, f"{tag}.json"), encoding="utf-8"))
        b_sum, _, b_csv, _, _ = run_case(f"{tag}_base", bin_path, extra_host=["--baseline-mode"], run_model=False)
        h_sum = json.load(open(os.path.join(OUT_DIR, f"{tag}_host.json"), encoding="utf-8"))
        h_csv = os.path.join(OUT_DIR, f"{tag}_host.csv")
        bs = score_events(meta, read_events_csv(b_csv))
        hs = score_events(meta, read_events_csv(h_csv))
        bm = abs(b_sum["mcv_fl_q16"] / 65536.0 - meta["true_mcv_fl"])
        hm = abs(h_sum["mcv_fl_q16"] / 65536.0 - meta["true_mcv_fl"])
        print(f"{tag:<22} {bs['selective_acc_pct']:>7.1f}% {hs['selective_acc_pct']:>7.1f}% "
              f"{bs['ovl_selective_acc_pct']:>7.1f}% {hs['ovl_selective_acc_pct']:>7.1f}% "
              f"{hs['ovl_abstained']:>8d} {bm:>5.2f}/{hm:<6.2f}")
        comp_rows.append({"tag": tag, "baseline": bs, "hybrid": hs, "mcv_err_base": bm, "mcv_err_hyb": hm})

    # 3. MAF tap trade-off sweep on low_count_high_noise
    print("\n=== MAF Filter Tap Sweep (low_count, high noise sigma=8) ===")
    print(f"{'Taps':>5} {'Detected':>9} {'PLT_Recall':>11} {'PLT_FP':>7}")
    maf_bin = os.path.join(DATA_DIR, "low_count_high_noise.bin")
    maf_meta = json.load(open(os.path.join(DATA_DIR, "low_count_high_noise.json"), encoding="utf-8"))
    maf_rows = []
    for taps in (1, 2, 4, 8):
        _, _, m_csv, _, _ = run_case(f"maf_{taps}", maf_bin, extra_host=["--maf-taps", str(taps)], run_model=False)
        ms = score_events(maf_meta, read_events_csv(m_csv))
        print(f"{taps:>5} {ms['detected']:>9} {ms['plt_recall_pct']:>10.1f}% {ms['plt_fp']:>7}")
        maf_rows.append({"taps": taps, "score": ms})

    # 4. Stall & Burst stress checks
    print("\n=== Burst & Stall Isolation Checks ===")
    burst_bin = os.path.join(DATA_DIR, "burst_20k.bin")
    burst_meta = json.load(open(os.path.join(DATA_DIR, "burst_20k.json"), encoding="utf-8"))
    st_l2, _, _, _, _ = run_case("stress_burst_l2stall10", burst_bin, extra_host=["--stall-l2-ms", "10"], run_model=False)
    comp_bin = os.path.join(DATA_DIR, "compound_high_conc_clog_macro.bin")
    st_l3, _, _, _, _ = run_case("stress_compound_l3stall", comp_bin, extra_host=["--stall-l3"], run_model=False)
    comp_norm = json.load(open(os.path.join(OUT_DIR, "compound_high_conc_clog_macro_host.json"), encoding="utf-8"))

    l2_stall_ok = (st_l2["l1_drop_cnt"] == 0 and st_l2["l1_overrun_cnt"] == 0)
    l3_drop_bit = (1 << 15)
    l3_stall_ok = (
        st_l3["l1_drop_cnt"] == 0
        and st_l3["l2_telem_drop_cnt"] > 0
        and (st_l3["active_flags"] & l3_drop_bit) != 0
        and st_l3["rbc_count"] == comp_norm["rbc_count"]
        and st_l3["plt_count"] == comp_norm["plt_count"]
        and st_l3["coincident_count"] == comp_norm["coincident_count"]
        and st_l3["mcv_fl_q16"] == comp_norm["mcv_fl_q16"]
        and st_l3["rdw_pct_q16"] == comp_norm["rdw_pct_q16"]
        and (st_l3["active_flags"] & ~l3_drop_bit) == comp_norm["active_flags"]
    )
    print(f"Burst 20k/s true events={burst_meta['true_total_events']} (100 ms -> {burst_meta['true_total_events']*10} ev/s)")
    print(f"  L2 stall 10 ms: l1_drop={st_l2['l1_drop_cnt']} overrun={st_l2['l1_overrun_cnt']} "
          f"max_ring_depth={st_l2['max_event_ring_depth']}/256 -> {'PASS' if l2_stall_ok else 'FAIL'}")
    print(f"  L3 full stall : l1_drop={st_l3['l1_drop_cnt']} l3_telem_drop={st_l3['l2_telem_drop_cnt']} "
          f"counts_and_flags_preserved={l3_stall_ok} -> {'PASS' if l3_stall_ok else 'FAIL'}")
    if not l2_stall_ok or not l3_stall_ok:
        all_ok = False

    # 4b. Full-stream FP32 vs Q16.16 histogram index error budget
    print("\n=== Full-Stream FP32 vs Q16.16 Index Error Budget ===")
    print(f"{'Condition':<20} {'dMCV(fL)':>10} {'dRDW(%)':>10} {'dMPV(fL)':>10}")
    err_rows = []
    for tag in ("normal", "microcytic", "macrocytic", "high_anisocytosis", "overlap_heavy"):
        c_sum = json.load(open(os.path.join(OUT_DIR, f"{tag}_host.json"), encoding="utf-8"))
        ev_rows = read_events_csv(os.path.join(OUT_DIR, f"{tag}_host.csv"))
        rbc_bins = [0] * 128
        plt_bins = [0] * 64
        for r in ev_rows:
            cid = int(r["class_id"])
            v = int(r["height_fl_q16"]) / 65536.0
            if cid == 0:
                rbc_bins[max(0, min(127, int(v) >> 1))] += 1
            elif cid == 1:
                plt_bins[max(0, min(63, int(v * 2.0)))] += 1
        rtot = sum(rbc_bins)
        mcv_fp = sum((2 * i + 1) * c for i, c in enumerate(rbc_bins)) / rtot if rtot else 0.0
        var_fp = sum(((2 * i + 1) - mcv_fp) ** 2 * c for i, c in enumerate(rbc_bins)) / rtot if rtot else 0.0
        rdw_fp = ((var_fp ** 0.5) / mcv_fp * 100.0) if mcv_fp > 0 else 0.0
        ptot = sum(plt_bins)
        mpv_fp = sum((i + 0.5) * 0.5 * c for i, c in enumerate(plt_bins)) / ptot if ptot else 0.0
        dm = abs(c_sum["mcv_fl_q16"] / 65536.0 - mcv_fp)
        dr = abs(c_sum["rdw_pct_q16"] / 65536.0 - rdw_fp)
        dp = abs(c_sum["mpv_fl_q16"] / 65536.0 - mpv_fp)
        print(f"{tag:<20} {dm:>10.5f} {dr:>10.5f} {dp:>10.5f}")
        err_rows.append({"tag": tag, "dmcv_fl": round(dm, 6), "drdw_pct": round(dr, 6), "dmpv_fl": round(dp, 6)})

    # 4c. Explicit CPU Load % table (80 MHz reference vs 160 MHz headroom)
    print("\n=== Estimated CPU Load % (from C++ Cortex-M4 CycleModel) ===")
    print(f"{'Condition':<18} {'Rate(ev/s)':>11} {'L1@80M':>8} {'L2@80M':>8} {'Tot@80M':>9} {'Tot@160M':>9}")
    cpu_rows = []
    for tag in ("normal", "high_count", "burst_20k"):
        cpp_s = json.load(open(os.path.join(OUT_DIR, f"{tag}_cpp.json"), encoding="utf-8"))
        dur_s = cpp_s["samples_processed"] / 5_000_000.0
        rate = cpp_s["total_events"] / dur_s
        l1_80 = (cpp_s["l1_cycles_per_sample_est"] / 16.0) * 100.0
        l2_80 = (cpp_s["l2_mean_cycles_est"] * rate / 80_000_000.0) * 100.0
        tot_80 = l1_80 + l2_80
        tot_160 = tot_80 * 0.5
        print(f"{tag:<18} {rate:>11.0f} {l1_80:>7.1f}% {l2_80:>7.1f}% {tot_80:>8.1f}% {tot_160:>8.1f}%")
        cpu_rows.append({
            "tag": tag, "rate_hz": round(rate, 1),
            "l1_pct_80mhz": round(l1_80, 2), "l2_pct_80mhz": round(l2_80, 2),
            "total_pct_80mhz": round(tot_80, 2), "total_pct_160mhz": round(tot_160, 2),
        })

    # 5. Summary
    print("\n=== Hard Constraints Summary (Host + C++ Model) ===")
    print(f"C-vs-C++ equivalence : {eq_pass}/{len(cases)}")
    print(f"Expected flag checks : {flag_pass}/{len(cases)}")
    print(f"UART CRC-16 frames   : {uart_total} total, {uart_bad} bad")
    print(f"Max L2 classify cyc  : {max_l2_cyc} cycles ({max_l2_cyc / 80.0:.2f} us @ 80 MHz, limit <= 1200 cyc / 15.0 us)")
    print(f"Peak L1 cyc/sample   : {max_l1_cps:.2f} cyc/sample (budget 16.0 @ 80 MHz, 32.0 @ 160 MHz)")
    print(f"Host data structs    : {comp_norm['fw_data_struct_bytes']} B (excl. RTOS stacks/MSP)")
    if max_l2_cyc > 1200:
        print("  [FAIL] Max L2 cycles exceeded 1,200!")
        all_ok = False

    summary = {
        "all_ok": all_ok,
        "equiv_pass": f"{eq_pass}/{len(cases)}",
        "flag_pass": f"{flag_pass}/{len(cases)}",
        "uart_total": uart_total,
        "uart_bad": uart_bad,
        "max_l2_cycles_est": max_l2_cyc,
        "max_l1_cycles_per_sample_est": max_l1_cps,
        "cases": report_cases,
        "baseline_vs_hybrid": comp_rows,
        "maf_sweep": maf_rows,
        "fp32_vs_q16_index_error": err_rows,
        "cpu_load": cpu_rows,
    }
    out_report = os.path.join("build", "testbench_report.json")
    with open(out_report, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"Report written to {out_report}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
