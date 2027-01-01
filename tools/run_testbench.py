#!/usr/bin/env python3
"""Automated HemoPulse test bench (PS 01).

Generates datasets, runs Host C firmware + C++ behavioural model, verifies:
  - 100% bit-exact C-vs-C++ equivalence (summary + histograms + per-event CSV)
  - Hybrid Q16.16 vs Classical Baseline accuracy & PLT recall/FP trade-off
  - MCV / RDW / MPV index errors & expected anomaly flags (incl. compound & progressive clog)
  - UART CRC-16/CCITT frame integrity, monotonic seq_no, HP_MSG_HISTOGRAM exact match,
    HP_MSG_LOG_DIGEST FNV-1a chain verification + 1-bit tamper rejection unit check
  - Coincidence correction evaluation vs ground-truth cell counts (sum n_cells)
  - Full-stream FP32 reference DSP vs Q16.16 per-event feature & index error budget
  - 5-seed randomized Monte Carlo domain-shift sweep
  - MAF filter tap sweep on low_count_high_noise AND tiny_plt_noisy (sigma=12)
  - Built-in self-test (BIST) and on-device bead gain calibration recovery
  - Burst (20k/s 100 ms) & forced L2/L3 stall zero-drop checks
  - Cycle-cost, CPU load %, and illustrative datasheet-based energy/pulse estimate
"""

from __future__ import annotations

import array
import csv
import json
import os
import random
import struct
import subprocess
import sys
from typing import Dict, List, Optional, Tuple

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pulse_gen  # noqa: E402
import train_classifier  # noqa: E402

HOST_BIN = os.path.join("build", "hemopulse_host")
MODEL_BIN = os.path.join("build", "hemopulse_model")
DATA_DIR = os.path.join("build", "datasets")
OUT_DIR = os.path.join("build", "results")

HP_MSG_SUMMARY = 0x01
HP_MSG_FLAGGED = 0x02
HP_MSG_HISTOGRAM = 0x03
HP_MSG_LOG_DIGEST = 0x04
HP_HIST_KIND_RBC = 0
HP_HIST_KIND_PLT = 1
HP_FNV1A_INIT = 2166136261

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


def fnv1a_update(h: int, data: bytes) -> int:
    for byte in data:
        h = ((h ^ byte) * 16777619) & 0xFFFFFFFF
    return h


def verify_uart_frames_bytes(raw: bytes) -> Dict:
    pos = 0
    frames = 0
    bad = 0
    prev_seq: Optional[int] = None
    rbc_hist: List[Optional[int]] = [None] * 128
    plt_hist: List[Optional[int]] = [None] * 64
    hist_chunks = 0
    rolling = HP_FNV1A_INIT
    counted_before_digest = 0
    last_seq_before_digest: Optional[int] = None
    digest_seen = False
    digest_ok = False
    summary_seen = False
    flagged_seen = 0

    while pos + 10 <= len(raw):
        if raw[pos] != 0xA5 or raw[pos + 1] != 0x5A:
            bad += 1
            pos += 1
            continue
        _ver, mtype, seq, plen = struct.unpack_from("<BBHH", raw, pos + 2)
        end = pos + 8 + plen + 2
        if end > len(raw):
            bad += 1
            break
        body = raw[pos + 2:pos + 8 + plen]
        payload = raw[pos + 8:pos + 8 + plen]
        got_crc = struct.unpack_from("<H", raw, pos + 8 + plen)[0]
        if got_crc != crc16_ccitt(body):
            bad += 1
        if prev_seq is not None and seq != ((prev_seq + 1) & 0xFFFF):
            bad += 1

        if mtype == HP_MSG_SUMMARY:
            summary_seen = True
        elif mtype == HP_MSG_FLAGGED:
            if plen != 24:
                bad += 1
            flagged_seen += 1
        elif mtype == HP_MSG_HISTOGRAM:
            if plen != 132:
                bad += 1
            else:
                kind, bin_off, bin_cnt, total_bins = struct.unpack_from("<BBBB", payload, 0)
                bins = struct.unpack_from("<32I", payload, 4)
                hist_chunks += 1
                if kind == HP_HIST_KIND_RBC and total_bins == 128 and bin_off + bin_cnt <= 128:
                    for k in range(bin_cnt):
                        rbc_hist[bin_off + k] = bins[k]
                elif kind == HP_HIST_KIND_PLT and total_bins == 64 and bin_off + bin_cnt <= 64:
                    for k in range(bin_cnt):
                        plt_hist[bin_off + k] = bins[k]
                else:
                    bad += 1
        elif mtype == HP_MSG_LOG_DIGEST:
            if plen != 12:
                bad += 1
            else:
                f_cnt, r_hash, last_seq, _res = struct.unpack_from("<IIHH", payload, 0)
                digest_seen = True
                digest_ok = (
                    f_cnt == counted_before_digest
                    and r_hash == rolling
                    and (last_seq_before_digest is None or last_seq == last_seq_before_digest)
                )
                if not digest_ok:
                    bad += 1

        if mtype != HP_MSG_LOG_DIGEST:
            rolling = fnv1a_update(rolling, raw[pos:end])
            counted_before_digest += 1
            last_seq_before_digest = seq

        prev_seq = seq
        frames += 1
        pos = end

    if pos != len(raw):
        bad += 1

    return {
        "frames": frames,
        "bad": bad,
        "summary_seen": summary_seen,
        "flagged_seen": flagged_seen,
        "hist_chunks": hist_chunks,
        "rbc_hist": rbc_hist if all(v is not None for v in rbc_hist) else None,
        "plt_hist": plt_hist if all(v is not None for v in plt_hist) else None,
        "digest_seen": digest_seen,
        "digest_ok": digest_ok,
    }


def verify_uart_frames(path: str, host_sum: Optional[Dict] = None) -> Tuple[int, int, Dict]:
    if not os.path.exists(path):
        return 0, 0, {"frames": 0, "bad": 0}
    raw = open(path, "rb").read()
    info = verify_uart_frames_bytes(raw)
    bad = info["bad"]
    if host_sum is not None:
        if "rbc_hist" in host_sum and info["rbc_hist"] is not None:
            if info["rbc_hist"] != host_sum["rbc_hist"]:
                bad += 1
                info["hist_match"] = False
        if "plt_hist" in host_sum and info["plt_hist"] is not None:
            if info["plt_hist"] != host_sum["plt_hist"]:
                bad += 1
                info["hist_match"] = False
        if info["rbc_hist"] is not None and info["plt_hist"] is not None and "hist_match" not in info:
            info["hist_match"] = (
                info["rbc_hist"] == host_sum.get("rbc_hist")
                and info["plt_hist"] == host_sum.get("plt_hist")
            )
            if not info["hist_match"]:
                bad += 1
        if info["hist_chunks"] == 0:
            info["hist_match"] = False
            bad += 1
        if not info["digest_seen"] or not info["digest_ok"]:
            bad += 1
    info["bad"] = bad
    return info["frames"], bad, info


def test_uart_tamper_rejection(uart_path: str) -> bool:
    if not os.path.exists(uart_path):
        return False
    raw = bytearray(open(uart_path, "rb").read())
    if len(raw) < 32:
        return False
    # Flip 1 bit inside the first frame's payload
    raw[12] ^= 0x01
    res = verify_uart_frames_bytes(bytes(raw))
    return (res["bad"] > 0) or (not res["digest_ok"])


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
    if "inv_gain_fl_per_cnt_q16" in c_sum and "inv_gain_fl_per_cnt_q16" in cpp_sum:
        if c_sum["inv_gain_fl_per_cnt_q16"] != cpp_sum["inv_gain_fl_per_cnt_q16"]:
            return False, (
                f"inv_gain mismatch: host={c_sum['inv_gain_fl_per_cnt_q16']} "
                f"cpp={cpp_sum['inv_gain_fl_per_cnt_q16']}"
            )
    if "rbc_hist" in c_sum and "rbc_hist" in cpp_sum:
        if c_sum["rbc_hist"] != cpp_sum["rbc_hist"]:
            diffs = [i for i, (a, b) in enumerate(zip(c_sum["rbc_hist"], cpp_sum["rbc_hist"])) if a != b]
            return False, f"rbc_hist mismatch at bins {diffs[:8]}"
    if "plt_hist" in c_sum and "plt_hist" in cpp_sum:
        if c_sum["plt_hist"] != cpp_sum["plt_hist"]:
            diffs = [i for i, (a, b) in enumerate(zip(c_sum["plt_hist"], cpp_sum["plt_hist"])) if a != b]
            return False, f"plt_hist mismatch at bins {diffs[:8]}"
    c_rows = read_events_csv(c_csv)
    cpp_rows = read_events_csv(cpp_csv)
    if len(c_rows) != len(cpp_rows):
        return False, f"event count mismatch: host={len(c_rows)} cpp={len(cpp_rows)}"
    for i, (r1, r2) in enumerate(zip(c_rows, cpp_rows)):
        if r1 != r2:
            return False, f"event #{i} mismatch: host={r1} cpp={r2}"
    return True, "exact match"


def score_events(meta: Dict, ev_rows: List[Dict[str, str]]) -> Dict:
    """Match detected events to ground truth by nearest ts_start within 180 samples (36 us).

    Handles `true_class == "UNKNOWN"` honestly: predicting UNKNOWN on UNKNOWN truth counts
    as correct abstention instead of uncounted / 0.0%.
    """
    truths = meta["events"]
    used = set()
    correct = 0
    matched = 0
    abstained = 0
    unknown_true = sum(1 for t in truths if t["true_class"] == "UNKNOWN")
    unknown_abstained = 0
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
            if tc == "UNKNOWN":
                correct += 1
                unknown_abstained += 1
            elif is_ovl:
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

    non_unk_abstained = abstained - unknown_abstained
    acc_sel = (correct / max(1, matched - non_unk_abstained)) * 100.0
    plt_rec = (plt_hit / max(1, plt_true)) * 100.0 if plt_true else 100.0
    ovl_acc = (ovl_ok / max(1, ovl_tot - ovl_abs)) * 100.0 if ovl_tot else 100.0
    return {
        "true_total": len(truths),
        "detected": len(ev_rows),
        "matched": matched,
        "abstained": abstained,
        "unknown_true": unknown_true,
        "unknown_abstained": unknown_abstained,
        "selective_acc_pct": round(acc_sel, 2),
        "plt_true": plt_true,
        "plt_hit": plt_hit,
        "plt_fp": plt_fp,
        "plt_recall_pct": round(plt_rec, 2),
        "ovl_total": ovl_tot,
        "ovl_abstained": ovl_abs,
        "ovl_selective_acc_pct": round(ovl_acc, 2),
    }


def true_cell_counts(meta: Dict) -> Tuple[int, int, int]:
    """Return (true_rbc_cells, true_plt_cells, true_total_cells) expanding COINCIDENT subtypes."""
    if "true_rbc_cells" in meta and "true_plt_cells" in meta:
        return int(meta["true_rbc_cells"]), int(meta["true_plt_cells"]), int(meta["true_total_cells"])
    rbc_c = 0
    plt_c = 0
    tot_c = 0
    for t in meta["events"]:
        nc = int(t.get("n_cells", 1))
        tot_c += nc
        tc = t["true_class"]
        if tc in ("RBC", "OFF_AXIS"):
            rbc_c += 1
        elif tc == "PLT":
            plt_c += 1
        elif tc == "COINCIDENT":
            parts = t.get("subtype", "").split("+")
            for p in parts:
                if p == "RBC":
                    rbc_c += 1
                elif p == "PLT":
                    plt_c += 1
    return rbc_c, plt_c, tot_c


def run_case(
    tag: str,
    bin_path: str,
    extra_host: List[str] | None = None,
    extra_model: List[str] | None = None,
    run_model: bool = True,
) -> Tuple[Dict, Dict | None, str, str, str]:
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

    # 1. Core condition suite (exclude bead_cal from RBC-indices loop; run it in Section 7)
    cases: List[Tuple[str, pulse_gen.StreamSpec]] = []
    for cond in pulse_gen.ALL_CONDITIONS:
        if cond == "bead_cal":
            continue
        dur = 0.10 if cond in ("burst_20k", "sustained_10k") else 0.05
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
    max_l1_awd1_cps = 0.0
    report_cases = []
    saved_hists: Dict[str, Dict[str, List[int]]] = {}

    print(f"{'Condition':<32} {'Ev(T/D)':>9} {'Det%':>6} {'SelAcc':>7} {'PLT_R':>6} {'MCV_e':>6} {'RDW_e':>6} {'Eq':>4} {'Flags':<28}")
    print("-" * 124)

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

        uf, ub, uinfo = verify_uart_frames(uart_bin, host_sum=c_sum)
        uart_total += uf
        uart_bad += ub
        if ub > 0:
            all_ok = False
            print(f"  [UART FAIL] {tag}: bad={ub} hist_match={uinfo.get('hist_match')} "
                  f"digest_seen={uinfo.get('digest_seen')} digest_ok={uinfo.get('digest_ok')}")

        if tag in ("normal", "microcytic", "macrocytic"):
            saved_hists[tag] = {
                "rbc_hist": c_sum.get("rbc_hist", cpp_sum.get("rbc_hist", [])),
                "plt_hist": c_sum.get("plt_hist", cpp_sum.get("plt_hist", [])),
            }

        ev_rows = read_events_csv(c_csv)
        sc = score_events(meta, ev_rows)

        got_flags = decode_flags(c_sum["active_flags"])
        exp_flags = list(meta["expected_flags"])
        if tag == "adc_sat":
            exp_flags = ["ADC_SAT_CH1", "AUTO_GAIN_REDUCE"]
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
        max_l1_awd1_cps = max(max_l1_awd1_cps, cpp_sum.get("l1_awd1_cycles_per_sample_est", 0.0))

        flag_str = ",".join(got_flags) if got_flags else "-"
        if missing_flags:
            flag_str += f" [MISS:{','.join(missing_flags)}]"
        det_pct = (sc["matched"] / max(1, sc["true_total"])) * 100.0 if sc["true_total"] > 0 else 100.0
        print(f"{tag:<32} {sc['true_total']:>4}/{sc['detected']:<4} {det_pct:>5.1f}% "
              f"{sc['selective_acc_pct']:>6.1f}% {sc['plt_recall_pct']:>5.1f}% "
              f"{mcv_err:>6.2f} {rdw_err:>6.2f} {'OK' if eq_ok else 'NO':>4} {flag_str}")

        if tag in ("ch1_fault", "midrun_ch1_disconnect"):
            rbc_h = c_sum.get("rbc_hist")
            plt_h = c_sum.get("plt_hist")
            h_bad = (rbc_h is None or plt_h is None or sum(rbc_h) != 0 or sum(plt_h) != 0)
            if (
                c_sum["rbc_count"] != 0
                or c_sum["plt_count"] != 0
                or c_sum["rbc_count_corrected"] != 0
                or c_sum["plt_count_corrected"] != 0
                or h_bad
            ):
                print(
                    f"  [FAIL] {tag} did not zero all counts/histograms! "
                    f"rbc={c_sum['rbc_count']} plt={c_sum['plt_count']} "
                    f"rbc_cor={c_sum['rbc_count_corrected']} plt_cor={c_sum['plt_count_corrected']} "
                    f"sum_rbc_hist={sum(rbc_h) if rbc_h is not None else 'MISSING'} "
                    f"sum_plt_hist={sum(plt_h) if plt_h is not None else 'MISSING'}"
                )
                all_ok = False
        if tag == "ambiguous_overlap":
            unk_rows = [r for r in ev_rows if int(r["class_id"]) == 4]
            bad_unk = [r for r in unk_rows if int(r["confidence_q8"]) >= 160 or (int(r["feature_mask"]) & (1 << 8)) == 0]
            if c_sum["unknown_count"] == 0 or bad_unk:
                print(f"  [FAIL] ambiguous_overlap: unknown={c_sum['unknown_count']} bad_unk={len(bad_unk)}")
                all_ok = False
            else:
                avg_c = sum(int(r["confidence_q8"]) for r in unk_rows) / len(unk_rows) / 2.55
                print(f"  [INFO] ambiguous_overlap: {len(unk_rows)}/{sc['matched']} UNKNOWN "
                      f"({sc['unknown_abstained']/max(1,sc['matched'])*100:.1f}%), mean conf={avg_c:.1f}%, margin-low flag=OK")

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
            "l1_awd1_cycles_per_sample_est": cpp_sum.get("l1_awd1_cycles_per_sample_est", 0.0),
            "l1_awd1_quiet_half_frac": cpp_sum.get("l1_awd1_quiet_half_frac", 0.0),
            "l2_mean_cycles_est": cpp_sum["l2_mean_cycles_est"],
            "l2_max_cycles_est": cpp_sum["l2_max_cycles_est"],
            "est_energy_nj_per_pulse": cpp_sum.get("est_energy_nj_per_pulse_ldo", cpp_sum.get("est_energy_nj_per_pulse", 0.0)),
            "est_energy_nj_per_pulse_ldo": cpp_sum.get("est_energy_nj_per_pulse_ldo", 0.0),
            "est_energy_nj_per_pulse_smps": cpp_sum.get("est_energy_nj_per_pulse_smps", 0.0),
            "uart_frames": uf,
            "uart_bad": ub,
            "uart_hist_match": uinfo.get("hist_match", False),
            "uart_digest_ok": uinfo.get("digest_ok", False),
        })

    # Tamper-evidence 1-bit flip assertion
    tamper_ok = test_uart_tamper_rejection(os.path.join(OUT_DIR, "normal_uart.bin"))
    print(f"\nUART 1-bit flip tamper rejection test: {'PASS' if tamper_ok else 'FAIL'}")
    if not tamper_ok:
        all_ok = False

    # 2. Baseline vs Hybrid comparison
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
        comp_rows.append({"tag": tag, "baseline": bs, "hybrid": hs, "mcv_err_base": round(bm, 3), "mcv_err_hyb": round(hm, 3)})

    # 3. 5-seed randomized Monte Carlo domain_shift sweep
    print("\n=== 5-Seed Monte Carlo Domain-Shift Sweep ===")
    print(f"{'Seed':>5} {'Gain':>6} {'Noise':>6} {'BaseOff':>8} {'ScShift':>8} {'BaseAcc':>8} {'HybAcc':>8} {'MCV_e(B/H)':>12} {'Eq':>4}")
    mc_rng = random.Random(2026)
    mc_rows = []
    for seed in (101, 202, 303, 404, 505):
        gain_mult = mc_rng.uniform(0.90, 1.12)
        noise_lv = mc_rng.choice(["low", "med", "high"])
        bl_off = mc_rng.uniform(-20.0, 60.0)
        sc_shift = mc_rng.uniform(-0.05, 0.05)
        rbc_mu = mc_rng.uniform(84.0, 96.0)
        plt_mu = mc_rng.uniform(7.5, 11.5)
        spec = pulse_gen.make_condition_spec(
            "domain_shift", noise_level=noise_lv, conc_level="nom", seed=seed, duration_s=0.05,
            gain_override=pulse_gen.NOMINAL_GAIN_COUNTS_PER_FL * gain_mult,
        )
        spec.seed = seed
        spec.baseline_offset = bl_off
        spec.scatter_shift = sc_shift
        spec.rbc_mean_fl = rbc_mu
        spec.plt_mean_fl = plt_mu
        tag = f"domain_shift_mc_{seed}"
        bin_path, json_path = pulse_gen.write_stream(os.path.join(DATA_DIR, tag), spec)
        meta = json.load(open(json_path, encoding="utf-8"))
        c_sum, cpp_sum, c_csv, cpp_csv, _ = run_case(tag, bin_path)
        eq_ok, _ = compare_c_vs_cpp(c_sum, cpp_sum, c_csv, cpp_csv)
        if not eq_ok:
            all_ok = False
        b_sum, _, b_csv, _, _ = run_case(f"{tag}_base", bin_path, extra_host=["--baseline-mode"], run_model=False)
        bs = score_events(meta, read_events_csv(b_csv))
        hs = score_events(meta, read_events_csv(c_csv))
        bm = abs(b_sum["mcv_fl_q16"] / 65536.0 - meta["true_mcv_fl"])
        hm = abs(c_sum["mcv_fl_q16"] / 65536.0 - meta["true_mcv_fl"])
        print(f"{seed:>5} {gain_mult:>5.2f}x {noise_lv:>6} {bl_off:>8.1f} {sc_shift:>+8.3f} "
              f"{bs['selective_acc_pct']:>7.1f}% {hs['selective_acc_pct']:>7.1f}% {bm:>5.2f}/{hm:<6.2f} {'OK' if eq_ok else 'NO':>4}")
        mc_rows.append({
            "seed": seed, "gain_mult": round(gain_mult, 3), "noise": noise_lv,
            "baseline_offset": round(bl_off, 2), "scatter_shift": round(sc_shift, 4),
            "rbc_mean_fl": round(rbc_mu, 2), "plt_mean_fl": round(plt_mu, 2),
            "equiv": eq_ok, "baseline_acc": bs["selective_acc_pct"],
            "hybrid_acc": hs["selective_acc_pct"], "mcv_err_base": round(bm, 3), "mcv_err_hyb": round(hm, 3),
        })

    # 4. Coincidence correction evaluation table
    print("\n=== Coincidence Correction vs Ground-Truth Cell Counts ===")
    print(f"{'Condition':<30} {'TrueRBC':>8} {'RawRBC':>7} {'CorRBC':>7} {'RawErr%':>8} {'CorErr%':>8} {'Loss%':>6}")
    coinc_rows = []
    for tag in ("normal", "high_count", "sustained_10k", "very_high_conc", "burst_20k", "compound_high_conc_clog_macro"):
        meta = json.load(open(os.path.join(DATA_DIR, f"{tag}.json"), encoding="utf-8"))
        c_sum = json.load(open(os.path.join(OUT_DIR, f"{tag}_host.json"), encoding="utf-8"))
        true_rbc, true_plt, true_cells = true_cell_counts(meta)
        raw_rbc = c_sum["rbc_count"]
        cor_rbc = c_sum["rbc_count_corrected"]
        raw_plt = c_sum["plt_count"]
        cor_plt = c_sum["plt_count_corrected"]
        raw_err = (raw_rbc - true_rbc) / max(1, true_rbc) * 100.0
        cor_err = (cor_rbc - true_rbc) / max(1, true_rbc) * 100.0
        loss_pct = c_sum["coinc_loss_pct_q16"] / 65536.0
        print(f"{tag:<30} {true_rbc:>8} {raw_rbc:>7} {cor_rbc:>7} {raw_err:>+7.1f}% {cor_err:>+7.1f}% {loss_pct:>5.1f}%")
        coinc_rows.append({
            "tag": tag, "true_total_cells": true_cells,
            "true_rbc_cells": true_rbc, "rbc_raw": raw_rbc, "rbc_corrected": cor_rbc,
            "rbc_raw_err_pct": round(raw_err, 2), "rbc_corr_err_pct": round(cor_err, 2),
            "true_plt_cells": true_plt, "plt_raw": raw_plt, "plt_corrected": cor_plt,
            "coinc_loss_pct": round(loss_pct, 2),
        })

    # 5. MAF tap trade-off sweeps (low_count_high_noise AND tiny_plt_noisy)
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

    print("\n=== MAF Filter Tap Sweep (tiny_plt_noisy: 2.5-6.0 fL, sigma=12) ===")
    print(f"{'Taps':>5} {'Detected':>9} {'PLT_Recall':>11} {'PLT_FP':>7}")
    maf_noisy_bin = os.path.join(DATA_DIR, "tiny_plt_noisy.bin")
    maf_noisy_meta = json.load(open(os.path.join(DATA_DIR, "tiny_plt_noisy.json"), encoding="utf-8"))
    maf_noisy_rows = []
    for taps in (1, 2, 4, 8):
        _, _, m_csv, _, _ = run_case(f"maf_noisy_{taps}", maf_noisy_bin, extra_host=["--maf-taps", str(taps)], run_model=False)
        ms = score_events(maf_noisy_meta, read_events_csv(m_csv))
        print(f"{taps:>5} {ms['detected']:>9} {ms['plt_recall_pct']:>10.1f}% {ms['plt_fp']:>7}")
        maf_noisy_rows.append({"taps": taps, "score": ms})

    # 6. Burst & Stall stress checks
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

    # 7. BIST & On-Device Bead Calibration checks
    print("\n=== BIST & On-Device Bead Gain Calibration ===")
    bist_proc = subprocess.run([HOST_BIN, "--bist"], capture_output=True, text=True)
    bist_ok = (bist_proc.returncode == 0)
    print(f"BIST (`{HOST_BIN} --bist`): rc={bist_proc.returncode} -> {'PASS' if bist_ok else 'FAIL'}")
    if bist_proc.stdout.strip():
        print(f"  stdout: {bist_proc.stdout.strip()}")
    if not bist_ok:
        all_ok = False

    bead_spec = pulse_gen.make_condition_spec("bead_cal", seed=42, duration_s=0.05)
    bead_bin, _ = pulse_gen.write_stream(os.path.join(DATA_DIR, "bead_cal"), bead_spec)
    g115_spec = pulse_gen.make_condition_spec("normal", seed=99, duration_s=0.05, gain_override=11.5)
    g115_bin, g115_json = pulse_gen.write_stream(os.path.join(DATA_DIR, "domain_shift_gain115"), g115_spec)
    g115_meta = json.load(open(g115_json, encoding="utf-8"))

    uncal_sum, _, _, _, _ = run_case("bead_test_uncal", g115_bin, run_model=False)
    cal_sum, _, cal_csv, _, _ = run_case("bead_test_cal", g115_bin, extra_host=["--cal-bead", bead_bin], run_model=False)
    cal_gain = cal_sum.get("inv_gain_fl_per_cnt_q16", 0)
    _, cpp_cal_sum, _, cpp_cal_csv, _ = run_case(
        "bead_test_cal_eq", g115_bin, extra_host=["--cal-bead", bead_bin],
        extra_model=["--inv-gain-q16", str(cal_gain)], run_model=True,
    )
    cal_eq_ok, cal_eq_msg = compare_c_vs_cpp(cal_sum, cpp_cal_sum, cal_csv, cpp_cal_csv)
    mcv_uncal = uncal_sum["mcv_fl_q16"] / 65536.0
    mcv_cal = cal_sum["mcv_fl_q16"] / 65536.0
    mcv_err_uncal = abs(mcv_uncal - g115_meta["true_mcv_fl"])
    mcv_err_cal = abs(mcv_cal - g115_meta["true_mcv_fl"])
    cal_flag_set = (cal_sum["active_flags"] & (1 << 17)) != 0
    bead_ok = cal_flag_set and (mcv_err_cal < mcv_err_uncal * 0.25) and (mcv_err_cal < 2.5) and cal_eq_ok
    print(f"Bead cal (gain 1.15x): true_MCV={g115_meta['true_mcv_fl']:.2f} fL | "
          f"uncal={mcv_uncal:.2f} (err {mcv_err_uncal:.2f}) -> cal={mcv_cal:.2f} (err {mcv_err_cal:.2f}) | "
          f"inv_gain_q16={cal_gain} cal_flag={cal_flag_set} eq={cal_eq_ok} -> {'PASS' if bead_ok else 'FAIL'}")
    if not cal_eq_ok:
        print(f"  [EQUIV FAIL] bead_cal: {cal_eq_msg}")
    if not bead_ok:
        all_ok = False

    # 8. Full-stream FP32 reference DSP vs Q16.16 feature & index error budget
    print("\n=== Full-Stream FP32 Reference vs Q16.16 Error Budget ===")
    print(f"{'Condition':<20} {'dH(fL)':>8} {'dWeff(us)':>10} {'dFF':>8} {'dSR':>8} {'Split':>6} {'dMCV(fL)':>9} {'dRDW(%)':>9} {'dMPV(fL)':>9}")
    err_rows = []
    fp32_vs_q16_rows = []
    for tag in ("normal", "microcytic", "macrocytic", "high_anisocytosis", "overlap_heavy"):
        bin_path = os.path.join(DATA_DIR, f"{tag}.bin")
        c_sum = json.load(open(os.path.join(OUT_DIR, f"{tag}_host.json"), encoding="utf-8"))
        ev_rows = read_events_csv(os.path.join(OUT_DIR, f"{tag}_host.csv"))

        # Independent FP32 DSP over raw .bin waveform
        raw_arr = array.array("H")
        raw_arr.fromfile(open(bin_path, "rb"), os.path.getsize(bin_path) // 2)
        fp_pulses = train_classifier.extract_waveform_features_fp32(raw_arr)
        fp_by_ts = {int(p["ts_start"]): p for p in fp_pulses}

        max_dh = max_dw = max_dff = max_dsr = 0.0
        matched_f = 0
        split_f = 0
        for r in ev_rows:
            ts = int(r["ts_start"])
            # allow +/- 4 sample jitter between integer MAD threshold and FP32 MAD threshold
            p = fp_by_ts.get(ts)
            if p is None:
                for dt in (-1, 1, -2, 2, -3, 3, -4, 4):
                    if (ts + dt) in fp_by_ts:
                        p = fp_by_ts[ts + dt]
                        break
            if p is None:
                continue
            if abs(int(r["width_samples"]) - int(round(p["width_samples"]))) > 2:
                split_f += 1
                continue
            matched_f += 1
            max_dh = max(max_dh, abs(int(r["height_fl_q16"]) / 65536.0 - p["height_fl"]))
            max_dw = max(max_dw, abs(int(r["weff_us_q16"]) / 65536.0 - p["weff_us"]))
            max_dff = max(max_dff, abs(int(r["form_factor_q16"]) / 65536.0 - p["form_factor"]))
            max_dsr = max(max_dsr, abs(int(r["scatter_ratio_q16"]) / 65536.0 - p["scatter_ratio"]))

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
        print(f"{tag:<20} {max_dh:>8.4f} {max_dw:>10.4f} {max_dff:>8.5f} {max_dsr:>8.5f} "
              f"{split_f:>6d} {dm:>9.5f} {dr:>9.5f} {dp:>9.5f}")
        err_rows.append({"tag": tag, "dmcv_fl": round(dm, 6), "drdw_pct": round(dr, 6), "dmpv_fl": round(dp, 6)})
        fp32_vs_q16_rows.append({
            "tag": tag, "matched_events": matched_f, "boundary_splits": split_f,
            "max_dh_fl": round(max_dh, 5), "max_dweff_us": round(max_dw, 5),
            "max_dff": round(max_dff, 6), "max_dsr": round(max_dsr, 6),
            "dmcv_fl": round(dm, 6), "drdw_pct": round(dr, 6), "dmpv_fl": round(dp, 6),
        })

    # 9. End-to-end STM32L4 ADC_AWD1 watchdog capture path check (incl. 2.0-2.4 fL PLTs)
    print("\n=== End-to-End ADC_AWD1 Watchdog Path Verification ===")
    tiny_spec = pulse_gen.make_condition_spec("low_count", "low", "low", seed=314, duration_s=0.05)
    tiny_spec.rbc_frac = 0.0
    tiny_spec.overlap_frac = 0.0
    tiny_spec.off_axis_frac = 0.0
    tiny_spec.plt_mean_fl = 2.2
    tiny_spec.plt_std_fl = 0.15
    tiny_spec.plt_min_fl = 2.0
    tiny_spec.plt_max_fl = 2.4
    tiny_bin, tiny_json = pulse_gen.write_stream(os.path.join(DATA_DIR, "tiny_plt_2fl_awd"), tiny_spec)
    tiny_meta = json.load(open(tiny_json, encoding="utf-8"))
    awd_ok = True
    for awd_tag in ("normal", "sustained_10k", "burst_20k", "ch1_fault", "tiny_plt_2fl_awd"):
        bp = os.path.join(DATA_DIR, f"{awd_tag}.bin")
        awd_sum, _, awd_csv, _, _ = run_case(f"{awd_tag}_awd1", bp, extra_host=["--use-awd1"], run_model=False)
        if awd_tag == "ch1_fault":
            ok_c = (awd_sum["active_flags"] & (1 << 9)) != 0 and awd_sum["rbc_count"] == 0
            print(f"  AWD1 {awd_tag:<16}: awd_irq={awd_sum['awd_irq_cnt']:>4} ch1_fault_ok={ok_c}")
            if not ok_c:
                awd_ok = False
        elif awd_tag == "tiny_plt_2fl_awd":
            tsc = score_events(tiny_meta, read_events_csv(awd_csv))
            ok_c = tsc["plt_recall_pct"] >= 85.0
            print(f"  AWD1 {awd_tag:<16}: ev={tsc['true_total']}/{tsc['detected']} PLT_R={tsc['plt_recall_pct']:.1f}% awd_irq={awd_sum['awd_irq_cnt']}")
            if not ok_c:
                awd_ok = False
        else:
            ref_sum = json.load(open(os.path.join(OUT_DIR, f"{awd_tag}_host.json"), encoding="utf-8"))
            ok_c = (awd_sum["rbc_count"] == ref_sum["rbc_count"] and awd_sum["plt_count"] == ref_sum["plt_count"])
            print(f"  AWD1 {awd_tag:<16}: rbc={awd_sum['rbc_count']}/{ref_sum['rbc_count']} plt={awd_sum['plt_count']}/{ref_sum['plt_count']} awd_irq={awd_sum['awd_irq_cnt']} quiet={awd_sum['awd_quiet_halves']} ok={ok_c}")
            if not ok_c:
                awd_ok = False
    if not awd_ok:
        all_ok = False

    # 10. Explicit STM32L476RG @ 80 MHz CPU Load % & Energy/Pulse table (Polling vs ADC_AWD1)
    print("\n=== Estimated STM32L476RG @ 80 MHz CPU Load % & Energy/Pulse (Fast-Scan vs ADC_AWD1) ===")
    print(f"{'Condition':<14} {'Rate(ev/s)':>10} {'Scan@80M':>9} {'AWD1_L1':>8} {'L2@80M':>7} {'AWD1_Tot@80M':>13} {'E_LDO(nJ)':>10} {'E_SMPS(nJ)':>11}")
    cpu_rows = []
    for tag in ("normal", "high_count", "sustained_10k", "burst_20k"):
        cpp_s = json.load(open(os.path.join(OUT_DIR, f"{tag}_cpp.json"), encoding="utf-8"))
        dur_s = cpp_s["samples_processed"] / 5_000_000.0
        rate = cpp_s["total_events"] / dur_s
        poll_80 = (cpp_s["l1_cycles_per_sample_est"] / 16.0) * 100.0
        awd1_l1_80 = (cpp_s["l1_awd1_cycles_per_sample_est"] / 16.0) * 100.0
        l2_80 = (cpp_s["l2_mean_cycles_est"] * rate / 80_000_000.0) * 100.0
        awd1_tot_80 = awd1_l1_80 + l2_80
        quiet_frac = cpp_s.get("l1_awd1_quiet_half_frac", 0.0)
        e_ldo_l2 = cpp_s.get("est_energy_nj_per_pulse_ldo", 0.0)
        e_smps_l2 = cpp_s.get("est_energy_nj_per_pulse_smps", 0.0)
        e_ldo_tot = cpp_s.get("est_total_energy_nj_per_pulse_ldo", 0.0)
        e_smps_tot = cpp_s.get("est_total_energy_nj_per_pulse_smps", 0.0)
        print(f"{tag:<14} {rate:>10.0f} {poll_80:>8.1f}% {awd1_l1_80:>7.1f}% {l2_80:>6.2f}% "
              f"{awd1_tot_80:>12.1f}% {e_ldo_l2:>10.2f} {e_smps_l2:>11.2f}")
        cpu_rows.append({
            "tag": tag,
            "rate_hz": round(rate, 1),
            "poll_pct_80mhz": round(poll_80, 2),
            "awd1_l1_pct_80mhz": round(awd1_l1_80, 2),
            "l2_pct_80mhz": round(l2_80, 2),
            "awd1_total_pct_80mhz": round(awd1_tot_80, 2),
            "quiet_half_frac": round(quiet_frac, 4),
            "e_ldo_nj_l2": round(e_ldo_l2, 2),
            "e_smps_nj_l2": round(e_smps_l2, 2),
            "e_ldo_nj_total": round(e_ldo_tot, 2),
            "e_smps_nj_total": round(e_smps_tot, 2),
            "l1_pct_80mhz": round(awd1_l1_80, 2),
            "total_pct_80mhz": round(awd1_tot_80, 2),
            "est_energy_nj_per_pulse": round(e_ldo_l2, 2),
        })

    # 10. Summary
    print("\n=== Hard Constraints Summary (Host + C++ Model) ===")
    print(f"C-vs-C++ equivalence : {eq_pass}/{len(cases)}")
    print(f"Expected flag checks : {flag_pass}/{len(cases)}")
    print(f"UART CRC-16/FNV-1a   : {uart_total} total frames, {uart_bad} bad, tamper_reject={'PASS' if tamper_ok else 'FAIL'}")
    print(f"Max L2 classify cyc  : {max_l2_cyc} cycles ({max_l2_cyc / 80.0:.2f} us @ 80 MHz, limit <= 1200 cyc / 15.0 us)")
    print(f"Peak L1 cyc/sample   : {max_l1_cps:.2f} polling / {max_l1_awd1_cps:.2f} AWD1 (budget 16.0 @ STM32L476RG 80 MHz)")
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
        "uart_tamper_test_ok": tamper_ok,
        "max_l2_cycles_est": max_l2_cyc,
        "max_l1_cycles_per_sample_est": max_l1_cps,
        "max_l1_awd1_cycles_per_sample_est": max_l1_awd1_cps,
        "cases": report_cases,
        "histograms": saved_hists,
        "baseline_vs_hybrid": comp_rows,
        "domain_shift_mc": mc_rows,
        "coinc_correction": coinc_rows,
        "maf_sweep": maf_rows,
        "maf_sweep_noisy": maf_noisy_rows,
        "fp32_vs_q16": fp32_vs_q16_rows,
        "fp32_vs_q16_index_error": err_rows,
        "cpu_load": cpu_rows,
        "bist": {"passed": bist_ok, "returncode": bist_proc.returncode, "stdout": bist_proc.stdout.strip()},
        "bead_cal": {
            "passed": bead_ok,
            "true_mcv_fl": g115_meta["true_mcv_fl"],
            "mcv_uncal_fl": round(mcv_uncal, 3),
            "mcv_cal_fl": round(mcv_cal, 3),
            "mcv_err_uncal_fl": round(mcv_err_uncal, 3),
            "mcv_err_cal_fl": round(mcv_err_cal, 3),
            "inv_gain_fl_per_cnt_q16": cal_gain,
            "calibrated_flag_set": cal_flag_set,
            "equiv_ok": cal_eq_ok,
        },
        "burst_stall": {
            "burst_true_events": burst_meta["true_total_events"],
            "l2_stall_ok": l2_stall_ok,
            "l2_stall_drop_cnt": st_l2["l1_drop_cnt"],
            "l2_stall_max_ring_depth": st_l2["max_event_ring_depth"],
            "l3_stall_ok": l3_stall_ok,
            "l3_telem_drop_cnt": st_l3["l2_telem_drop_cnt"],
        },
    }
    out_report = os.path.join("build", "testbench_report.json")
    with open(out_report, "w", encoding="utf-8") as f:
        json.dump(summary, f, indent=2)
    print(f"Report written to {out_report}")
    return 0 if all_ok else 1


if __name__ == "__main__":
    sys.exit(main())
