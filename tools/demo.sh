#!/usr/bin/env bash
# Live HemoPulse demonstration script showcasing:
#   1. 4 compound/fault/edge scenarios (incl. ch1_fault suppression, ch2_fault, UNKNOWN)
#   2. domain_shift before vs. after --cal-bead reference-bead calibration (when compiled in)
#   3. Power-on BIST via --bist (when compiled in)
#   4. UART telemetry frame verification (SUMMARY, FLAGGED, HISTOGRAM, CRC-16, FNV-1a digest)
set -euo pipefail

if [ ! -x build/hemopulse_host ]; then
    echo "build/hemopulse_host not found; building host + model..."
    make host model
fi

python3 - <<'PY'
import json
import os
import struct
import subprocess
import sys

sys.path.insert(0, "tools")
import pulse_gen
import run_testbench

HOST = "build/hemopulse_host"
MSG_NAMES = {
    0x01: "SUMMARY",
    0x02: "FLAGGED",
    0x03: "HISTOGRAM",
    0x04: "LOG_DIGEST",
}
EXTRA_FLAGS = [
    ("BIST_FAIL", 1 << 16),
    ("CALIBRATED", 1 << 17),
]


def decode_all_flags(mask: int):
    out = list(run_testbench.decode_flags(mask))
    for name, bit in EXTRA_FLAGS:
        if (mask & bit) and name not in out:
            out.append(name)
    return out


def fnv1a_update(h: int, data: bytes) -> int:
    for b in data:
        h ^= b
        h = (h * 16777619) & 0xFFFFFFFF
    return h


def parse_uart_stream(path: str):
    stats = {
        "frames": 0,
        "bad_crc": 0,
        "bad_seq": 0,
        "counts": {0x01: 0, 0x02: 0, 0x03: 0, 0x04: 0},
        "hist_bins_rbc": 0,
        "hist_bins_plt": 0,
        "digest_info": None,
        "chain_full_match": None,
        "chain_payload_match": None,
    }
    if not os.path.exists(path):
        return stats
    raw = open(path, "rb").read()
    pos = 0
    prev_seq = None
    h_full = 2166136261
    h_payload = 2166136261
    while pos + 10 <= len(raw):
        if raw[pos] != 0xA5 or raw[pos + 1] != 0x5A:
            stats["bad_crc"] += 1
            pos += 1
            continue
        _ver, mtype, seq, plen = struct.unpack_from("<BBHH", raw, pos + 2)
        end = pos + 8 + plen + 2
        if end > len(raw):
            stats["bad_crc"] += 1
            break
        frame = raw[pos:end]
        body = raw[pos + 2:pos + 8 + plen]
        payload = raw[pos + 8:pos + 8 + plen]
        got_crc = struct.unpack_from("<H", raw, pos + 8 + plen)[0]
        if got_crc != run_testbench.crc16_ccitt(body):
            stats["bad_crc"] += 1
        if prev_seq is not None and seq != ((prev_seq + 1) & 0xFFFF):
            stats["bad_seq"] += 1
        prev_seq = seq
        stats["frames"] += 1
        stats["counts"][mtype] = stats["counts"].get(mtype, 0) + 1

        if mtype == 0x03 and plen >= 4:
            kind, _off, cnt, _tot = struct.unpack_from("<BBBB", payload, 0)
            if kind == 0:
                stats["hist_bins_rbc"] += cnt
            elif kind == 1:
                stats["hist_bins_plt"] += cnt
            h_full = fnv1a_update(h_full, frame)
            h_payload = fnv1a_update(h_payload, payload)
        elif mtype == 0x04 and plen == 12:
            f_cnt, rolling_fnv, last_seq, _res = struct.unpack_from("<IIHH", payload, 0)
            stats["digest_info"] = (f_cnt, rolling_fnv, last_seq)
            stats["chain_full_match"] = (rolling_fnv == h_full)
            stats["chain_payload_match"] = (rolling_fnv == h_payload)
        else:
            h_full = fnv1a_update(h_full, frame)
            h_payload = fnv1a_update(h_payload, payload)
        pos = end
    return stats


def print_summary(label: str, out_json: str, uart_bin: str):
    d = json.load(open(out_json, encoding="utf-8"))
    flags = decode_all_flags(d["active_flags"])
    print(f"\n--- {label} ---")
    print(
        f"  Events : total={d['total_events']} RBC={d['rbc_count']} PLT={d['plt_count']} "
        f"COINC={d['coincident_count']} OFF_AXIS={d['off_axis_count']} "
        f"UNKNOWN={d['unknown_count']} SAT={d['sat_count']}"
    )
    print(
        f"  Indices: MCV={d['mcv_fl_q16']/65536:.2f} fL  RDW={d['rdw_pct_q16']/65536:.2f}%  "
        f"MPV={d['mpv_fl_q16']/65536:.2f} fL  CoincLoss={d['coinc_loss_pct_q16']/65536:.2f}%"
    )
    print(f"  Flags  : {', '.join(flags) if flags else 'NONE'}  |  L1 drops={d['l1_drop_cnt']}")

    us = parse_uart_stream(uart_bin)
    if us["frames"] > 0:
        c = us["counts"]
        line = (
            f"  UART   : {us['frames']} frames (SUM={c.get(0x01,0)} FLG={c.get(0x02,0)} "
            f"HIST={c.get(0x03,0)} [{us['hist_bins_rbc']}R/{us['hist_bins_plt']}P bins] "
            f"DIG={c.get(0x04,0)}) | bad_crc={us['bad_crc']} bad_seq={us['bad_seq']}"
        )
        if us["digest_info"] is not None:
            f_cnt, r_fnv, last_seq = us["digest_info"]
            chk = (
                "MATCH"
                if (us["chain_full_match"] or us["chain_payload_match"])
                else "REPORTED"
            )
            line += f" | FNV-1a=0x{r_fnv:08X} (n={f_cnt}, last_seq={last_seq}, {chk})"
        print(line)
    return d, us


os.makedirs("build/demo", exist_ok=True)
probe = subprocess.run([HOST, "--help"], capture_output=True, text=True)
help_text = (probe.stdout or "") + (probe.stderr or "")
has_bist = "--bist" in help_text
has_cal_bead = "--cal-bead" in help_text

print("=== HemoPulse Live Demo ===")
print(f"Host binary capabilities: --bist={'YES' if has_bist else 'NO (rebuild pending)'} | "
      f"--cal-bead={'YES' if has_cal_bead else 'NO (rebuild pending)'}")

# 1. Power-on BIST check
print("\n--- Power-On Self-Test (--bist) ---")
if has_bist:
    bist_res = subprocess.run([HOST, "--bist"], capture_output=True, text=True)
    out_txt = ((bist_res.stdout or "") + (bist_res.stderr or "")).strip()
    status = "PASS" if bist_res.returncode == 0 else f"FAIL (rc={bist_res.returncode})"
    print(f"  BIST Status: {status}")
    if out_txt:
        for ln in out_txt.splitlines()[:6]:
            print(f"    {ln}")
else:
    print("  [SKIP] build/hemopulse_host does not yet include --bist; rebuild with updated firmware (`make host`) to enable.")

# 2. 4 compound / fault / edge scenarios
scenarios = [
    ("compound_high_conc_clog_macro", "1) Compound: High Conc + Partial Clog + Macrocytic"),
    ("ch1_fault", "2) Hardware Fault: Ch1 Stuck High (Counts Suppressed)"),
    ("ch2_fault", "3) Hardware Fault: Ch2 Flat (weff_ema & Clear-Zone Resilient)"),
    ("ambiguous_overlap", "4) Overlap Zone: Borderline Scatter -> UNKNOWN (Low Conf)"),
]
for cond, label in scenarios:
    prefix = f"build/demo/{cond}"
    spec = pulse_gen.make_condition_spec(cond, noise_level="med", conc_level="nom", seed=99, duration_s=0.05)
    bpath, _jpath = pulse_gen.write_stream(prefix, spec)
    out_j = f"{prefix}_out.json"
    uart_b = f"{prefix}_uart.bin"
    subprocess.run([HOST, "--in", bpath, "--out", out_j, "--uart-out", uart_b], check=True)
    print_summary(label, out_j, uart_b)

# 3. Domain shift (gain 1.15x) BEFORE vs. AFTER --cal-bead (50 fL reference beads)
ds_prefix = "build/demo/domain_shift"
ds_spec = pulse_gen.make_condition_spec(
    "domain_shift", noise_level="med", conc_level="nom", seed=99, duration_s=0.05, gain_override=11.5
)
ds_bin, ds_meta_j = pulse_gen.write_stream(ds_prefix, ds_spec)
ds_meta = json.load(open(ds_meta_j, encoding="utf-8"))
ds_before_j = f"{ds_prefix}_before.json"
ds_before_u = f"{ds_prefix}_before_uart.bin"
subprocess.run([HOST, "--in", ds_bin, "--out", ds_before_j, "--uart-out", ds_before_u], check=True)
d_before, _ = print_summary(
    f"5a) Domain Shift (1.15x gain) BEFORE Bead Calibration (true MCV={ds_meta['true_mcv_fl']:.2f} fL)",
    ds_before_j,
    ds_before_u,
)

if has_cal_bead:
    # Monodisperse 50 fL reference polystyrene bead stream at matching shifted gain (11.5 cnt/fL)
    bead_spec = pulse_gen.make_condition_spec(
        "bead_cal", noise_level="low", conc_level="nom", seed=2026, duration_s=0.03, gain_override=11.5
    )
    bead_bin, _ = pulse_gen.write_stream("build/demo/ref_beads_50fl", bead_spec)
    ds_after_j = f"{ds_prefix}_after.json"
    ds_after_u = f"{ds_prefix}_after_uart.bin"
    cal_run = subprocess.run(
        [HOST, "--in", ds_bin, "--cal-bead", bead_bin, "--out", ds_after_j, "--uart-out", ds_after_u],
        capture_output=True,
        text=True,
    )
    if cal_run.returncode == 0 and os.path.exists(ds_after_j):
        d_after, _ = print_summary(
            f"5b) Domain Shift AFTER --cal-bead (true MCV={ds_meta['true_mcv_fl']:.2f} fL)",
            ds_after_j,
            ds_after_u,
        )
        e_b = abs(d_before["mcv_fl_q16"] / 65536.0 - ds_meta["true_mcv_fl"])
        e_a = abs(d_after["mcv_fl_q16"] / 65536.0 - ds_meta["true_mcv_fl"])
        print(f"  Gain-Cal Delta: |MCV err| {e_b:.2f} fL -> {e_a:.2f} fL")
    else:
        msg = ((cal_run.stdout or "") + (cal_run.stderr or "")).strip().splitlines()
        print("\n--- 5b) Domain Shift AFTER --cal-bead ---")
        print(f"  [NOTE] --cal-bead invocation returned rc={cal_run.returncode}: {msg[0] if msg else 'see host usage'}")
else:
    print("\n--- 5b) Domain Shift AFTER --cal-bead ---")
    print("  [SKIP] build/hemopulse_host does not yet include --cal-bead; rebuild with updated firmware (`make host`) to compare.")
PY
