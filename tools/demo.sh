#!/usr/bin/env bash
# Live HemoPulse demonstration script for compound, fault, ambiguous-overlap, and domain-shift runs.
set -euo pipefail

if [ ! -x build/hemopulse_host ]; then
    make host model
fi

python3 - <<'PY'
import json, os, subprocess, sys
sys.path.insert(0, "tools")
import pulse_gen, run_testbench

os.makedirs("build/demo", exist_ok=True)
scenarios = [
    ("compound_high_conc_clog_macro", "Compound: High Conc + Partial Clog + Macrocytic"),
    ("ch1_fault", "Hardware Fault: Ch1 Stuck High (Counts Suppressed)"),
    ("ambiguous_overlap", "Overlap Zone: Borderline Scatter -> UNKNOWN (Low Conf)"),
    ("domain_shift", "Domain Shift: Shifted Seed / Gain / Noise / Baseline"),
]

for cond, label in scenarios:
    prefix = f"build/demo/{cond}"
    spec = pulse_gen.make_condition_spec(cond, noise_level="med", conc_level="nom", seed=99, duration_s=0.05)
    bpath, jpath = pulse_gen.write_stream(prefix, spec)
    out_j = f"{prefix}_out.json"
    subprocess.run(["build/hemopulse_host", "--in", bpath, "--out", out_j], check=True)
    d = json.load(open(out_j, encoding="utf-8"))
    flags = run_testbench.decode_flags(d["active_flags"])
    print(f"\n--- {label} ---")
    print(f"  Events: total={d['total_events']} RBC={d['rbc_count']} PLT={d['plt_count']} "
          f"COINC={d['coincident_count']} OFF_AXIS={d['off_axis_count']} UNKNOWN={d['unknown_count']} SAT={d['sat_count']}")
    print(f"  Indices: MCV={d['mcv_fl_q16']/65536:.2f} fL  RDW={d['rdw_pct_q16']/65536:.2f}%  "
          f"MPV={d['mpv_fl_q16']/65536:.2f} fL  CoincLoss={d['coinc_loss_pct_q16']/65536:.2f}%")
    print(f"  Active Flags: {', '.join(flags) if flags else 'NONE'}  |  L1 drops={d['l1_drop_cnt']}")
PY
