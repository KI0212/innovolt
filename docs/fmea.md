# HemoPulse FMEA (Failure Modes and Effects Analysis)

Severity (S): 1–5. Occurrence (O): 1–5. Detection difficulty (D): 1 (easy) – 5 (hard). **RPN = S × O × D**.

| ID | Subsystem | Failure Mode | Potential Cause | Effect on Output | S | O | D | RPN | Detection | Mitigation / Safe Output | Test |
| --- | --- | --- | --- | --- | :-: | :-: | :-: | :-: | --- | --- | --- |
| F1 | Layer 1 DSP | Tiny PLT missed near noise floor | High noise or threshold too high | Under-counts PLT, inflates MPV | 4 | 4 | 2 | 32 | Low-SNR recall drop | 4-tap shift-only MAF + MAD-adaptive hysteresis | `low_count` across 3 noise levels |
| F2 | Layer 1 DSP | Noise spikes counted as PLT | Threshold too low or spike burst | Inflates PLT, depresses MPV | 4 | 3 | 2 | 24 | Short width / Ch2 mismatch | 4-sample end debounce + `MIN_PULSE_SAMPLES` + scatter gate | `normal` high noise |
| F3 | Coincidence | Two overlapping cells counted as one large cell | High concentration Poisson arrival | Drops count, inflates MCV/RDW | 5 | 4 | 2 | 40 | Width, `form_factor`, `V_fl`, asymmetric twin peaks | Flag `COINCIDENT`, exclude from histograms, apply Poisson LUT | `high_count`, `very_high_conc` |
| F4 | Trajectory | Off-axis M-shaped pulse | Cell near aperture edge | Biased height inflates MCV/RDW | 4 | 3 | 2 | 24 | `subpeak_cnt >= 2`, symmetric peaks, `dip_depth`, width | Reject from histogram, flag `OFF_AXIS` | `off_axis_heavy` |
| F5 | Overlap Zone | Giant PLT vs. small RBC fragment mislabel | Overlapping Ch1 volumes (`16–36 fL`) | Biases RBC/PLT counts, MPV/RDW | 4 | 4 | 3 | 48 | Linear score inside abstention margin | Combine Ch1+Ch2+width+FF; emit `UNKNOWN` with low conf | `overlap_heavy`, `domain_shift` |
| F6 | Aperture | Partial aperture clog | Debris narrowing aperture | Widened pulses, rate drop, wrong MCV | 5 | 3 | 2 | 30 | Width EMA `> 1.35x` & rate drop `> 25%` (or width `> 1.6x`) | Assert `FLAG_PARTIAL_CLOG` warning | `partial_clog`, `compound` |
| F7 | Fluidics | Micro-bubble / air transient | Entrained air | Giant false RBCs & sat spikes | 4 | 2 | 2 | 16 | High Ch1 + very low Ch2/Ch1 ratio +/or sat | Reject from histogram, assert `FLAG_BUBBLE` | `bubble` |
| F8 | AFE | Baseline drift | Thermal/electrode polarization | Height/AUC bias, stuck detector | 4 | 3 | 1 | 12 | Baseline leaves `[128, 512]` | Idle-only IIR baseline tracker + `FLAG_BASELINE_DRIFT_CHx` | `baseline_drift` |
| F9 | AFE | ADC saturation | Excessive gain or bubble | Clipped peak/AUC | 4 | 2 | 1 | 8 | Sample `>= 4080` | Reject event, assert `FLAG_ADC_SAT_CHx` | `adc_sat`, `bubble` |
| F10 | Sensor/ADC | Channel fault (stuck/open/flat) | Failed lead, rail, or LED | Invalid counts | 5 | 2 | 1 | 10 | Flat variance, rail stuck, or Ch2 silent while Ch1 active | Assert `FLAG_CHx_FAULT`, suppress count reporting on failed channel | `ch1_fault`, `ch2_fault` |
| F11 | High Conc. | Poisson foldover / high loss | Undiluted high-count sample | Non-invertible count drop | 5 | 3 | 2 | 30 | Coincidence loss `> 15%` or `R_obs * tau >= 0.30` | Clamp LUT, assert `FLAG_HIGH_CONC` + `FLAG_AUTO_DILUTION` | `very_high_conc`, `compound` |
| F12 | Fixed-Point | Q16.16 overflow / truncation | Raw AUC (`~1.2M`) or `sum(V^2)` wrap | Silent sign flip / corruption | 5 | 3 | 2 | 30 | FP32 diff & boundary unit tests | Raw `uint32_t` L1 accumulators, domain-scaled Q16.16, saturating ops, histogram moments, `isqrt_u64` | Extreme pulse test + error budget |
| F13 | RTOS/DMA | Buffer or L1->L2 queue overflow | 20k/s burst or stalled L2 | Dropped pulses | 5 | 2 | 2 | 20 | `l1_overrun_cnt`, `l1_drop_cnt` | Double-buffered DMA + 256-slot SPSC ring; L1 never blocks | `burst_20k`, L2 stall test |
| F14 | RTOS/Comms | Priority inversion / UART blocking | Shared mutex or blocking TX | Missed DMA deadlines | 5 | 2 | 1 | 10 | Static inspection + L3 stall test | Lock-free SPSC rings + seqlock snapshot + strict priorities | L3 stalled during full run |
| F15 | Generalization | Domain shift | Unseen judge generator params | Accuracy drop / overconfidence | 4 | 4 | 3 | 48 | Held-out shifted-seed suite | Normalized ratios (`FF`, `S_ratio`), wide margins, `UNKNOWN` fallback | `domain_shift` |
