# HemoPulse — 1-Page Technical Report (INNOVOLT PS 01)

> Academic exercise only. Not intended for clinical or diagnostic use.

## 1. Architecture & Fixed-Point Design

HemoPulse implements a deterministic 3-layer pure-C signal chain on **FreeRTOS V11.1.0** (static-only allocation, zero heap, `ARM_CM3` integer-only port on ARM Cortex-M4 with FPU disabled) plus an independent C++17 behavioural model with a Cortex-M4 cycle-cost estimator:

1. **Layer 1 (`Pulse_ISR_Task`, highest priority):** Ping-pong DMA double buffer (`2 × 512 × 4 B = 4,096 B`, 102.4 µs half-transfer period @ 5 MSPS), 4-tap shift-only moving-average filter, idle-gated Q12.4 adaptive baseline & MAD noise estimator, hysteresis isolator (4-sample debounce), and generic waveform envelope capture (`32 B PulseEvent`). Zero classifier logic.
2. **Layer 2 (`Classify_Task`, medium priority):** Converts raw envelopes to domain-scaled **Q16.16** (`height_fl`, `width_us`, `weff_us`, `auc_norm`, `form_factor`, `scatter_ratio`, `dip_depth`, `peak_sym`). Executes anomaly gates (bubble, saturation, glitch, M-shape off-axis, coincidence with EMA clog adaptation), clear PLT/RBC zones, and a quantized 4-feature linear model + calibrated confidence LUT + `UNKNOWN` abstention in the `16–36 fL` overlap zone. Updates 128-bin RBC (0–254 fL) and 64-bin PLT (0–31.5 fL) histograms, computes `MCV`/`RDW`/`MPV` via integer `isqrt_u64`, applies a 128-entry Flash paralyzable Poisson LUT (`tau = 10 µs`), and evaluates all anomaly bits independently for compound conditions.
3. **Layer 3 (`Telemetry_Task`, lowest priority):** Reads double-buffered seqlock snapshots and emits non-blocking `CRC-16/CCITT` UART frames with monotonic sequence numbers. No shared mutexes exist across layers.

## 2. Measured Hard-Constraint Verification

| Constraint | Requirement | Measured Result | Status |
| --- | --- | --- | --- |
| Fixed-point / no FPU | Q16.16 only, zero float | `0` soft-float symbols, `0` FPU/VFP ops (`audit_elf.py`) | **PASS** |
| Classification latency | ≤ 15 µs (1,200 cyc @ 80 MHz) | Max **249 cyc (3.11 µs @ 80 MHz)** in C++ `CycleModel` | **PASS** |
| Total SRAM | < 32 KB (32,768 B) | **22,288 B (21.77 KB)**, 10,480 B headroom (linker enforced) | **PASS** |
| Flash size | Report | **14,444 B (14.11 KB)** incl. FreeRTOS V11.1.0 + LUTs | **PASS** |
| Stack high-water (free) | No overflow | L1: `201/256` w, L2: `316/384` w, L3: `314/384` w free | **PASS** |
| Burst & stall resilience | ≥ 20k/s for 100 ms, 0 drops | **23,280 ev/s** (2,328 ev / 100 ms); 10 ms L2 stall: **0 drops**, peak ring `179/256`; full L3 stall: **0 L1 drops**, counts/flags intact | **PASS** |
| C-vs-C++ equivalence | Identical outputs | **22/22** streams bit-exact (summary + every event CSV row) | **PASS** |
| Anomaly & compound flags | All active flags | **22/22** expected flag checks pass (incl. `MACROCYTIC + HIGH_ANISOCYTOSIS + PARTIAL_CLOG + HIGH_CONC + AUTO_DILUTION`) | **PASS** |
| UART CRC integrity | Framed with CRC | **1,393 / 1,393** host frames valid (`0` bad); QEMU: `11` frames, `446 B` | **PASS** |

*Note on timing measurement:* `DWT->CYCCNT` is enabled in `main_target.c`, but QEMU `mps2-an386` software TCG reads `0` for `CYCCNT`; cycle figures above come from the documented Cortex-M4 instruction-level estimator in `model/cycle_model.hpp`. At 5 MSPS, software Layer 1 peaks at **15.56 cyc/sample** (vs. `16.0` cyc/sample budget at 80 MHz; full worst-case saturated margin holds cleanly at 160 MHz).

## 3. Accuracy, Quantization Error & Baseline Comparison

- **Offline overlap trainer (`tools/train_classifier.py`, 2,000 val samples):** FP32 `99.25%` vs. Q16.16 `99.25%` (**0.00% quantization loss**; max logit diff `0.000205`); selective accuracy `99.70%` (`1.2%` abstained).
- **Stream comparison (Classical fixed-volume threshold vs. Hybrid Q16.16):**
  - `normal`: `97.0%` → **`99.6%`** (overlap zone `25.0%` → **`100.0%`**, `MCV` err `1.71` → **`0.62 fL`**)
  - `overlap_heavy`: `80.0%` → **`100.0%`** (overlap zone `49.0%` → **`100.0%`**, `MCV` err `1.34` → **`0.65 fL`**)
  - `off_axis_heavy`: `73.7%` → **`100.0%`** (overlap zone `20.0%` → **`100.0%`**)
  - `domain_shift` (shifted seed/gain/noise/baseline/scatter): `84.0%` → **`100.0%`** (overlap zone `48.6%` → **`100.0%`**)
- **Clean-sample index error:** `MCV` err `0.39–0.78 fL`, `RDW` err `0.03–0.30%`, `PLT` recall `98.3–100.0%` (`0` false PLTs across `1/2/4/8`-tap MAF sweep on high noise `σ=8`).
- **QEMU `mps2-an386` FreeRTOS run:** Exact **`30/30`** classification (`rbc=10 plt=10 coinc=5 off_axis=5 unknown=0`), `l1_drop=0`, `flags=6144` (`HIGH_CONC | AUTO_DILUTION`).
