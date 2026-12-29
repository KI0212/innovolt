# HemoPulse — 1-Page Technical Report (INNOVOLT PS 01)

> Academic exercise only. Not intended for clinical or diagnostic use.

## 1. Architecture & Fixed-Point Design

HemoPulse implements a deterministic 3-layer pure-C signal chain on **FreeRTOS V11.1.0** (static-only allocation, zero heap, pure-integer `ARM_CM3` port on ARM Cortex-M4 with FPU disabled) plus an independent C++17 behavioural model with a Cortex-M4 cycle-cost estimator:

1. **Layer 1 (`Pulse_ISR_Task`, priority 4):** Ping-pong DMA double buffer (`2 × 512 × 4 B = 4,096 B`, 102.4 µs half-transfer period @ 5 MSPS), 4-tap shift-only moving-average filter, idle-gated Q12.4 adaptive baseline & MAD noise estimator, hysteresis isolator (4-sample debounce), and generic waveform envelope capture (`32 B PulseEvent`). Zero classifier logic.
2. **Layer 2 (`Classify_Task`, priority 2):** Converts raw envelopes to domain-scaled **Q16.16** (`height_fl`, `width_us`, `weff_us`, `auc_norm`, `form_factor`, `scatter_ratio`, `dip_depth`, `peak_sym`). Executes anomaly gates (bubble, saturation, glitch, M-shape off-axis, coincidence with EMA clog adaptation), clear PLT/RBC zones, and a quantized 4-feature linear model + calibrated 16-entry confidence LUT + `UNKNOWN` abstention in the `16–36 fL` overlap zone. Updates 128-bin RBC (0–254 fL) and 64-bin PLT (0–31.5 fL) histograms, computes `MCV`/`RDW`/`MPV` via integer `isqrt_u64`, applies a 128-entry Flash paralyzable Poisson LUT (`tau = 10 µs`), detects partial clog from width growth + rate drop (or severe width warning in compound high-conc runs), and evaluates all anomaly bits independently.
3. **Layer 3 (`Telemetry_Task`, priority 1):** Reads double-buffered seqlock snapshots and emits non-blocking `CRC-16/CCITT` UART frames with monotonic sequence numbers. No shared mutexes across layers.

## 2. Measured Hard-Constraint Verification

| Constraint | Requirement | Measured Result | Status |
| --- | --- | --- | --- |
| Fixed-point / no FPU | Q16.16 only, zero float | `0` soft-float symbols, `0` FPU/VFP ops (`audit_elf.py`) | **PASS** |
| Classification latency | ≤ 15 µs (1,200 cyc @ 80 MHz) | Max **249 cyc (3.11 µs @ 80 MHz)** (`model/cycle_model.hpp`) | **PASS** |
| Total SRAM | < 32 KB (32,768 B) | **22,288 B** default / **22,280 B** parity (`10.2 KB` headroom, linker enforced) | **PASS** |
| Flash size | Report | **14,492 B** default (`34,088 B` w/ 20 KB parity vector) | **PASS** |
| Stack high-water (free) | No overflow | L1: `201/256` w, L2: `318/384` w, L3: `314/384` w free | **PASS** |
| Burst & stall resilience | ≥ 20k/s for 100 ms, 0 drops | **23,280 ev/s** (2,328 ev/100 ms); 10 ms L2 stall: **0 drops**, peak ring `179/256`; full L3 stall: **0 L1 drops**, counts/flags preserved | **PASS** |
| 3-way equivalence | Model == firmware outputs | **23/23** Host C == C++ bit-exact; **10/10** summary fields **Host C == C++ == QEMU Cortex-M4** bit-exact on shared 5,120-sample stream | **PASS** |
| Anomaly & compound flags | All active flags | **23/23** checks pass incl. `compound_high_conc_clog_macro`, `ch1_fault` count suppression, `ambiguous_overlap` (`251 UNKNOWN`, mean conf `52.8%`) | **PASS** |
| UART CRC integrity | Framed with CRC | **1,646 / 1,646** host frames valid (`0` bad); QEMU: `11` frames / `5` parity frames | **PASS** |

*CPU load (`model/cycle_model.hpp`) & timing note:* QEMU `mps2-an386` software TCG does not advance `DWT->CYCCNT` (reads `0` even with `-icount shift=0`), so cycles are reported from the documented Cortex-M4 estimator: `normal` (5,400 ev/s) = `76.1%` L1 + `1.2%` L2 (**`77.3%`** @ 80 MHz / `38.6%` @ 160 MHz); `high_count` (8,120 ev/s) = **`81.5%`** @ 80 MHz (`40.7%` @ 160 MHz); `burst_20k` (18,070 det / 23,280 true ev/s) = `97.2%` L1 + `4.4%` L2 (**`101.6%`** @ 80 MHz / **`50.8%`** @ 160 MHz). Classification stays well inside 80 MHz; full worst-case 5 MSPS capture needs 160+ MHz M4/M7 or hardware pre-triggering.

## 3. Accuracy, Error Budget & Baseline Comparison

- **Unit tests (`tools/test_q16_bounds.c`):** ALL PASSED — Q16.16 saturation, `isqrt_u64`, raw AUC overflow (`300 × 4095`), **Poisson Lambert-$W_0$ LUT max abs err = `0.000265`**, and `UNKNOWN` abstention (`50.2%` conf, `margin_low` flag).
- **Offline overlap trainer (`tools/train_classifier.py`, 2,000 val samples):** FP32 `99.25%` vs. Q16.16 `99.25%` (**`0.00%` loss**, max diff `0.000205` logits); selective acc `99.70%` (`1.2%` abstained); **held-out ECE (16 bins) = `0.0166`**.
- **Full-stream FP32 vs. Q16.16 index error budget:** `dMCV ≤ 0.00002 fL`, `dRDW ≤ 0.058%`, `dMPV ≤ 0.00001 fL`.
- **Classical baseline vs. Hybrid Q16.16:**
  - `normal`: `97.0%` → **`99.6%`** (overlap `25.0%` → **`100.0%`**, `MCV` err `1.71` → **`0.62 fL`**)
  - `overlap_heavy`: `80.0%` → **`100.0%`** (overlap `49.0%` → **`100.0%`**, `MCV` err `1.34` → **`0.65 fL`**)
  - `off_axis_heavy`: `73.7%` → **`100.0%`** (overlap `20.0%` → **`100.0%`**)
  - `domain_shift`: `84.0%` → **`100.0%`** (overlap `48.6%` → **`100.0%`**)
- **Clean-sample error & MAF sweep:** `MCV` err `0.39–0.78 fL`, `RDW` err `0.03–0.30%`, `PLT` recall `98.3–100.0%` (`0` false PLTs across `1/2/4/8`-tap MAF sweep at `σ = 8`).
