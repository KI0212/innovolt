# HemoPulse — 1-Page Technical Report (INNOVOLT PS 01)

> Academic exercise only. Not intended for clinical or diagnostic use. No physical STM32L476RG board run has been recorded yet; timing uses QEMU Thumb-2 instruction counts plus a calibrated model.

## 1. Architecture & Fixed-Point Design

HemoPulse implements a deterministic 3-layer pure-C signal chain targeting **STM32L476RG @ 80 MHz** (ARM Cortex-M4, 1 MB Flash w/ ART Accelerator, 128 KB SRAM w/ linker-enforced `< 32 KB` static cap, 3× 12-bit 5 MSPS SAR ADCs, `100 µA/MHz` LDO / `39 µA/MHz` SMPS) on **FreeRTOS V11.1.0** (static-only allocation, zero heap, pure-integer `ARM_CM3` port with FPU disabled). Automated CI uses **QEMU `mps2-an386`** (QEMU lacks an STM32L476 model) and [`.github/workflows/ci.yml`](../.github/workflows/ci.yml).

1. **Layer 1 (`Pulse_ISR_Task`, priority 4):** `ADC1+ADC2` Dual Regular Simultaneous @ 5.000 MSPS (`TIM2_TRGO`) → `DMA1_Channel1` circular ping-pong (`ADC_CDR`, `2 × 512 × 4 B = 4,096 B`, 102.4 µs half-transfer). Fast **stride-4 idle scan + `blk8` active-window capture** (`~2.26 insns/pair` quiet, `~7.09 insns/pair` @ `burst_20k` — down from `~125 insns/pair`), peak-relative tail cutoff + re-arm guard, and 3-half streak-debounced flat/rail checks. `ADC1_2_IRQHandler` **masks `AWD1IE` on the first hit** (at most 1 IRQ/half when stuck at rail); `DMA1_Channel1_IRQHandler` clears and re-arms `AWD1IE` on swap. Tight `[1, bl1 + clamp(thr_hi, 12, 16)]` window catches rail-low/high and `2.0 fL` PLTs. Zero classifier logic.
2. **Layer 2 (`Classify_Task`, priority 2):** **Zero libgcc divisions (32- or 64-bit) across all core firmware** (`hp_udiv64_u32()` on cold snapshot paths, reciprocal multiply on the 128-entry Poisson LUT). `OFF_AXIS` M-shapes count in `rbc_count` while staying out of `rbc_hist`. Coincidence recovery combines doublet conservation, Poisson geometric renewal (`N_obs² / N_single`), and Lambert-`W0` LUT (`τ = 10 µs`, max err `0.000250`). **Every gate** emits margin-calibrated Q0.8 confidence via `HP_CONF_LUT[]`. Includes 50 fL bead cal, sliding 10 ms clog rate-drop detection, and `ch2_consec_zero` latch.
3. **Layer 3 (`Telemetry_Task`, priority 1):** Interrupt-driven **`USART2` @ 2.000 Mbaud** (`BRR = 40` exact, `200 KB/s`, static `2,048 B` `TXEIE` ring + `64 B` `RXNEIE` command ring) carrying `CRC-16/CCITT-FALSE` framed `SUMMARY`, `FLAGGED`, chunked `HISTOGRAM`, and FNV-1a `LOG_DIGEST` telemetry plus `HP_CMD_START_RESET`, `HP_CMD_CLEAR_FAULTS`, and `HP_CMD_REQUEST_SUMMARY` commands. Zero cross-layer mutexes; `WFI` idle hook (`idle_wfi=19`) and boot BIST (`0x3ff`).

## 2. Measured Hard-Constraint Verification

| Constraint | Requirement | Verified Result | Status |
| --- | --- | --- | :-: |
| Fixed-point / no FPU / no div64 | Q16.16 only, zero float | `0` soft-float, `0` VFP ops, `.ARM.attributes` clean, **`0` libgcc div calls/syms across all core firmware** | **PASS** |
| Classification latency | ≤ 15 µs (1,200 cyc @ 80 MHz) | Max **380 cyc (4.75 µs)** model; **`290.5–301.7 insns/ev`** measured in QEMU (`bench-load`) | **PASS** |
| Capture + classify @ 80 MHz | `< 100%` CPU @ 20k ev/s | QEMU Thumb-2 (`bench-load`): `quiet` **`14.1%`**, `normal` **`34.7%`**, `high_count` **`38.9%`**, **`burst_20k` `48.8%`** | **PASS (insn)** |
| Total SRAM / Flash | `< 32 KB` SRAM | STM32L476RG: **`24,568/32,768 B`** (`8.0 KB` free), `27,308 B` Flash · CI: `22,392 B` SRAM | **PASS** |
| Stack HWM (free words) | No overflow | L1: `181/256`, L2: `324/384`, L3: `294/384` free (parity) | **PASS** |
| Queue overflow ("zero drops") | ≥ 20k/s 100 ms, 0 queue drops | Host: 10 ms L2 stall **0** L1 queue drops (`122/256`), L3 stall **0** L1 drops (`167` L3 drops). Note: *zero drops* means zero SPSC/DMA overflow; `burst_20k` detects `76.4%` (`1,270/1,658`) due to Poisson overlap | **PASS** |
| 3-way equivalence & flags | Equivalent outputs | **`32/32`** Host C == C++ bit-exact & flags; **`18/18`** Host == C++ == QEMU fields + histograms | **PASS** |
| Watchdog (`--use-awd1`) | End-to-end incl. 2 fL PLT | Matches polling on `normal`/`10k`/`burst_20k`; `ch1_fault` OK; **`2.0–2.4 fL` PLTs `95/95`, `PLT_R=96.8%`** | **PASS** |
| UART CRC & tamper log | Framed CRC + digest | Host: **`3,521/3,521`** valid, 1-bit flip rejected; QEMU: **`12/12`** (`1,124 B`, `FNV-1a=0x05D7D95D`) | **PASS** |

*Timing, energy & silicon note:* QEMU TCG leaves `DWT->CYCCNT = 0`, so `tools/bench_qemu_load.py` measures exact compiled Thumb-2 instructions (supporting both QEMU 8.2.2 and 11.x trace formats). DS10198 datasheet-based L2 energy @ 80 MHz: **`94.0–96.8 nJ/pulse`** LDO (`24.0 mW`) / **`40.3–41.5 nJ/pulse`** SMPS (`10.3 mW`). `main_stm32l4.c` logs live L1+L2 `DWT->CYCCNT` counters for verification on a physical Nucleo-L476RG board (not yet run).

## 3. Accuracy (True Poisson Arrivals), Recovery & Envelope

- **Unit tests (`tools/test_q16_bounds.c`):** ALL **19** sections PASSED — Q16.16 sat, `isqrt_u64`, Poisson LUT err **`0.000250`**, 100k rand `q16_ratio_u32` (`1 LSB`), FNV-1a, 7 B partial-write `HISTOGRAM`+`LOG_DIGEST`, bead cal, BIST (`0x3ff`), `AUTO_GAIN_REDUCE`, mid-run `CH1_FAULT` zeroing, doublet conservation, `ch2_consec_zero`, `TRUNC_END → COINCIDENT`, `layer1_process_half_awd`, `OFF_AXIS` RBC count/hist exclusion, Poisson unresolved recovery, margin-calibrated confidence, and `HP_CMD_*` reset/fault-clear preserving calibration.
- **Core test bench (true Poisson arrivals, `Det%` / `SelAcc%` / `PLT_R%`):** `low_count` **`97.8% / 96.7% / 96.4%`**; `normal` **`88.9% / 89.9% / 87.1%`** (overlap `25.0% → 100.0%`, `MCV_e=0.16 fL`); `sustained_10k` **`86.1% / 85.6% / 81.5%`**; `burst_20k` **`76.4% / 77.4% / 67.2%`**; `ambiguous_overlap` **`226/269 UNKNOWN (84.0%)`**, mean conf `53.7%`; 5-seed MC domain shift `75.8–81.0% → 82.0–89.7%`.
- **Coincidence correction (`RawErr → CorErr` vs true RBC count):** `normal` `-21.0% → -6.1%`; `high_count` `-34.6% → -6.0%`; `sustained_10k` `-33.6% → -5.6%`; `very_high_conc` `-66.7% → -6.4%`; `burst_20k` `-53.1% → -13.0%`; `compound_high_conc_clog_macro` `-78.9% → +7.9%`.
- **FP32 vs Q16.16 error budget:** `dMCV ≤ 0.000015 fL`, `dRDW ≤ 0.073%`, `dMPV ≤ 0.000012 fL`, `dH ≤ 0.61 fL`, `dWeff ≤ 0.53 µs`, `dFF ≤ 0.041`, `dSR ≤ 0.057`.
- **Bead calibration (`1.15×` shift, true `87.98 fL`):** `101.61 → 88.54 fL` (`13.63 → 0.56 fL` err).
- **Hidden generator (`PASS=10 WARN=3 FAIL=3 INFO=2`):** triangle `99.2–99.3%`, gamma `99.7%`, shot `99.4%`, mid-run clog `93.5%`, mid-run `CH1`/`CH2` disconnect `98.3–99.1%`, bead-cal `0.88×/1.12×` (`9.96→0.12 fL`, `10.45→0.19 fL`), true-Poisson `τ=7/10/14/18 µs` RBC `CorErr` **`-1.7% / -9.0% / -7.8% / -6.3%`** (from `-40.7%` to `-76.6%` raw). Operating-envelope limits: Lorentzian heavy tails (`72.9%`), foldover overlap `τ=14/18 µs` (`72.6% / 65.8%`, `λτ = 0.40 > 1/e`), and bimodal PLT clumps (`WARN`, `79.0%`).

Vector charts: [docs/plots/](plots/) · Printable 1-page PDF: [report_1page.pdf](report_1page.pdf) · 5-min pitch: [pitch_5min.md](pitch_5min.md).
