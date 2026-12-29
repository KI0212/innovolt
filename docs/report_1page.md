# HemoPulse — 1-Page Technical Report (INNOVOLT PS 01)

> Academic exercise only. Not intended for clinical or diagnostic use.

## 1. Architecture & Fixed-Point Design

HemoPulse implements a deterministic 3-layer pure-C signal chain on **FreeRTOS V11.1.0** (static-only allocation, zero heap, pure-integer `ARM_CM3` port on ARM Cortex-M4 with FPU disabled) plus an independent C++17 behavioural model with a Cortex-M4 cycle- and energy-cost estimator:

1. **Layer 1 (`Pulse_ISR_Task`, priority 4):** Ping-pong DMA double buffer (`2 × 512 × 4 B = 4,096 B`, 102.4 µs half-transfer period @ 5 MSPS), triggered on Cortex-M4 by Handler-mode `DMA_HalfTransfer_IRQHandler` (NVIC IRQ0, `IPSR=16`, `SCB_STIR`) waking the task via `vTaskNotifyGiveFromISR`. Runs 4-tap shift-only MAF, idle-gated **Q16.16** adaptive baseline & MAD noise estimator (Ch2 baseline gated on idle Ch2 to prevent `ch1_fault` drift), hysteresis isolator (4-sample debounce), and 32 B waveform envelope capture. Zero classifier logic.
2. **Layer 2 (`Classify_Task`, priority 2):** Pure 32-bit `UDIV` fixed-point math (`0` 64-bit `__aeabi_uldivmod` / `__aeabi_ldivmod` calls in hot path). Extracts domain-scaled **Q16.16** features (`height_fl`, `width_us`, `weff_us`, `auc_norm`, `form_factor`, `scatter_ratio`, `dip_depth`, `peak_sym`), runs anomaly gates (bubble, sat, glitch, bounded M-shape off-axis, adaptive/flat-top coincidence), clear PLT/RBC zones, and quantized 4-feature overlap linear model (`abstain_margin=1.00`, calibrated 16-entry confidence LUT, `UNKNOWN` abstention). Supports on-device **50 fL reference-bead calibration**, sliding 10 ms window clog rate-drop detection (active even during `ch2_fault`), 128-bin RBC / 64-bin PLT histograms, `isqrt_u64` indices, and 128-entry Flash paralyzable Poisson LUT (`τ = 10 µs`).
3. **Layer 3 (`Telemetry_Task`, priority 1):** Resumable non-blocking framed UART telemetry (`CRC-16/CCITT-FALSE`, monotonic `seq_no`) emitting `HP_MSG_FLAGGED` (`0x02`), 6 chunked `HP_MSG_HISTOGRAM` frames (`0x03`, 4×32 RBC + 2×32 PLT), `HP_MSG_SUMMARY` (`0x01`), and tamper-evident rolling FNV-1a `HP_MSG_LOG_DIGEST` (`0x04`). Zero cross-layer mutexes; `WFI` low-power idle hook (`idle_wfi=19` on parity run) and zero-extra-SRAM boot BIST (`selftest.c`, `mask=0x3ff`).

## 2. Measured Hard-Constraint Verification

| Constraint | Requirement | Measured Result | Status |
| --- | --- | --- | --- |
| Fixed-point / no FPU | Q16.16 only, zero float | `0` soft-float, `0` VFP ops, `.ARM.attributes` clean, `0` 64-bit div in L1/L2 (`audit_elf.py --forbid-l2-div64`) | **PASS** |
| Classification latency | ≤ 15 µs (1,200 cyc @ 80 MHz) | Max **327 cyc (4.09 µs @ 80 MHz)** model; QEMU TCG upper bound **323.5 insns/pulse** (incl. BIST) | **PASS** |
| Total SRAM | < 32 KB (32,768 B) | **22,392 B** default / **22,384 B** parity (`10.1 KB` headroom, linker enforced) | **PASS** |
| Flash size | Report | **20,488 B** default / **40,148 B** parity (w/ 20 KB vector + BIST) | **PASS** |
| Stack HWM (free words) | No overflow | L1: `202/256`, L2: `321/384`, L3: `295/384` free (parity) | **PASS** |
| Burst & stall resilience | ≥ 20k/s 100 ms, 0 drops | Host: **23,280 ev/s**, 10 ms L2 stall **0 drops** (`178/256`), full L3 stall **0 L1 drops**. QEMU FreeRTOS: `STALL_L2` (`11/256`), `STALL_L3_OVF` (`64/64`, `25` L3 drops, `0` L1 drops), `BURST` (`297` ev, `0` drops) | **PASS** |
| 3-way equivalence | Model == firmware | **31/31** Host C == C++ bit-exact (incl. histograms, mid-run `CH1_FAULT` & CSV); **18/18** Host == C++ == QEMU fields + RBC/PLT histograms bit-exact | **PASS** |
| Anomaly & compound flags | All active flags | **31/31** expected flag checks pass (4 compound scenarios, `progressive_clog`, `midrun_ch1_disconnect` 0 counts/bins, `midrun_ch2_disconnect` consecutive latch, `adc_sat` `AUTO_GAIN_REDUCE`) | **PASS** |
| UART CRC & tamper log | Framed with CRC + digest | Host: **2,394/2,394** valid, 1-bit flip rejected; QEMU: **12/12** (`1,124 B`, `FNV-1a=0x05D7D95D`) verified | **PASS** |

*CPU load, energy & timing note:* Clocks: MPS2-AN386 `hw_clk=25 MHz`, PS reference `80 MHz`, headroom target `160 MHz`. QEMU TCG leaves `DWT->CYCCNT = 0` even with `-icount shift=0`, so timing uses `model/cycle_model.hpp` plus QEMU `-d in_asm,exec,nochain -dfilter` executed instruction counts: **exact non-BIST** `layer2_classify_event` = **`222.7 insns/pulse`** (`324.0` incl. boot BIST) and `layer1_process_half` = **`125.3 insns/sample-pair`** (`171.6` incl. boot BIST). Modeled CPU load: `normal` (5,400 ev/s) = `82.4%` L1 + `1.7%` L2 (**`84.1%`** @ 80 MHz / `42.1%` @ 160 MHz); `high_count` (8,080 ev/s) = **`88.1%`** @ 80 MHz (`44.1%` @ 160 MHz); `burst_20k` (18,260 det / 23,280 true ev/s) = `100.2%` L1 + `6.1%` L2 (**`106.3%`** @ 80 MHz / **`53.1%`** @ 160 MHz). Illustrative datasheet-based energy estimate (`14.4 mW @ 80 MHz` STM32L4-class): **`45.3–47.9 nJ/pulse`** (L2 classify).

*FPGA RTL accelerator (`rtl/hemopulse_l1_accel.v`, stretch goal):* Pure Verilog-2001 II=1 (1 sample-pair/clock) realization of Layer 1 — Vivado `xsim` **13/13 parity + 6/6 edge-case `PulseEvent`s bit-exact** vs C, Verible `0` lint warnings, Vivado 2026.2 Artix-7 (`xc7a35ticsg324-1L`) OOC synth: **`1,639` LUTs (7.88%), `942` FFs (2.26%), `0` DSPs, `0` BRAMs, post-synth `Fmax = 68.52 MHz` (`13.7×` over 5 MSPS)**, eliminating the 80 MHz software capture bottleneck.

## 3. Accuracy, Calibration, Error Budget & Baseline Comparison

- **Unit tests (`tools/test_q16_bounds.c`):** ALL 14 sections PASSED — Q16.16 sat, `isqrt_u64`, extreme AUC overflow, **Poisson Lambert-W0 LUT err = `0.000265`**, 100k rand `q16_ratio_u32` (`max_err = 1 LSB`), `hp_fnv1a_update`, 7 B partial-write `HISTOGRAM`+`LOG_DIGEST`, bead cal, `hp_run_bist` (`0x3ff`), `AUTO_GAIN_REDUCE`, mid-run `CH1_FAULT` full zeroing, doublet conservation, `ch2_consec_zero` latch, and `TRUNC_END → COINCIDENT`.
- **Overlap trainer (`abstain_margin = 1.00`):** Synthetic val/held-out `FP32 = 99.25%/99.35%`, `Q16 = 99.25%/99.35%` (`0.00%` loss, `maxLogitErr = 0.000225`, `ECE = 0.0195/0.0209`). Waveform-extracted `overlap_heavy` (`n=367`): **`100.00%` FP32 & Q16** (`ECE = 0.0130`, `cov = 99.7%`). Live `ambiguous_overlap`: **`282/290` matched `UNKNOWN (97.2%)`**, mean conf `53.2%`.
- **Full-stream FP32 vs. Q16.16 error budget** (identical-window pulses; `94–109` boundary threshold-split events excluded): `dH ≤ 0.151 fL`, `dWeff ≤ 0.208 µs`, `dFF ≤ 0.0179`, `dSR ≤ 0.0326`, **`dMCV ≤ 0.00001 fL`**, **`dRDW ≤ 0.083%`**, **`dMPV ≤ 0.00001 fL`**.
- **Classical baseline vs. Hybrid Q16.16:** `normal`: `96.6%` → **`99.2%`** (overlap `25.0%` → **`100.0%`**, `MCV` err `1.17` → **`0.09 fL`**); `overlap_heavy`: `79.3%` → **`99.7%`** (`46.9%` → **`99.0%`**); `off_axis_heavy`: `73.7%` → **`100.0%`** (`20.0%` → **`100.0%`**); `domain_shift`: `82.9%` → **`99.3%`** (`42.9%` → **`97.1%`**); **5-seed MC domain shift**: baseline `83.8–87.5%` → hybrid **`98.9–100.0%`**.
- **Coincidence correction (2-cell doublet conservation, `RawErr → CorErr` vs true RBC count):** `normal` `-0.5% → +0.5%`; `high_count` `-0.7% → +0.3%`; `very_high_conc` `-33.2% → -8.2%` (`Loss=14.4%`); `burst_20k` `-50.6% → -16.1%` (`20.3%`); `compound_high_conc_clog_macro` `-38.9% → +0.6%` (`21.4%`).
- **Independent hidden generator (`tools/hidden_gen_sim.py`):** triangle (`99.3%/99.2%`), gamma-skew (`99.4%`), shot noise (`99.1%`), mid-run clog (`94.3%`), mid-run `CH1`/`CH2` disconnects (`98.9–99.7%`, faults latched, `CH1` bins zeroed), bead-cal `0.88×/1.12×` shifts (`9.73→0.17 fL`, `10.64→0.09 fL`), true Poisson `τ=7..18 µs` (`CorErr`: `-50.1→-5.6%`, `-65.3→-21.1%`, `-75.9→-21.8%`, `-83.7→-24.2%`). Known future work: heavy-tail Lorentzian tails (`79.8%`) and unimodal-looking platelet clumps (`clump_overlap`).
- **Bead gain calibration (`1.15×` shift, true MCV `87.76 fL`):** uncal `101.02 fL` (`13.26 fL` err) → cal **`87.85 fL` (`0.09 fL` err)**.
- **Noisy tiny-PLT MAF sweep (`2.5–6.0 fL, σ = 12`):** `1` tap `31.2%` (`0` FP) → `2` taps `68.8%` (`1` FP) → `4` taps **`93.0%` (`1` FP)** → `8` taps **`100.0%` (`1` FP)**.

Vector charts: [docs/plots/](plots/) · Printable 1-page PDF: [report_1page.pdf](report_1page.pdf) · 5-min pitch: [pitch_5min.md](pitch_5min.md).
