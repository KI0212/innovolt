# HemoPulse — INNOVOLT PS 01

**Real-time dual-channel impedance & optical forward-scatter pulse analysis** for RBC and platelet counting, classification, and anomaly detection — designed purely for **STM32L476RG @ 80 MHz** (ARM Cortex-M4, 128 KB SRAM [`< 32 KB` static cap], 1 MB Flash, 3× 12-bit 5 MSPS SAR ADCs, `ADC_AWD1`, `DMA1_Channel1` circular ping-pong, `USART2` 2 Mbaud IRQ TX/RX rings, 100 µA/MHz LDO / 39 µA/MHz SMPS), implemented as pure-C **Q16.16 fixed-point** bare-metal firmware on **FreeRTOS V11.1.0** (zero FPU, zero soft-float, zero heap, zero 64-bit libgcc divisions across core firmware). Paired with a bit-exact **C++17 behavioural & instruction/energy model**, an in-repo **QEMU `mps2-an386` CI emulation harness** (no STM32L476 machine exists in QEMU), and GitHub Actions CI.

> **Academic Exercise Only.** Inspired by a 3-part-differential hematology analyzer (Coulter impedance + forward-scatter channel). Nothing in this repository is intended for clinical or diagnostic use. No physical STM32L476RG board run has been recorded yet — timing uses compiled Thumb-2 instruction counts in QEMU plus a calibrated model, not silicon `DWT->CYCCNT` cycles.

---

## Key Verified Results

| Constraint / Metric | Requirement | Verified Result | Status |
| --- | --- | --- | :-: |
| Fixed-point / no FPU / no div64 | Q16.16 only, zero float | `0` soft-float symbols, `0` VFP ops, `.ARM.attributes` clean, **`0` libgcc divisions (32- or 64-bit) across all core firmware functions** (`audit_elf.py --forbid-l2-div64`) | **PASS** |
| Classification latency | ≤ 15 µs (`1,200` cyc @ 80 MHz) | Max **`380 cyc` (`4.75 µs`)** modeled; **`290.5–301.7 insns/ev`** measured in `bench-load` (`268.7` on parity ELF, non-BIST) | **PASS** |
| Real-time capture (`5 MSPS` @ `80 MHz`) | `< 100%` CPU @ 20k ev/s | Fast stride-4 warmup + idle scan + `blk8` active window (`tools/bench_qemu_load.py`, incl. buffer #0, QEMU `-d exec,nochain`, `one-insn-per-tb=on`): `first_buf` **`25.0%`** (`4.00`), `quiet (σ=0.5)` **`21.0%`** (`3.36`), `normal` **`34.9%`** (`5.31`), `high_count` **`39.1%`** (`5.83`), **`burst_20k` `49.0%`** (`7.13 L1 insns/pair`, `44.5%` L1 + `4.4%` L2) | **PASS (insn est.)** |
| Total static SRAM | `< 32 KB` (`32,768 B`) | STM32L476RG: **`24,576 B`** (`8,192 B` free, incl. 2 KB `USART2` TX + 64 B RX rings) · QEMU CI: `22,392 B` (`10,376 B` free) | **PASS** |
| Flash footprint | Report | **`27,772 B`** STM32L476RG (`2.6%` of 1 MB) · QEMU CI: `27,772 B` def / `47,432 B` parity | **PASS** |
| FreeRTOS stack HWM (free) | No overflow | `L1: 181/256 w`, `L2: 324/384 w`, `L3: 294/384 w` free (parity run) | **PASS** |
| Queue overflow resilience ("zero drops") | ≥ 20k/s 100 ms, 0 queue drops | Host: 10 ms L2 stall **`0` L1 queue drops** (`122/256`), full L3 stall **`0` L1 queue drops** (`167` L3 drops). Note: *zero drops* means zero SPSC ring/DMA overflow, not 100% optical/Poisson separation (`burst_20k` detects `1,270/1,658 = 76.4%` due to physical Poisson overlap) | **PASS** |
| Model ↔ Firmware parity | Equivalent outputs | **`32/32`** Host C == C++17 bit-exact (incl. histograms, mid-run `CH1_FAULT` & CSV); **`18/18`** fields + RBC/PLT histograms bit-exact across **Host C == C++ == QEMU M4** | **PASS** |
| Anomaly & compound flags | All active flags | **`32/32`** expected flag checks pass (4 compound runs, `sustained_10k`, `progressive_clog`, `midrun_ch1_disconnect`, `midrun_ch2_disconnect`, `adc_sat` + `AUTO_GAIN_REDUCE`) | **PASS** |
| Watchdog path (`--use-awd1`) | End-to-end incl. 2 fL PLT | `normal`, `sustained_10k`, `burst_20k` match polling exactly; `ch1_fault` latches cleanly (1 IRQ/half, `AWD1IE` masked); **`tiny_plt_2fl_awd` (`2.0–2.4 fL`) `95/95`, `PLT_R=96.8%`** | **PASS** |
| UART CRC & tamper log | Framed CRC telemetry | Host: **`3,541/3,541`** valid + 1-bit flip rejected; QEMU: **`12/12`** (`1,124 B`, `FNV-1a=0x05D7D95D`) verified | **PASS** |
| Unit tests & BIST | Self-verification | **`22/22`** unit test sections pass (incl. `0.5`-count noise, ring-safe `drain()` reset, fast `blk4` first-buffer warmup + streaming reset, `OFF_AXIS` RBC counting, Poisson renewal, margin score, `HP_CMD_*`); boot BIST `mask=0x3ff` | **PASS** |
| CI workflow | Automated verification | [`.github/workflows/ci.yml`](.github/workflows/ci.yml) runs `test`, `audit-stm32l4`, `audit-elf`, `parity-qemu`, `bench-load` (incl. `first_buf`, fails on 0 insns), and `hidden-test` (checks `Summary:`, regression floors on the 3 known envelope FAILs, and fails on any new FAIL) | **PASS** |

---

## Architecture

```mermaid
flowchart LR
    ADC["STM32L476RG ADC1+ADC2<br/>Dual 12-bit @ 5.000 MSPS (TIM2_TRGO)"] -->|"DMA1_Channel1 ADC_CDR<br/>Circular ping-pong 2x512x4 B<br/>+ ADC_AWD1 (1-shot/half)"| L1["Layer 1: Pulse_ISR_Task<br/>Priority 4 (Highest)<br/>Stride-4 scan + blk8 active window<br/>Zero classifier logic"]
    L1 -->|"Lock-free SPSC Ring<br/>256 x 32 B (8 KB)"| L2["Layer 2: Classify_Task<br/>Priority 2 (Medium)<br/>Zero libgcc div Q16.16<br/>Tree + 4-feat Linear + Poisson LUT"]
    L2 -->|"SPSC Ring 64 x 24 B (1.5 KB)<br/>+ Double-buffered Seqlock"| L3["Layer 3: Telemetry_Task<br/>Priority 1 (Lowest)<br/>CRC-16/CCITT + Chunked Histograms<br/>+ Rolling FNV-1a Digest"]
    L3 -->|"2 KB TXEIE / 64 B RXNEIE"| UART["USART2 @ 2.000 Mbaud<br/>0xA5 0x5A Framed TX + HP_CMD_* RX"]
```

- **Real-time Layer 1 capture (`firmware/common/layer1_capture.c`):** Earlier per-sample polling required `~125 insns/pair` (and warmup buffer #0 took `~114 insns/pair` / `~58.6k` insns). Redesigned `warmup_blk4()` + `process_half_blk4()` seed `bl1/bl2/mad1` at stride-4 (`first_buf` **`4.00 insns/pair` / `25.0%` @ 80 MHz**), scan idle regions at stride-4, and integrate active pulse windows in 8-sample `blk8` boxcar steps with 2-sample peak-tip refinement, peak-relative tail cutoff + re-arm guard, and 3-half streak-debounced flat/rail fault detection. If the 4 skewed health points look flat/railed, `update_health_4pt()` scans the full half-buffer (until `streak == 3`) before counting it — preventing false faults on `0.5`-count low-noise streams while still latching real disconnects. Non-4 tap modes (`1/2/8`) use the generic per-sample path.
- **Race-free `ADC_AWD1` masking (`firmware/target_stm32l4/main_stm32l4.c`):** `ADC1_2_IRQHandler` clears `ADC_IER_AWD1IE` on the first hit so a channel held at `0` or `4095` fires **at most once per 102.4 µs DMA half** (zero starvation). `DMA1_Channel1_IRQHandler` (equal NVIC priority 5) clears `ADC_ISR_AWD1` and re-enables `AWD1IE` on half/full swap. Runtime window `[1, min(sat_level-1, bl1 + clamp(thr_hi, 12, 16))]` catches rail-low, rail-high, and `2.0 fL` platelets (`+20` counts).
- **Interrupt-driven `USART2` @ 2.000 Mbaud (`firmware/target_stm32l4/stm32l4_hw.c`):** `BRR = 80 MHz / 2,000,000 = 40` exact (`0.00%` error, `200 KB/s` capacity — >20× headroom over ~990 B periodic reports and covers peak flagged traffic). Static `2,048 B` TX ring (`TXEIE`) + `64 B` RX ring (`RXNEIE`) carry framed `0xA5 0x5A` CRC-16/CCITT commands:
  - `HP_CMD_START_RESET` (`0x10`) — race-free 3-stage quiesce → consumer-side `drain()` → resume reset across L1/L2/L3 (never resets `head` from a producer; preserves bead-calibrated gain).
  - `HP_CMD_CLEAR_FAULTS` (`0x11`) — clears latched channel faults (`CH1_FAULT`, `ch2_fault_latched`, saturation/drift/drop flags).
  - `HP_CMD_REQUEST_SUMMARY` (`0x12`) — triggers an immediate snapshot/histogram/digest dump.
- **Off-axis, Poisson & confidence upgrades (`firmware/common/layer2_classify.c`):**
  - `OFF_AXIS` M-shaped cells increment **`rbc_count`** (they are physical RBCs) while staying **excluded from `rbc_hist`** so MCV/RDW remain unbiased.
  - Coincidence recovery combines detected doublet conservation with a parameter-free Poisson geometric renewal estimator (`n_geom = obs_events² / obs_single`) and the 128-entry Flash Lambert-`W0` LUT (`τ = 10 µs`, max abs err `0.000250`), using a `coinc >> 1` RBC first-cell bias + proportional species split (cuts combined RBC+PLT MAE from `11.7%` to `9.5%` and halves `compound` RBC overcount to `+3.7%`).
  - The 16–36 fL overlap zone uses labeled calibration via `HP_CONF_LUT[]`; non-overlap gates reuse it as a monotonic normalized **margin score** (not a calibrated probability).
- **Telemetry protocol (`0xA5 0x5A`, `CRC-16/CCITT-FALSE`, monotonic `seq_no`):** `HP_MSG_SUMMARY` (`0x01`), `HP_MSG_FLAGGED` (`0x02`), chunked `HP_MSG_HISTOGRAM` (`0x03`, `4×32` RBC + `2×32` PLT), and rolling FNV-1a `HP_MSG_LOG_DIGEST` (`0x04`).
- **QEMU CI emulation harness (`firmware/target_mps2_an386/`):** Automated CI only (Handler-mode NVIC IRQ0 `FromISR` wakeup, `WFI` idle hook `idle_wfi=19`). `tools/run_qemu_parity.py` and `tools/bench_qemu_load.py` use `-accel tcg,one-insn-per-tb=on -d exec,nochain` (with `-singlestep` fallback) so **no QEMU disassembler (`in_asm`) is required** — verified on both QEMU 11.2.0 and Ubuntu `ubuntu-latest` QEMU 8.2.2 (GitHub Actions run `53110075653` passed all steps on `8ceb246`).

---

## Visual Highlights

| Classical Baseline vs Hybrid Q16.16 | STM32L476RG @ 80 MHz CPU Load |
| :-: | :-: |
| ![Baseline vs Hybrid accuracy](docs/plots/baseline_vs_hybrid.svg) | ![STM32L476RG CPU load at 80 MHz](docs/plots/cpu_load.svg) |
| **Coincidence Recovery (Raw → Corrected)** | **Noisy Tiny-PLT MAF Trade-off** |
| ![Coincidence correction](docs/plots/coinc_correction.svg) | ![MAF filter trade-off](docs/plots/maf_tradeoff.svg) |
| **Volume Histograms** | **Q16.16 vs FP32 Error Budget** |
| ![Volume histograms](docs/plots/volume_histograms.svg) | ![FP32 error budget](docs/plots/fp32_error_budget.svg) |

---

## Honest Accuracy, Detection Rates & Operating Envelope

`tools/pulse_gen.py` now uses **true Poisson arrivals** (no forced `≥ 31 µs` inter-arrival gap; only dilute `bead_cal` keeps an isolation gap), so random coincidences appear in every test-bench stream. Both **detection rate (`Det% = matched / true_events`)** and **selective accuracy (`SelAcc%`)** are reported:

- **Core test bench (`make test`, true Poisson arrivals):**
  - `low_count`: `Det=97.8%`, `SelAcc=96.7%`, `PLT_R=96.4%` (`MCV_e=0.35 fL`)
  - `normal` (`~5.6k Hz` Poisson): `Det=88.9%`, `SelAcc=89.9%`, `PLT_R=87.1%` (`MCV_e=0.16 fL`, overlap `25.0% → 100.0%`)
  - `high_count` (`10k Hz`): `Det=86.2%`, `SelAcc=84.8%`, `PLT_R=83.2%` (`MCV_e=0.26 fL`)
  - `sustained_10k` (`0.10 s`, `10k Hz`): `Det=86.1%`, `SelAcc=85.6%`, `PLT_R=81.5%` (`MCV_e=0.24 fL`)
  - `burst_20k` (`0.10 s`, `20k Hz` arrivals): `Det=76.4%` (`1,270/1,658`), `SelAcc=77.4%`, `PLT_R=67.2%` (`MCV_e=0.03 fL`)
  - `ambiguous_overlap`: `226/269` matched `UNKNOWN` (`84.0%`, `227` emitted), mean conf `53.7%`
  - **5-seed MC domain shift (overall):** baseline `75.8–81.0%` → hybrid **`82.0–89.7%`** under true Poisson arrivals.
- **Coincidence recovery (`RawErr → CorErr` vs true RBC cell count, incl. unresolved 3+-cell clusters):**
  - `normal`: `-21.0% → -7.0%` | `high_count`: `-34.6% → -8.0%` | `sustained_10k`: `-33.6% → -8.0%` | `very_high_conc`: `-66.8% → -10.0%` | `burst_20k`: `-53.1% → -16.1%` | `compound_high_conc_clog_macro`: `-78.9% → +3.7%`.
- **Full-stream FP32 vs Q16.16 error budget** (identical-window pulses): `dMCV ≤ 0.000015 fL`, `dRDW ≤ 0.073%`, `dMPV ≤ 0.000012 fL`, `dH ≤ 0.61 fL`, `dWeff ≤ 0.53 µs`, `dFF ≤ 0.041`, `dSR ≤ 0.057`.
- **On-device 50 fL bead calibration (`1.15×` gain shift):** test bench **`13.63 → 0.56 fL`** MCV error (`true=87.98 fL`); `demo.sh` **`11.52 → 0.81 fL`** (`true=85.77 fL`).
- **Independent adversarial hidden generator (`make hidden-test` → `PASS=10 WARN=3 FAIL=3 INFO=2`):**
  - Passes triangle (`99.2–99.3%`), gamma-skew (`99.7%`), shot noise (`99.4%`), mid-run clog (`93.5%`), mid-run `CH1`/`CH2` disconnects (`98.3–99.1%`, `CH1` bins zeroed), and bead-cal `0.88×/1.12×` shifts (`9.96→0.12 fL`, `10.45→0.19 fL`).
  - True-Poisson `τ = 7 / 10 / 14 / 18 µs` RBC error: **`-40.7→-4.6%`**, **`-50.6→-12.1%`**, **`-67.5→-12.4%`**, **`-76.6→-11.0%`**.
  - **Documented operating-envelope limits (`FAIL=3`):** heavy-tail Lorentzian pulses (`2_lorentzian`: `72.9%`, `PLT_R=68.2%`, `MCV_e=0.47 fL`), extreme overlap near paralyzable foldover (`6c_coinc_tau14`: `72.6%`; `6d_coinc_tau18`: `65.8%`, `λτ = 0.40 > 1/e = 0.368`), plus `5_plt_clumps` (`WARN`, `79.0%` — bimodal low-scatter clumps share `(h, s_ratio, W_eff)` with giant single PLTs).
- **QEMU timing & CPU reality check:** QEMU `mps2-an386` TCG does not advance `DWT->CYCCNT` (reads `0`). Exact compiled Thumb-2 instruction counts from **`make bench-load` (`tools/bench_qemu_load.py`, includes all L1 warmup & steady-state instructions, fails on 0 instructions):**
  - `first_buf (cold boot/reset, σ=0.5 cnt)`: **`4.00 L1 insns/pair` (`25.0%` @ 80 MHz)**
  - `quiet (σ=0.5 cnt)`: **`3.36 L1 insns/pair` (`21.0%` @ 80 MHz)**
  - `normal`: **`5.31 L1 insns/pair` (`33.2%`) + `290.5 L2 insns/ev` (`1.8%`) = `34.9%` total**
  - `high_count`: **`5.83 L1 insns/pair` (`36.4%`) + `293.3 L2 insns/ev` (`2.7%`) = `39.1%` total**
  - `burst_20k`: **`7.13 L1 insns/pair` (`44.5%`) + `301.7 L2 insns/ev` (`4.4%`) = `49.0%` total**
  - DS10198 datasheet-based L2 energy @ 80 MHz (model, not silicon-measured): **`94.0–96.8 nJ/pulse`** LDO (`24.0 mW`) / **`40.3–41.5 nJ/pulse`** SMPS (`10.3 mW`).
- **Pending real-hardware step (Nucleo-L476RG):** No physical board run is recorded in this repo yet. `main_stm32l4.c` enables `DWT->CYCCNT` and tracks both L1 (`g_l1_max_cycles`, `g_l1_sum_cycles`, `g_l1_half_calls`) and L2 (`max_classify_cycles`, `sum_classify_cycles`, `classify_calls`) cycles. Flash `build/hemopulse_stm32l4.elf` via `st-flash` / `openocd`, capture `USART2` at `2000000` baud (or read DWT variables via SWD), and verify pipeline/Flash wait-state overhead against the instruction-count numbers above.

---

## Prerequisites & Quick Start

- **Host build, model, tests, plots & PDF:** `gcc`, `g++`, `make`, `python3` (stdlib only).
- **ARM Cortex-M4 & QEMU:** `arm-none-eabi-gcc`, `arm-none-eabi-binutils`, `arm-none-eabi-newlib`, `qemu-system-arm`, then `make fetch-freertos`.

```bash
make host model              # Build Host C firmware + C++17 model
make test                    # 22-section unit tests + 32-case Poisson test bench + --use-awd1 check
make target-stm32l4 audit-stm32l4   # STM32L476RG RM0351 ELF + zero-float / <32 KB SRAM / zero-div64 audit
make audit-elf parity-qemu   # QEMU CI ELF audit + 3-way parity + FreeRTOS stress + 8.2/11.x insn counts
make bench-load              # Reproducible QEMU Thumb-2 L1+L2 load benchmark (quiet/normal/10k/burst_20k)
make hidden-test             # Independent adversarial hidden-generator suite
make demo                    # Live compound, fault, UNKNOWN, bead-cal, BIST & FNV-1a demo
make plots report-pdf        # Regenerate docs/plots/*.svg and docs/report_1page.pdf
```

---

## Documentation & Repository Layout

- **[1-Page Technical Report (PDF)](docs/report_1page.pdf)** · [Markdown source](docs/report_1page.md) · **[5-Minute Pitch](docs/pitch_5min.md)** · **[Study Guide](docs/study_guide.md)** · **[Architecture](docs/architecture.md)** · **[FMEA](docs/fmea.md)** · **[CI Workflow](.github/workflows/ci.yml)**
- `firmware/common/` (pure-C Q16.16 core, `hp_cmd_decoder`, fast-scan L1, Poisson/calibrated L2, L3, BIST) · `firmware/target_stm32l4/` (primary STM32L476RG RM0351 target) · `firmware/target_mps2_an386/` (QEMU CI harness only) · `firmware/host/` (host mock + `--use-awd1`) · `model/` (C++17 bit-exact model) · `tools/` (generators, tests, audits, `bench_qemu_load.py`, plots & PDF).
