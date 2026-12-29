# HemoPulse — INNOVOLT PS 01

**Real-time dual-channel impedance & optical forward-scatter pulse analysis** for RBC and platelet counting, classification, and anomaly detection — implemented as pure-C **Q16.16 fixed-point** bare-metal firmware on **FreeRTOS V11.1.0** (zero FPU, zero soft-float, zero heap, `< 32 KB` SRAM), paired with a bit-exact **C++17 behavioural & cycle/energy model**, an **ARM Cortex-M4 QEMU (`mps2-an386`)** target, and a **synthesizable Verilog-2001 Layer 1 FPGA accelerator**.

> **Academic Exercise Only.** Inspired by a 3-part-differential hematology analyzer (Coulter impedance + forward-scatter channel). Nothing in this repository is intended for clinical or diagnostic use.

---

## Key Verified Results

| Constraint / Metric | Requirement | Verified Result | Status |
| --- | --- | --- | :-: |
| Fixed-point / no FPU | Q16.16 only, zero float | `0` soft-float symbols, `0` VFP ops, `.ARM.attributes` clean, `0` 64-bit libgcc divisions in L1/L2 (`audit_elf.py --forbid-l2-div64`) | **PASS** |
| Classification latency | ≤ 15 µs (`1,200` cyc @ 80 MHz) | Max **`327 cyc` (`4.09 µs`)** modeled; **`222.7 insns/pulse`** exact non-BIST on QEMU Cortex-M4 | **PASS** |
| Total static SRAM | `< 32 KB` (`32,768 B`) | **`22,392 B`** default / **`22,384 B`** parity (`10,376–10,384 B` free, linker-enforced) | **PASS** |
| Flash footprint | Report | **`20,488 B`** default / **`40,148 B`** parity (embeds 20 KB shared vector + boot BIST) | **PASS** |
| FreeRTOS stack HWM (free) | No overflow | `L1: 202/256 w`, `L2: 321/384 w`, `L3: 295/384 w` free (parity run) | **PASS** |
| Burst & stall resilience | ≥ 20k ev/s for 100 ms, 0 drops | Host: **`23,280 ev/s`**, 10 ms L2 stall **`0` drops** (`178/256`), full L3 stall **`0` L1 drops**. QEMU: `STALL_L2` (`11/256`), `STALL_L3_OVF` (`64/64`, `25` L3 drops, `0` L1 drops), `BURST` (`297` ev, `0` drops) | **PASS** |
| Model ↔ Firmware parity | Equivalent outputs | **`31/31`** Host C == C++17 bit-exact (incl. histograms, mid-run `CH1_FAULT` & CSV); **`18/18`** fields + RBC/PLT histograms bit-exact across **Host C == C++ == QEMU M4** | **PASS** |
| Anomaly & compound flags | All active flags | **`31/31`** expected flag checks pass (4 compound runs, `progressive_clog`, `midrun_ch1_disconnect`, `midrun_ch2_disconnect`, `adc_sat` + `AUTO_GAIN_REDUCE`) | **PASS** |
| UART CRC & tamper log | Framed CRC telemetry | Host: **`2,394/2,394`** valid + 1-bit flip rejected; QEMU: **`12/12`** (`1,124 B`, `FNV-1a=0x05D7D95D`) verified | **PASS** |
| Unit tests & BIST | Self-verification | **`14/14`** unit test sections pass; zero-extra-SRAM boot BIST `mask=0x3ff` | **PASS** |
| FPGA RTL L1 accelerator | Stretch goal (5 MSPS) | Vivado `xsim` **`13/13` parity + `6/6` edge `PulseEvent`s bit-exact** vs C; Verible `0` warnings; Artix-7 **`1,639` LUTs, `942` FFs, `0` DSP, `0` BRAM, `Fmax = 68.52 MHz` (`13.7×` over 5 MSPS)** | **PASS** |

---

## Architecture

```mermaid
flowchart LR
    ADC["5 MSPS Dual ADC<br/>12-bit Ch1 (Imp) + Ch2 (Scat)"] -->|"DMA double-buffer<br/>2 x 512 x 4 B (4 KB)"| L1["Layer 1: Pulse_ISR_Task<br/>Priority 4 (Highest)<br/>MAF + Q16.16 BL/MAD + Hysteresis<br/>Zero classifier logic"]
    L1 -->|"Lock-free SPSC Ring<br/>256 x 32 B (8 KB)"| L2["Layer 2: Classify_Task<br/>Priority 2 (Medium)<br/>Pure 32-bit UDIV Q16.16<br/>Tree + 4-feat Linear + Poisson LUT"]
    L2 -->|"SPSC Ring 64 x 24 B (1.5 KB)<br/>+ Double-buffered Seqlock"| L3["Layer 3: Telemetry_Task<br/>Priority 1 (Lowest)<br/>CRC-16/CCITT + Chunked Histograms<br/>+ Rolling FNV-1a Digest"]
    L3 --> UART["Non-blocking UART<br/>0xA5 0x5A Framed Stream"]
```

- **Strict layer isolation & zero priority inversion:** No shared mutexes across layers. `Pulse_ISR_Task` never calls the classifier and never blocks on Layers 2 or 3.
- **Interrupt-driven DMA & low power (Cortex-M4):** `vApplicationTickHook()` triggers Handler-mode `DMA_HalfTransfer_IRQHandler` (NVIC IRQ0, `IPSR=16`, via `SCB_STIR`), waking `Pulse_ISR_Task` via `vTaskNotifyGiveFromISR()`. `vApplicationIdleHook()` executes `WFI` between bursts (`idle_wfi=19` on parity run).
- **Pure integer math:** FreeRTOS uses the pure-integer `ARM_CM3` port (not `ARM_CM4F`), `Reset_Handler` disables `CPACR` CP10/CP11, and `q16_ratio_u32` uses pure 32-bit `UDIV` (no `__aeabi_uldivmod` / `__aeabi_ldivmod` in `layer2_classify_event`).
- **Telemetry protocol (`0xA5 0x5A`, `CRC-16/CCITT-FALSE`, monotonic `seq_no`):**
  - `0x01` `HP_MSG_SUMMARY` — counts, coincidence-corrected counts, `MCV`/`RDW`/`MPV`, anomaly bitmask, gain, diagnostics.
  - `0x02` `HP_MSG_FLAGGED` — per-event class, Q0.8 confidence, contributing feature bitmask, and features (`24 B`).
  - `0x03` `HP_MSG_HISTOGRAM` — resumable chunked bins (`4×32` RBC `0–254 fL`, `2×32` PLT `0–31.5 fL`).
  - `0x04` `HP_MSG_LOG_DIGEST` — rolling FNV-1a 32-bit tamper-evident digest over all preceding wire frames.
- **Built-in reliability features:** zero-extra-SRAM boot BIST (`firmware/common/selftest.c`, `--bist`), on-device **50 fL reference-bead gain calibration** (`--cal-bead`), compound-safe independent 32-bit anomaly flags (incl. `AUTO_DILUTION`, `AUTO_GAIN_REDUCE`, `PARTIAL_CLOG`, `BIST_FAIL`, `CALIBRATED`), mid-run `CH1_FAULT` full count & histogram zeroing, and consecutive silent-Ch2 latching (`ch2_consec_zero >= 12`).

---

## Visual Highlights

| Classical Baseline vs Hybrid Q16.16 | CPU Load @ 80 vs 160 MHz |
| :-: | :-: |
| ![Baseline vs Hybrid accuracy](docs/plots/baseline_vs_hybrid.svg) | ![CPU load at 80 vs 160 MHz](docs/plots/cpu_load.svg) |
| **Coincidence Recovery (Raw → Corrected)** | **Noisy Tiny-PLT MAF Trade-off** |
| ![Coincidence correction](docs/plots/coinc_correction.svg) | ![MAF filter trade-off](docs/plots/maf_tradeoff.svg) |
| **Volume Histograms** | **Q16.16 vs FP32 Error Budget** |
| ![Volume histograms](docs/plots/volume_histograms.svg) | ![FP32 error budget](docs/plots/fp32_error_budget.svg) |

---

## Highlights & Measured Trade-offs

- **Overlap-zone classifier (`abstain_margin=1.00`, `firmware/common/model_params.h`):**
  - Synthetic val / held-out (`n=2,000` each): `FP32 = Q16 = 99.25% / 99.35%` (`0.00%` quantization loss, `ECE = 0.0195 / 0.0209`).
  - Waveform-extracted `overlap_heavy` (`n=367`): **`100.00%`** FP32 & Q16 (`ECE = 0.0130`, `cov = 99.7%`).
  - Live `ambiguous_overlap`: **`282/290` matched `UNKNOWN` (`97.2%`)**, mean confidence `53.2%`.
  - Baseline → Hybrid overlap-zone accuracy: `normal 25.0% → 100.0%`, `overlap_heavy 46.9% → 99.0%`, `off_axis_heavy 20.0% → 100.0%`, `domain_shift 42.9% → 97.1%`.
  - 5-seed Monte Carlo domain shift (overall): **`83.8–87.5% → 98.9–100.0%`**.
- **Full-stream FP32 vs Q16.16 error budget** (identical-window pulses; boundary threshold splits excluded): `dMCV ≤ 0.00001 fL`, `dRDW ≤ 0.083%`, `dMPV ≤ 0.00001 fL`, `dH ≤ 0.151 fL`, `dWeff ≤ 0.208 µs`, `dFF ≤ 0.0179`, `dSR ≤ 0.0326`.
- **Coincidence doublet recovery (exact 2-cell conservation, `RawErr → CorErr` vs true RBC count):**
  - `normal`: `-0.5% → +0.5%` | `high_count`: `-0.7% → +0.3%` | `very_high_conc`: `-33.2% → -8.2%` | `burst_20k`: `-50.6% → -16.1%` | `compound_high_conc_clog_macro`: `-38.9% → +0.6%`.
- **On-device 50 fL bead calibration (`1.15×` gain shift):** test bench `13.26 → 0.09 fL` MCV error (`true=87.76 fL`); `demo.sh` `12.88 → 0.11 fL` (`true=84.65 fL`).
- **Independent adversarial hidden generator (`tools/hidden_gen_sim.py`):**
  - Passes triangle (`99.2–99.3%`), gamma-skew (`99.4%`), shot noise (`99.1%`), mid-run clog onset (`94.3%`), mid-run `CH1`/`CH2` disconnects (`98.9–99.7%`, `CH1` bins zeroed), bead-cal `0.88×/1.12×` shifts (`9.73 → 0.17 fL`, `10.64 → 0.09 fL`), and cuts true-Poisson `τ=7..18 µs` RBC error (`-50.1→-5.6%`, `-65.3→-21.1%`, `-75.9→-21.8%`, `-83.7→-24.2%`).
  - Documented future work: heavy-tail Lorentzian pulses (`79.8%`, `PLT_R=64.8%`) and unimodal-looking platelet clumps (`clump_overlap`: `76.7%`, indistinguishable from giant single PLTs without higher-order shape features).
- **QEMU timing & CPU reality check:** QEMU `mps2-an386` software TCG does not advance `DWT->CYCCNT` (reads `0`), so cycle counts come from `model/cycle_model.hpp` alongside exact non-BIST executed Thumb-2 instructions (`-d in_asm,exec,nochain -dfilter`, `HP_SKIP_BIST`):
  - `layer2_classify_event`: **`222.7 insns/pulse`** (`2,895/13`; vs `324.0/pulse` incl. boot BIST).
  - `layer1_process_half`: **`125.3 insns/sample-pair`** (`641,701/5,120`; vs `171.6/pair` incl. boot BIST).
  - At 80 MHz, L2 consumes only `1.7–6.1%` CPU (`45.3–47.9 nJ/pulse` illustrative STM32L4-class estimate), while pure-software 5 MSPS capture saturates 80 MHz during peak burst (`106.3%` @ 80 MHz / `53.1%` @ 160 MHz).
- **FPGA RTL Layer 1 accelerator (`rtl/hemopulse_l1_accel.v`):**
  - Offloading Layer 1 to a tiny zero-DSP Verilog-2001 pipeline (II=1 sample-pair/clock) solves the 80 MHz capture bottleneck cleanly.
  - Synthesized out-of-context on **Artix-7 (`xc7a35ticsg324-1L`, Arty A7)** via Vivado: **`1,639` Slice LUTs (`7.88%`)**, **`942` FFs (`2.26%`)**, **`0` DSPs**, **`0` BRAMs**, **post-synth `Fmax = 68.52 MHz` (`13.7×` over 5 MSPS)**.

---

## Prerequisites

- **Host build, model, tests, plots & PDF:** `gcc`, `g++`, `make`, and `python3` (standard library only — no `pip` dependencies).
- **ARM Cortex-M4 & QEMU target:** `arm-none-eabi-gcc`, `arm-none-eabi-binutils`, `arm-none-eabi-newlib`, and `qemu-system-arm`:
  - Debian / Ubuntu: `sudo apt install gcc-arm-none-eabi binutils-arm-none-eabi libnewlib-arm-none-eabi qemu-system-arm`
  - Arch Linux: `sudo pacman -S arm-none-eabi-gcc arm-none-eabi-binutils arm-none-eabi-newlib qemu-system-arm`
  - Then fetch FreeRTOS-Kernel V11.1.0 into `third_party/`:
    ```bash
    make fetch-freertos
    ```
- **Optional RTL verification (`make verify-rtl`):** Vivado (`xvlog`, `xelab`, `xsim`, `vivado`) and Verible (`verible-verilog-syntax`, `verible-verilog-lint`). Auto-detected from `PATH` (with optional `VIVADO_BIN`, `VERIBLE_BIN`, and `RTL_WORK_DIR` overrides) or WSL2-to-Windows interop when available.

---

## Quick Start & Make Targets

```bash
# Train offline FP32 reference & validate on synthetic + waveform overlap pulses (safe dry-run by default)
python3 tools/train_classifier.py
# Regenerate firmware/common/model_params.h with chosen abstention margin:
python3 tools/train_classifier.py --abstain-margin 1.0 --write-header

# Build Host C firmware + independent C++17 behavioural model
make host model

# Run 14-section C unit tests + 31-case automated test bench
make test

# Run standalone BIST and 50 fL reference-bead calibration on Host C
./build/hemopulse_host --bist
./build/hemopulse_host --in build/demo/domain_shift.bin --cal-bead build/demo/ref_beads_50fl.bin --out build/demo/cal_out.json

# Build ARM Cortex-M4 ELF, enforce zero FPU/soft-float/<32 KB SRAM/0 div64 in L1&L2, and run on QEMU
make audit-elf
make qemu

# Run 3-way Host == C++ == QEMU parity, binary CRC/histogram/FNV-1a checks, FreeRTOS stress tests, & exact non-BIST insn counts
make parity-qemu

# Run live compound, CH1/CH2 fault, ambiguous UNKNOWN, bead-cal, BIST, & UART FNV-1a demo
make demo

# Run independent adversarial hidden-generator stress suite
make hidden-test

# Verify Verilog-2001 Layer 1 RTL accelerator (Verible + Vivado xsim + Artix-7 OOC synthesis; add --no-synth to skip synth)
make verify-rtl

# Regenerate vector SVG charts (docs/plots/*.svg) and 1-page printable PDF (docs/report_1page.pdf)
make plots report-pdf
```

---

## Documentation & Deliverables

- **[1-Page Technical Report (PDF)](docs/report_1page.pdf)** · [Markdown source](docs/report_1page.md)
- **[5-Minute Pitch Deck & Speaker Script](docs/pitch_5min.md)**
- **[Study Guide & Judge Q&A](docs/study_guide.md)**
- **[Architecture Summary](docs/architecture.md)** · **[Pulse Model Spec](docs/pulse_model_spec.md)** · **[FMEA Table](docs/fmea.md)**
- **[Vector Plots (`docs/plots/`)](docs/plots/)**

---

## Repository Layout

```text
.
├── docs/                        # 1-page report (MD + PDF), 5-min pitch, study guide, FMEA, spec, SVG plots
├── firmware/
│   ├── common/                  # Pure-C Q16.16 core: q16, spsc_ring, protocol, layer1/2/3, selftest, model_params.h
│   ├── host/                    # Standalone host mock (dual-ADC/DMA/UART, --bist, --cal-bead, stall injection)
│   └── target_mps2_an386/       # Bare-metal startup, 32 KB linker script, FreeRTOS ARM_CM3 port, IRQ0/STIR, WFI, UART0
├── model/                       # Independent C++17 behavioural model + Cortex-M4 cycle/energy estimator
├── rtl/                         # Synthesizable Verilog-2001 Layer 1 accelerator (hemopulse_l1_accel.v) + testbench
├── tools/                       # pulse_gen.py, hidden_gen_sim.py, train_classifier.py, test_q16_bounds.c,
│                                # audit_elf.py, run_testbench.py, run_qemu_parity.py, verify_rtl.py,
│                                # demo.sh, generate_plots.py, build_report_pdf.py
└── Makefile
```

---

## Key Engineering Bugs Caught by the Test Bench

1. **Seqlock double-buffer off-by-one** (`layer2_classify.c`) — writer and reader indexed opposite buffers until caught as `samples_processed=0`.
2. **M-shape generator double-negative** (`pulse_gen.py`) — `exp(+4.5)` shrank synthetic off-axis pulses 90×.
3. **`.ARM.exidx` overlap** (`mps2_an386.ld`) — `libgcc` unwind sections collided with `.data` LMA; fixed with `/DISCARD/`.
4. **Layer 3 retry duplicate frame** (`layer3_telemetry.c`) — retrying `publish_log_digest()` after partial flush emitted duplicate frames; fixed via `pending_kind`.
5. **Mid-run `CH1_FAULT` histogram leak** (`layer2_classify.c` & `main_host.c`) — finalized snapshot & zeroed bins before emitting `HP_MSG_HISTOGRAM`.
6. **Mid-run noisy-flat `CH2` disconnect** (`layer2_classify.c`) — cumulative 50% ratio missed `99/199 = 49.7%`; fixed with `ch2_consec_zero >= 12`.
7. **Merged `TRUNC_END` pulse trains counted as `SAT`** (`layer2_classify.c`) — collapsed `coinc_loss_pct` at `τ = 18 µs`; separated unclipped `TRUNC_END` → `COINCIDENT`.
