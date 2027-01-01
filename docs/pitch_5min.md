# HemoPulse — 5-Minute Pitch Deck, Timed Script & Judge Q&A

> Academic exercise only. All data comes from synthetic dual-channel pulse streams (`tools/pulse_gen.py`) — not for clinical or diagnostic use.

---

## Time Budget Overview (Exact `5:00`)

| Slide | Window | Duration | Core Goal | Visual / Asset |
| :-: | :-: | :-: | --- | --- |
| 1 | `0:00–0:30` | `30 s` | Hook & physical problem | Dual-channel pulse sketch (`RBC`, `PLT`, `16–36 fL` overlap) |
| 2 | `0:30–1:15` | `45 s` | 3-layer RTOS & zero-float guarantee | Architecture block diagram + `22.4 KB / 32 KB` SRAM bar |
| 3 | `1:15–2:00` | `45 s` | DSP, Q16.16, `W_eff`, overlap model & Poisson LUT | `docs/plots/maf_tradeoff.svg`, `docs/plots/volume_histograms.svg` |
| 4 | `2:00–2:50` | `50 s` | Measured results, baseline lift & real bugs caught | `docs/plots/baseline_vs_hybrid.svg`, `docs/plots/fp32_error_budget.svg` |
| 5 | `2:50–3:40` | `50 s` | Live terminal demo | `./tools/demo.sh` (live output) |
| 6 | `3:40–4:25` | `45 s` | Honest 80 MHz limit & STM32L4 `ADC_AWD1` gating | `docs/plots/cpu_load.svg`, `docs/plots/coinc_correction.svg` |
| 7 | `4:25–5:00` | `35 s` | Closing & Nucleo-L476RG roadmap | `docs/report_1page.pdf` summary QR / handout |

**Total:** `30 + 45 + 45 + 50 + 50 + 45 + 35 = 300 s (5:00)`.

---

## Slide-by-Slide Outline & Timed Speaker Script

### Slide 1 — Hook & The Physical Ambiguity (`0:00–0:30`, 30 s)

**On slide:**
- Title: **HemoPulse** — Real-Time Fixed-Point Hematology DSP on `< 32 KB` SRAM
- Two waveforms at `5 MSPS` (`0.2 µs/sample`): Ch1 Impedance (`10 cnt/fL`) + Ch2 Forward Scatter (`k_RI × Ch1`)
- Highlight box: `16–36 fL` overlap zone — **Giant PLT (`k_RI ≈ 0.30`) vs. RBC Fragment (`k_RI ≈ 0.82`)**

**Speaker script:**
> "At 5 million samples per second, a hematology analyzer has **200 nanoseconds** per sample pair to separate tiny platelets from red blood cells. On impedance alone, a giant platelet and a hemoglobin-rich red-cell fragment look *identical* between 16 and 36 femtoliters — a classical threshold flips a coin. **HemoPulse** solves that ambiguity deterministically in **pure Q16.16 fixed-point C**, inside **under 32 kilobytes of SRAM**, with zero floating-point instructions and zero dynamic heap."

---

### Slide 2 — 3-Layer RTOS & Zero-Float Guarantee (`0:30–1:15`, 45 s)

**On slide:**
- 3 horizontal swimlanes:
  - **L1 `Pulse_ISR_Task` (Prio 4, highest):** `ADC1+ADC2` Dual @ 5 MSPS (`TIM2_TRGO`), `DMA1_Channel1` ping-pong `2×512×4 B` (`ADC_CDR`), **`ADC_AWD1`** 0-cycle watchdog, MAF, baseline/MAD, 32 B envelope. *Zero classifier logic.*
  - **L2 `Classify_Task` (Prio 2, medium):** Q16.16 features, artifact gates, linear overlap model, histograms, Poisson LUT.
  - **L3 `Telemetry_Task` (Prio 1, lowest):** Resumable non-blocking **`USART2`** (`CRC-16/CCITT` + `FNV-1a` chain).
- Lock-free IPC: `SPSC 256×32 B (8 KB)` + `SPSC 64×24 B (1.5 KB)` + double-buffered seqlock. **Zero mutexes.**
- Target: **STM32L476RG @ 80 MHz** (1 MB Flash, 128 KB SRAM [`< 32 KB` used], `100 µA/MHz` LDO / `39 µA/MHz` SMPS; QEMU `mps2-an386` = CI harness only)
- Proof badge: `ARM_CM3` FreeRTOS port | `CPACR` FPU off | `-mfloat-abi=soft -Werror` | `audit_elf.py --forbid-l2-div64: 0 VFP, 0 soft-float, 0 div64`

**Speaker script:**
> "To prevent priority inversion, our FreeRTOS V11.1.0 firmware never shares a mutex across layers. Layer 1 sits at priority 4 with zero classifier logic, draining a 4-kilobyte DMA ping-pong buffer into a lock-free 256-slot single-producer ring — absorbing **12.8 milliseconds** of complete Layer 2 stall at 20,000 events per second. Layer 3 reads a double-buffered seqlock snapshot, so stalling UART can never drop a cell pulse. We allocate strictly statically — zero heap — and prove zero float mathematically: we compile with the `ARM_CM3` port, disable `CPACR` in startup, and run `audit_elf.py` on the final ELF to assert **zero VFP ops and zero soft-float symbols**."

---

### Slide 3 — DSP, Q16.16, `W_eff`, Overlap Model & Poisson LUT (`1:15–2:00`, 45 s)

**On slide:**
- Left: `4-tap shift-only MAF` (zero multiplies, `2×` noise reduction; `tiny_plt_noisy`: `31.2% → 93.0%` @ 4 taps, `100.0%` @ 8 taps) + idle-gated Q16.16 baseline/MAD + 4-sample debounce
- Center: **$W_{\text{eff}} = \frac{\text{AUC}_{\text{ch1}}}{\text{peak}_{\text{ch1}}} \times 0.2\,\mu\text{s}$** — amplitude-independent!
- Right: 4-feature quantized linear model (`[V_fl, S_ratio, W_eff, FF]`, `abstain_margin=1.00`) + 16-entry calibrated confidence LUT (`ECE = 0.0195/0.0209` synth, `0.0130` `overlap_heavy`) + **`UNKNOWN` abstention** (`282/290 = 97.2%`)
- Bottom pill: 128-entry Flash **Lambert-$W_0$** Poisson LUT (`512 B` Flash, max abs err `0.000265`) + histogram-based `isqrt_u64` indices (no raw AUC / `∑V²` overflow!)

**Speaker script:**
> "Naively stuffing raw pulse area into Q16.16 overflows by 37× on a saturated pulse. We keep raw sums in `uint32_t` inside Layer 1, normalize AUC, and compute MCV, RDW, and MPV directly from 128-bin RBC and 64-bin PLT histograms with `uint64_t` and integer `isqrt_u64`. Our killer feature is effective width, `AUC / peak`, which cancels gain and threshold shifts. In the 16-to-36 femtoliter overlap zone, a 4-feature quantized linear model — trained offline with **0.00% quantization loss**, **99.25–99.35% synthetic**, and **100.00% waveform `overlap_heavy` (`ECE = 0.0130`)** — refuses to guess whenever margin collapses (`282/290` matched `UNKNOWN` on `ambiguous_overlap`). High-concentration coincidence combines exact 2-cell doublet recovery with a 128-entry Flash Lambert-$W_0$ lookup table accurate to `0.000265`."

---

### Slide 4 — Measured Results, Baseline Lift & Real Bugs Caught (`2:00–2:50`, 50 s)

**On slide:**
- Embed `docs/plots/baseline_vs_hybrid.svg`
- Key scoreboard:
  - **`31/31`** Host C == independent C++17 model bit-exact (incl. histograms, mid-run `CH1_FAULT` & CSV); **`31/31`** expected flags; **`2,394/2,394`** UART frames valid + 1-bit flip tamper rejection
  - **`18/18`** Host == C++ == QEMU CI fields + RBC/PLT histograms bit-exact (`12/12` frames, `1,124 B`, `FNV-1a=0x05D7D95D`)
  - **STM32L476RG RM0351 target (`firmware/target_stm32l4/`):** `ADC1+ADC2` Dual @ 5 MSPS, `DMA1_Channel1`, `ADC_AWD1`, `USART2`, `< 32 KB` SRAM linker guard (`make target-stm32l4 && make audit-stm32l4`)
  - Baseline → Hybrid: `normal 96.6→99.2%` (`ovl 25.0→100.0%`), `overlap_heavy 79.3→99.7%` (`46.9→99.0%`), `off_axis_heavy 73.7→100.0%` (`20.0→100.0%`), `domain_shift 82.9→99.3%` (`42.9→97.1%`); 5-seed MC domain shift `83.8–87.5% → 98.9–100.0%`
  - FP32 vs Q16.16 error: `dMCV ≤ 0.00001 fL`, `dRDW ≤ 0.083%`, `dMPV ≤ 0.00001 fL` (identical-window `dH ≤ 0.151 fL`, `dWeff ≤ 0.208 µs`, `dFF ≤ 0.0179`, `dSR ≤ 0.0326`)
  - `23,280 ev/s` burst + 10 ms L2 stall → **`0 drops`** (`178/256`); QEMU FreeRTOS `STALL_L2 (11/256)`, `STALL_L3_OVF (64/64, 25 L3 drops, 0 L1 drops)`, `BURST (297 ev, 0 drops)`
- Footer strip: **4 Real Bugs Caught** — seqlock off-by-one · M-shape `exp(+4.5)` typo · `.ARM.exidx` LMA overlap · QEMU `SYS_EXIT_EXTENDED`

**Speaker script:**
> "Against a classical volume-threshold baseline, hybrid Q16.16 jumps overlap-zone accuracy from **20–47% to 97–100%** across overlap-heavy, off-axis M-shape, and held-out domain-shift streams — and **98.9–100.0%** across 5-seed Monte Carlo domain shift — with index drift under `0.083%` RDW and `0.00001` femtoliters MCV versus double precision. All **31 test cases** match bit-for-bit between C firmware and our independent C++17 model, all **2,394 UART frames** validate with tamper rejection, and **18/18 fields** plus histograms match 3-way on QEMU Cortex-M4. Even against an independent adversarial generator with triangle, gamma-skew, shot noise, and mid-run disconnects, it holds **94–99.7%**. Best of all, our test bench caught real bugs immediately — seqlock off-by-one, M-shape double-negative, `.ARM.exidx` linker overlap, `TRUNC_END` misrouting, and mid-run `CH2` silent-channel latching."

---

### Slide 5 — Live Demo Sequence (`2:50–3:40`, 50 s)

**On slide:**
- Live terminal running `./tools/demo.sh` (font size ≥ 16 pt, dark high-contrast theme)
- Checklist badges: `[1] Compound` · `[2] Ch1 Fault` · `[3] Ch2 Fault` · `[4] UNKNOWN` · `[5] Bead Cal` · `[6] BIST` · `[7] CRC + FNV-1a`

**Speaker script (run `./tools/demo.sh` just before speaking at `2:50`, narrate as output prints):**
> "Let's run `tools/demo.sh` live. First, a compound stream combining high concentration, partial clog, and macrocytosis — every independent flag fires together, including `AUTO_DILUTION` at our 12% coincidence threshold. Second, `ch1_fault`: stuck rail triggers `CH1_FAULT` and **forces cell counts and histograms to zero** with no spurious drift flag. Third, `ch2_fault`: flat scatter channel degrades safely — still counting clear RBCs and PLTs with `weff_ema` active while marking overlap-zone cells `UNKNOWN`. Fourth, `ambiguous_overlap` abstains cleanly (**282/290 matched `UNKNOWN`, 97.2%**, mean conf `53.2%`). Fifth, `domain_shift` (`1.15×` gain) before versus after `--cal-bead` polystyrene calibration brings MCV error from **`12.88` down to `0.11 fL`** (`true=84.65 fL`). Finally, `--bist` passes power-on self-test (`0x3ff`), and every UART frame passes `CRC-16/CCITT` plus the rolling `FNV-1a` run-log digest."

*Fallback if terminal/projector lags:* Have pre-captured output of `./tools/demo.sh` open in a second tab (clearly labeled *recorded prior to pitch*) and re-run `make demo` live during Q&A.

---

### Slide 6 — Honest 80 MHz Limit & STM32L476RG `ADC_AWD1` Solution (`3:40–4:25`, 45 s)

**On slide:**
- Embed `docs/plots/cpu_load.svg`
- Two crisp callouts:
  - **Layer 2 (`Classify_Task`):** max **`327 cyc` (`4.09 µs @ 80 MHz`)** — **3.7× headroom** under the `15 µs` limit (`1.7–6.1%` CPU), illustrative LDO-class energy **`45.3–47.9 nJ/pulse`** (`100 µA/MHz` LDO; SMPS **`39 µA/MHz` = `3.12 mA` @ 80 MHz**)
  - **SW-polling CPU load @ 80 MHz (`normal` / `high_count` / `burst_20k`):** **`84.1%` / `88.1%` / `106.3%`** — showing why blind polling saturates 80 MHz!
- Honest note: QEMU `mps2-an386` is **CI emulation only** (no STM32L476 machine) and TCG reads `DWT->CYCCNT = 0`, so cycle numbers come from `CycleModel`. Exact non-BIST QEMU `-d in_asm,exec,nochain -dfilter` executed counts (`HP_SKIP_BIST`): **`layer2_classify_event = 222.7 insns/pulse`** (`2,895/13`; vs `324.0/pulse` incl. BIST), **`layer1_process_half = 125.3 insns/sample-pair`** (`641,701/5,120`; vs `171.6/pair` incl. BIST).
- **Native STM32L476RG hardware solution (`firmware/target_stm32l4/`):** **`ADC_AWD1`** Analog Watchdog monitors Ch1 at **0 CPU cycles** while idle; **`DMA1_Channel1`** circular ping-pong packs `ADC_CDR` @ 5.000 MSPS (`TIM2_TRGO`); **ART Accelerator** gives 0-wait-state Flash @ 80 MHz; **SMPS** cuts active draw `100 → 39 µA/MHz`!
- Stretch strip: `--cal-bead` · `selftest.c` BIST (`0x3ff`) · `FNV-1a` digest & chunked 32-bin histograms · IRQ/STIR `FromISR` wakeup (`IPSR=16`) · `WFI` low-power idle (`19`) · pure 32-bit `UDIV` in L2 · Q16.16 L1 baseline/MAD

**Speaker script:**
> "We want to be completely transparent about hardware limits. Classification takes at most **327 cycles — 4.1 microseconds at 80 MHz**, 3.7× below the 15-microsecond requirement — roughly **45 to 48 nanojoules per pulse** on LDO baseline power, and **222.7 exact non-BIST ARM instructions per pulse** in CI. Blind software polling at 5 MSPS needs **125.3 instructions per sample pair** (**106.3% CPU at 80 MHz** during peak burst) — so we designed purely for **STM32L476RG's on-chip peripherals**: **`ADC_AWD1`** watches Channel 1 at **zero CPU cycles** while idle, **`DMA1_Channel1`** circular ping-pong captures `ADC1+ADC2` bursts in hardware, the **ART Accelerator** keeps Flash at zero wait states at 80 MHz, and the **SMPS** cuts active current from 100 down to **39 microamps per MHz**."

---

### Slide 7 — Closing & Nucleo-L476RG Roadmap (`4:25–5:00`, 35 s)

**On slide:**
- **4-step Nucleo-L476RG Roadmap:** `1.` Flash `build/hemopulse_stm32l4.elf` onto **Nucleo-L476RG** (80 MHz, 1 MB Flash, 128 KB SRAM, `< 32 KB` used) → `2.` Benchtop AFE + polystyrene bead calibration → `3.` Verify `ADC_AWD1` wake latency, `USART2` DMA FIFO & IWDG recovery → `4.` Multi-seed domain-shift regression CI
- Reproducible commands: `make test` · `make target-stm32l4 && make audit-stm32l4` · `make parity-qemu` · `make demo`
- Handout: `docs/report_1page.pdf` + `docs/plots/*.svg`

**Speaker script:**
> "Everything we showed is reproducible from four commands — `make test`, `make target-stm32l4`, `make parity-qemu`, and `make demo` — with every chart and our one-page PDF generated straight from measured JSON output. Next on real hardware: flash onto a **Nucleo-L476RG**, validate `ADC_AWD1` wake latency against a benchtop analog front-end and polystyrene beads, and lock in `USART2` DMA FIFO plus watchdog recovery. HemoPulse proves clinical-grade embedded discipline — deterministic, zero-float, fault-safe, and honest about its margins — on a single STM32L476RG inside 32 kilobytes of RAM. Thank you; happy to take questions."

---

## Live Demo Runbook (`tools/demo.sh` Pre-Flight Checklist)

1. Run `make host model` ahead of time so the demo starts instantly.
2. Verify terminal is `>= 110 cols × 35 rows`, font `>= 16 pt`, clean repository root directory.
3. Confirm `build/hemopulse_host` supports `--bist` and `--cal-bead` (note: `tools/demo.sh` gracefully prints a fallback note if running an older binary).
4. Execute `./tools/demo.sh` (or `make demo`). Expected runtime: `< 3 s`.
5. Keep `docs/report_1page.pdf` and `docs/plots/baseline_vs_hybrid.svg` open in a viewer tab in case a judge asks to zoom into a figure.

---

## Top 10 Tough Judge Q&As

1. **Q: How do you *prove* zero floating-point anywhere in the firmware binary?**
   A: FreeRTOS uses `portable/GCC/ARM_CM3/port.c` (never `ARM_CM4F`, which emits `vpush`/`vpop`), `Reset_Handler` clears `CPACR` CP10/CP11, flags enforce `-mfloat-abi=soft -ffreestanding -Wfloat-conversion -Wdouble-promotion -Werror`, and `tools/audit_elf.py --forbid-l2-div64` disassembles the final `.elf` — verifying **0 VFP instructions**, **0 `__aeabi_f*`/`__aeabi_d*` symbols**, clean `.ARM.attributes`, and **0 64-bit libgcc divisions** in `layer1_process_half` / `layer2_classify_event`.

2. **Q: Where does naive Q16.16 overflow, and how did you prevent it?**
   A: Two places: raw pulse AUC (`300 × 4095 = 1.23M >> 32,767.99`) and running `∑V²` for RDW. We keep Layer 1 accumulators in `uint32_t`, shift AUC (`>> 6`), compute dimensionless ratios via `q16_ratio_u32`, and compute MCV/RDW/MPV from integer histograms (`uint64_t` + `hp_isqrt_u64`). Unit tests in `tools/test_q16_bounds.c` verify Poisson LUT (`0.000265`), 100k random `q16_ratio_u32` (`max_err = 1 LSB`), `hp_fnv1a_update`, 7 B partial-write `HP_MSG_HISTOGRAM` + `HP_MSG_LOG_DIGEST`, bead cal, and `hp_run_bist (0x3ff)`.

3. **Q: Why does SW-polling Layer 1 run at 106.3% CPU on `burst_20k` at 80 MHz — doesn't that fail real-time?**
   A: The spec's `15 µs` limit is on **classification** (`Classify_Task`), which finishes in max `327 cyc` (`4.09 µs @ 80 MHz`, `1.7–6.1%` CPU, DS10198 L2 energy **`75.5–79.9 nJ/pulse`** LDO / **`32.4–34.3 nJ/pulse`** SMPS). On **STM32L476RG**, **`ADC_AWD1` (`bl1 ± 2*thr_hi`)** cuts `normal` from **`82.4% → 51.3%`** (`44.6%` quiet) and `high_count` from **`85.6% → 68.2%`** (`27.0%` quiet); peak `burst_20k` (`1.2%` quiet, ~2.4 pulses/half) hits **`105.4%`** in the unoptimized C cycle model, leaving active-loop optimization on Nucleo-L476RG silicon as the exact next step.

4. **Q: Did you measure `DWT->CYCCNT` directly in QEMU?**
   A: We enabled `DEMCR.TRCENA` and `DWT->CTRL.CYCCNTENA` in `main_target.c`, but QEMU's `mps2-an386` software TCG does not advance `DWT->CYCCNT` (reads `0` even with `-icount shift=0`). Rather than fabricating numbers, we explicitly report QEMU reads `0`, cite our documented ARM Cortex-M4 `CycleModel` (`model/cycle_model.hpp`), and also measure exact non-BIST executed Thumb-2 instructions (`HP_SKIP_BIST`): `layer2_classify_event = 222.7 insns/pulse` (`2,895/13`; vs `324.0/pulse` incl. BIST) and `layer1_process_half = 124.9 insns/sample-pair` (`639,240/5,120`; vs `171.6/pair` incl. BIST).

5. **Q: What if your hidden judge stream shifts gain, noise, or baseline?**
   A: First, `W_eff = AUC / peak` cancels gain and threshold shifts; `scatter_ratio = auc_ch2 / auc_ch1` cancels common-mode amplitude shift; idle-gated Q16.16 baseline/MAD tracks offset and noise dynamically. Second, `domain_shift` hits `99.3%` overall (`97.1%` overlap; 5-seed MC **`98.9–100.0%`** vs baseline `83.8–87.5%`). Third, `--cal-bead` recalibrates `inv_gain_fl_per_cnt_q16` directly from 50 fL polystyrene beads (`1.15×` shift: testbench `13.26 → 0.09 fL`, `true=87.76 fL`; `demo.sh` `12.88 → 0.11 fL`, `true=84.65 fL`).

6. **Q: How do you guarantee Layer 3 UART congestion can't drop pulses in Layer 1?**
   A: Strict priority hierarchy (`L1=4 > L2=2 > L3=1`), zero shared mutexes, lock-free SPSC rings, seqlock snapshots, and resumable non-blocking TX (partial writes resume next tick without spinning). In our full-L3-stall test on `compound_high_conc_clog_macro`, `l1_drop_cnt = 0` and every count, index, and non-L3 flag is bit-exact.

7. **Q: Why is `compound_high_conc_clog_macro` still able to flag `PARTIAL_CLOG` without a rate drop?**
   A: Classic clog triggers on `W_eff EMA ≥ 17.5 µs` *and* a windowed relative rate drop (`> 25%` below baseline / `< 4,500/s`). In a compound high-concentration run, arrival rate stays high even with a partial clog, so a secondary hard width ceiling (`W_eff EMA ≥ 19.5 µs`) catches severe narrowing independently. Meanwhile, adaptive coincidence thresholding (`max(18.5 µs, weff_ema + 3 µs)`) prevents clogged single RBCs from all being discarded as coincident pairs, preserving `MACROCYTIC` detection.

8. **Q: How does the system handle `ch2_fault` mid-run vs. `ch1_fault`?**
   A: On `ch1_fault` (flat/rail ADC), impedance is lost so counts cannot be trusted — firmware sets `HP_FLG_CH1_FAULT`, suppresses drift flags on the faulted channel, and zeroes reported RBC/PLT counts. On `ch2_fault` (flat scatter while Ch1 pulses), firmware latches `HP_FLG_CH2_FAULT`, keeps `weff_ema` and Ch1 clear-zone RBC/PLT counting running safely, disables the low-scatter bubble veto, and marks `16–36 fL` overlap events as `UNKNOWN` rather than guessing.

9. **Q: How do you prevent silent log tampering or corrupted UART telemetry?**
   A: Every frame uses `0xA5 0x5A` sync, version, message type, monotonic 16-bit sequence number, length, and `CRC-16/CCITT`. In addition, Layer 3 chains each emitted frame through a rolling 32-bit `FNV-1a` digest (`HP_MSG_LOG_DIGEST`, `0x04`), so deleting, reordering, or altering even one frame breaks verification immediately.

10. **Q: What is your real SRAM budget, and why is parity Flash larger than default Flash?**
    A: **STM32L476RG (`hemopulse_stm32l4.elf`)** uses **`FLASH=20,136 B`** (`1.9%` of 1 MB) and **`SRAM=22,368/32,768 B`** (`10,400 B` free). QEMU CI default is **`20,584 B` / `22,392 B`**; parity is **`40,244 B` / `22,384 B`** (`10,384 B` free) — larger Flash only because it embeds the 5,120-sample-pair (`20 KB`) shared binary stream in `.rodata` Flash (`0 B` extra SRAM). Zero heap; parity stack HWMs `L1=202/256, L2=321/384, L3=295/384` free words.
