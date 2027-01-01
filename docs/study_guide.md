# HemoPulse Study Guide — Understanding & Defending the Design

This document explains *what* every part of this repository does, *why* each engineering decision was made, *what bugs were caught and fixed*, and *how to answer tough judge questions*. (Academic exercise only — no clinical claims.)

---

## 1. The Big Picture (Physical Problem)

A hematology analyzer pumps diluted blood single-file through a microscopic aperture (a tiny hole). Each cell produces **two simultaneous electrical pulses** sampled at **5 MSPS per channel** (1 sample pair every `0.2 µs`):

- **Channel 1 — Impedance (Coulter Principle):** A blood cell is a poor electrical conductor compared to saline. As it passes through the aperture, it briefly displaces saline and raises electrical resistance. The **pulse height is proportional to cell volume** (`10 ADC counts / fL` in our model).
  - **Platelets (PLT):** tiny (`2–20 fL` → `20–200` counts). Close to the electronic noise floor (`σ = 3–8` counts).
  - **Red Blood Cells (RBC):** much larger (`80–100 fL` normal → `800–1,000` counts). Microcytic (`< 80 fL`), Macrocytic (`> 100 fL`).
- **Channel 2 — Forward Scatter (Optical):** Measures laser light scattered at small angles. Depends on *both* size and **refractive index**.
  - Why do we need Channel 2? In the **overlap zone (`16–36 fL`)**, a **giant platelet** and a **small RBC fragment (schistocyte)** have the *same* impedance height! You cannot separate them with Channel 1 alone. Hemoglobin-rich RBC fragments have a higher refractive index → higher `Ch2 / Ch1` ratio (`~0.82`) than platelets (`~0.30`).

### Derived Indices (what the system reports per run)
- **MCV (Mean Corpuscular Volume, fL):** mean RBC volume. Low (`< 80`) = microcytic; high (`> 100`) = macrocytic.
- **RDW (Red Cell Distribution Width, %):** `100 × SD / MCV` (coefficient of variation). High (`> 14.5%`) = high anisocytosis (wide size spread).
- **MPV (Mean Platelet Volume, fL):** mean PLT volume.

---

## 2. How the Firmware Is Organized (`3 Mandatory RTOS Layers`)

Open [architecture.md](architecture.md) alongside this section.

```text
STM32L476RG ADC1+ADC2 Dual @ 5 MSPS (TIM2_TRGO) -> DMA1_Channel1 Ping-Pong (ADC_CDR, 4 KB)
       |                                          + ADC_AWD1 (0-cycle idle watchdog)
       v  (half-buffer ready every 102.4 us)
[Layer 1: Pulse_ISR_Task]      Priority 4 (HIGHEST) — NO classifier logic!
       |
       v  Lock-free SPSC Ring (256 x 32 B = 8 KB)
[Layer 2: Classify_Task]       Priority 2 (MEDIUM)  — Q16.16 math only!
       |
       v  Lock-free SPSC Ring (64 x 24 B = 1.5 KB) + double-buffered Seqlock Snapshot
[Layer 3: Telemetry_Task]      Priority 1 (LOWEST)  — USART2 TX, never blocks L1 or L2!
```

### Why NO mutexes between layers?
Mutexes allow **priority inversion**: if low-priority Layer 3 holds a mutex and waits on slow UART, high-priority Layer 1/2 get stuck waiting on Layer 3 and miss DMA deadlines. Instead:
- **Layer 1 → 2** and **Layer 2 → 3** use **lock-free SPSC ring buffers** ([spsc_ring.h](../firmware/common/spsc_ring.h)) with `__ATOMIC_ACQUIRE` / `__ATOMIC_RELEASE` barriers. Only the producer writes `head`; only the consumer writes `tail`.
- **Layer 2 → 3 summary stats** use a **double-buffered seqlock** (`snap_buf[2]` + `snap_seq`). Writer sets `snap_seq` odd while writing, then even when finished; reader checks that `snap_seq` was even and unchanged before/after copying.
- **Zero heap:** FreeRTOS is configured with `configSUPPORT_STATIC_ALLOCATION = 1` and `configSUPPORT_DYNAMIC_ALLOCATION = 0` (in `firmware/target_stm32l4/` and the QEMU CI harness [FreeRTOSConfig.h](../firmware/target_mps2_an386/FreeRTOSConfig.h)). All memory is reserved at compile time (`< 32 KB` SRAM linker-enforced on STM32L476RG's 128 KB physical SRAM).

### What happens if Layer 2 or Layer 3 stalls?
- **Layer 3 stalls indefinitely:** Layer 1 and Layer 2 keep running at full speed. Only optional *per-event flagged detail records* fill the 64-slot ring and increment `l2_telem_drop_cnt` (setting `HP_FLG_L3_DROP`). Aggregate counts, histograms, `MCV`, `RDW`, `MPV`, and all anomaly flags remain **100% exact**.
- **Layer 2 stalls briefly (e.g. 10 ms during `burst_20k`, `1,658` true merged events):** Layer 1 never waits — it buffers up to `256` events (`~12.8 ms` at 20,000 ev/s) inside `PulseEventRing`. In our test bench, a 10 ms stall peaks at `122/256` slots used with **`0` queue drops** (while full L3 stall records `167` L3 drops and `0` L1 drops). Note: *zero drops* means zero SPSC ring/DMA overflow — not 100% optical/Poisson separation (`burst_20k` detects `1,270/1,658 = 76.4%` due to physical overlap).

---

## 3. Layer 1: Signal Capture ([layer1_capture.c](../firmware/common/layer1_capture.c))

Layer 1 strictly obeys *"no classifier logic permitted here"*. It knows nothing about RBCs, PLTs, M-shapes, or coincidence. It only performs pure DSP waveform isolation:

1. **Fast-scan stride-4 / `blk8` capture + 4-tap shift-only MAF:**
   - Earlier per-sample polling required `~125 insns/pair` (`~7.8×` over STM32L476RG's `16 cyc/pair` budget). The redesigned `process_half_blk4()` scans idle regions at stride-4 (`2.26 insns/pair` quiet) and integrates active pulse windows in 8-sample `blk8` boxcar steps with 2-sample pair-average peak-tip refinement, peak-relative tail cutoff + `rearm` guard (`7.09 insns/pair` @ `burst_20k`). Non-4 tap modes (`1/2/8`) and 128-sample warmup use the generic scalar path.
   - `y[n] = (sum_of_last_4) >> 2` cuts white Gaussian noise standard deviation by $\sqrt{4} = 2\times$. On `tiny_plt_noisy` (`2.5–6.0 fL, σ = 12`) under true Poisson arrivals: **`1 → 26.7%`**, **`2 → 55.8%`**, **`4 → 81.7%`**, **`8 → 83.3%`**.
2. **Idle-only adaptive baseline & MAD noise estimate:**
   - Stored in **Q16.16** fixed point (avoiding rounding deadbands), with Ch2 baseline updates gated on idle Ch2 so a `ch1_fault` rail condition cannot drag Ch2 baseline into a false drift flag.
   - **Critical rule:** updated **only in `IDLE` state** (not inside a pulse!). Otherwise a burst of tall RBCs drags the baseline upward and hides tiny platelets.
   - Tracks noise via Mean Absolute Deviation (`mad += (|y - bl| - mad) >> 6`, every 8th idle sample). For Gaussian noise, `σ ≈ 1.253 × MAD`, so `thr_hi = clamp(6 × MAD, thr_hi_min=12, 160)` ≈ `4.8σ`.
   - **Hysteresis:** `thr_lo = thr_hi >> 1` (half of high threshold) plus a `4`-sample `END_HOLD` debounce prevents noise near the threshold from chopping one pulse into two fake pulses.
3. **Generic envelope extraction (`PulseEvent`, exact 32 bytes):**
   - Rather than copying 100+ raw ADC samples into the queue (which would explode the 32 KB SRAM budget!), Layer 1 accumulates `auc_ch1`, `auc_ch2`, `width_samples`, `peak_ch1`, `peak_ch2`, `t_peak_ch1`, and a simple monotonic extrema tracker (`peak1_ch1`, `valley_ch1`, `peak2_ch1`, `subpeak_cnt`) purely as waveform geometry.
   - Also checks per-half-buffer health: constant/rail-stuck ADC (`ch1_flat_streak >= 3` / `ch2_flat_streak >= 3` consecutive flat halves, or rail `min >= 4080` / `max == 0`) sets `CH1_FAULT` or `CH2_FAULT`; baseline outside `[128, 512]` sets `BASELINE_DRIFT_CHx`; clipped samples set `ADC_SAT_CHx`. `ADC1_2_IRQHandler` **masks `AWD1IE` on the first hit** (at most 1 IRQ/half when stuck at rail), and `DMA1_Channel1_IRQHandler` re-arms `AWD1IE` on swap with a tight `[1, bl1 + clamp(thr_hi, 12, 16)]` window catching `2.0 fL` PLTs.

---

## 4. Fixed-Point Q16.16 Math ([q16.h](../firmware/common/q16.h), [q16.c](../firmware/common/q16.c))

A **Q16.16** number is a signed 32-bit integer (`int32_t`) whose value is `raw / 65536`:
- Range: `[-32,768.0, +32,767.99998]`
- Step (resolution): $2^{-16} \approx 1.53 \times 10^{-5}$
- Add / Sub: plain integer `+` / `-` with 64-bit saturation check (`q16_add_sat`, `q16_sub_sat`).
- Multiply: `(int32_t)(((int64_t)a * b) >> 16)` — compiles to Cortex-M4's single-cycle integer **`SMULL`** instruction (zero float!).
- Square root (`hp_isqrt_u64`): classic bit-by-bit restoring integer square root — deterministic, zero LUT, zero float.

### Why we did NOT put raw AUC or `∑V²` into Q16.16
This is the #1 fixed-point trap in the problem statement:
- A saturated 300-sample pulse has raw `auc_ch1 = 300 × 4095 = 1,228,500`. In Q16.16 that **overflows** `32,767.999` by **37×** and silently wraps negative!
  - *Our fix:* Keep raw accumulators in `uint32_t` inside Layer 1; in Layer 2 store `auc_norm = auc_ch1 >> 6` (`≤ 19,195`), and compute dimensionless ratios (`W_eff`, `form_factor`, `scatter_ratio`) with `q16_ratio_u32`.
- Summing `volume²` across thousands of RBCs for RDW overflows `int32_t` too.
  - *Our fix:* Compute `MCV`, `RDW`, and `MPV` directly from the **128-bin RBC histogram** (`2 fL/bin`) and **64-bin PLT histogram** (`0.5 fL/bin`) at snapshot time using integer `uint64_t` accumulators + `hp_isqrt_u64` + `hp_udiv64_u32()` (cold snapshot paths only). Measured full-stream Q16.16 vs. FP32 error: **`dMCV ≤ 0.000015 fL`**, **`dRDW ≤ 0.073%`**, **`dMPV ≤ 0.000012 fL`** (`dH ≤ 0.61 fL`, `dWeff ≤ 0.53 µs`, `dFF ≤ 0.041`, `dSR ≤ 0.057`).

### How we PROVE zero FPU / zero soft-float
1. FreeRTOS uses **`portable/GCC/ARM_CM3/port.c`** instead of `ARM_CM4F`, because `ARM_CM4F` emits `vpush`/`vpop` VFP context-switch instructions!
2. `Reset_Handler` ([startup_mps2.c](../firmware/target_mps2_an386/startup_mps2.c)) clears `CPACR` bits `[23:20]` to disable the FPU hardware.
3. Compiled with `-mfloat-abi=soft -ffreestanding -Wfloat-conversion -Wdouble-promotion -Werror`.
4. [audit_elf.py](../tools/audit_elf.py) (`--forbid-l2-div64`) disassembles the final `.elf` and scans ALL core firmware functions plus linked global symbols — failing on **any** VFP mnemonic, **any** `__aeabi_f*` / `__aeabi_d*` soft-float symbol, bad `.ARM.attributes`, or **any 32- or 64-bit libgcc division** (`__aeabi_uldivmod`, `__aeabi_ldivmod`, etc.). Result: **`0` soft-float symbols, `0` VFP instructions, `.ARM.attributes` clean, `0` libgcc division calls or symbols across core firmware**.

---

## 5. Layer 2: Features, Classifier & Anomalies ([layer2_classify.c](../firmware/common/layer2_classify.c))

### The Killer Feature: Amplitude-Independent Effective Width (`W_eff`)
A normal pulse's base width at threshold `thr_lo` shrinks when gain drops or noise rises (threshold slices higher up the pulse). Instead, we compute:
$$W_{\text{eff}} = \frac{\text{AUC}_{\text{ch1}}}{\text{peak}_{\text{ch1}}} \times 0.2\,\mu\text{s}$$
For a Gaussian, $W_{\text{eff}} \approx 1.064 \times \text{FWHM}$ **regardless of pulse height, gain, or threshold**! That makes coincidence and clog detection resilient under domain shift.

### Decision Flow (ordered gates)
1. **Ch1 Fault:** Suppress counts (`rbc = 0, plt = 0`), flag `CH1_FAULT`.
2. **Bubble:** Giant volume (`≥ 165 fL`) with mismatched *low* scatter (`< 0.30`) → `CLASS_BUBBLE`, sets `FLAG_BUBBLE`, excluded from histograms. *(Checked before plain saturation so saturated air bubbles aren't mislabeled as plain `SAT`!)*
3. **Saturation / Truncation:** `HP_EVF_SAT_CH1` or truncated pulse → `CLASS_ARTIFACT_SAT`, excluded.
4. **Noise glitch:** `< 2.0 fL` or width `< 1.6 µs` → `CLASS_ARTIFACT_NOISE`, excluded.
5. **Off-Axis (M-shaped):** Cell grazed the aperture wall → `subpeaks ≥ 2`, `dip_depth ≥ 14%`, symmetric peaks (`min/max ≥ 0.72`), `W_eff ≥ 17.0 µs` → `CLASS_OFF_AXIS`. Counts in **`rbc_count`** (it is a physical RBC) while staying **excluded from `rbc_hist`** so MCV/RDW remain unbiased.
6. **Coincidence:** Two cells overlapped → `V_fl ≥ 145 fL`, OR `W_eff ≥ max(18.5 µs, weff_ema + 3 µs)` (with form-factor guard `>= 0.30` so heavy-tail Lorentzians aren't over-flagged), OR asymmetric twin peaks (`subpeaks ≥ 2` and `dip ≥ 10%`) → `CLASS_COINCIDENT`, excluded from histograms, counted toward coincidence correction.
   - *Subtlety:* Comparing `W_eff` against `weff_ema + 3 µs` lets unimodal clogged RBCs still enter the MCV estimate so `compound_high_conc_clog_macro` still detects `MACROCYTIC` alongside `PARTIAL_CLOG`!
7. **Clear PLT (`< 16 fL`) / Clear RBC (`≥ 36 fL`):** Verified against scatter ratio (unless `CH2_FAULT` is active, in which case scatter checks fall back safely).
8. **Overlap Zone (`16–36 fL`):** Quantized 4-feature logistic regression (`[V_fl, scatter_ratio, W_eff, form_factor]`) trained offline in [train_classifier.py](../tools/train_classifier.py) and stored as `const q16_16_t` in [model_params.h](../firmware/common/model_params.h):
   - **Overlap zone uses labeled calibration; other gates emit a monotonic margin score** mapped through `HP_CONF_LUT[]` (not calibrated probabilities outside `16–36 fL`).
   - If `|score| < 1.00` (`HP_OVL_ABSTAIN_MARGIN_Q16`), we **do not guess** — emit `CLASS_UNKNOWN` with low confidence (`ambiguous_overlap`: **`226/269` matched `UNKNOWN, 84.0%`, `227` emitted**, mean conf **`53.7%`**) and `HP_FEAT_MARGIN_LOW` in `feature_mask`.

### Paralyzable Poisson Coincidence Correction (Flash LUT)
When cells arrive randomly at true rate $R_{\text{true}}$ with aperture dead time $\tau = 10\,\mu\text{s}$, two cells within $\tau$ overlap:
$$R_{\text{obs}} = R_{\text{true}} e^{-R_{\text{true}} \tau} \iff x = u e^{-u} \quad (u = R_{\text{true}}\tau)$$
Inverting that equation requires the **Lambert $W_0$ function**, which is impossible to compute cheaply at runtime without floats. So `train_classifier.py` precomputes a **128-entry Q16.16 Flash LUT** for $u = -W_0(-x)$ on $x \in [0, 0.360]$ with linear interpolation (`512 B` of Flash, `0 B` of SRAM).
- Measured max absolute error vs. double-precision reference: **`0.000250`** (using an exact Q16.16 reciprocal multiply — zero 64-bit division! — alongside 19 unit-test sections in `tools/test_q16_bounds.c` incl. `OFF_AXIS` counting, Poisson renewal recovery, margin-calibrated confidence, and `HP_CMD_*` reset/fault-clear).
- Recovery combines detected doublet conservation + Poisson geometric renewal (`obs_events² / obs_single`, capped `4×`) + Lambert-`W0` `n_poisson`, distributing unresolved surplus proportionally across RBC and PLT. If estimated coincidence loss `≥ 12%`, assert **both** `FLAG_HIGH_CONC` and `FLAG_AUTO_DILUTION`.

### Compound-Safe Flags & Bead Calibration
Every sample/instrument flag (`MICROCYTIC`, `MACROCYTIC`, `HIGH_ANISOCYTOSIS`, `PARTIAL_CLOG`, `BUBBLE`, `BASELINE_DRIFT_CH1/2`, `ADC_SAT_CH1/2`, `CH1/2_FAULT`, `HIGH_CONC`, `AUTO_DILUTION`, `L1_OVERRUN`, `L2_DROP`, `L3_DROP`, `BIST_FAIL`, `CALIBRATED`, `AUTO_GAIN_REDUCE`) is an independent bit in a `uint32_t` bitmask — **never mutually exclusive `if / else if`**. All **`32/32`** expected flag checks pass (4 compound scenarios, `sustained_10k`, `progressive_clog`, `midrun_ch1_disconnect` `0` counts/bins, `midrun_ch2_disconnect` consecutive silent-Ch2 latch, `adc_sat` `AUTO_GAIN_REDUCE`, and `TRUNC_END → COINCIDENT` separation).

Partial clog triggers on **(a)** `W_eff EMA ≥ 17.5 µs` **and** observed rate drop (`< 4,500/s`), **or (b)** severe `W_eff EMA ≥ 19.5 µs` alone.

Optional **50 fL reference-bead calibration (`--cal-bead`)** rescales `inv_gain_fl_per_cnt_q16` against a known `1.15×` gain shift (and is preserved across `HP_CMD_START_RESET`): testbench **`13.63 → 0.56 fL`** MCV error (`true = 87.98 fL`, uncal `101.61` → cal `88.54 fL`); live `demo.sh` **`11.52 → 0.81 fL`** (`true = 85.77 fL`).

---

## 6. Behavioural Model & 3-Way Verification

- [hemopulse_model.cpp](../model/hemopulse_model.cpp) is an **independent C++17 re-implementation** of the entire Q16.16 Layer 1 + Layer 2 chain (it does NOT call `layer1_capture.c` or `layer2_classify.c`). **`32/32`** Host C == C++ runs match bit-exact (including histograms, mid-run `CH1_FAULT`, & CSV); **`3,541/3,541`** UART frames validate with 1-bit flip tamper rejection.
- **Independent hidden generator** (`tools/hidden_gen_sim.py`, **`PASS=10 WARN=3 FAIL=3 INFO=2`**): triangle (`99.2–99.3%`), gamma-skew (`99.7%`), shot noise (`99.4%`), mid-run clog (`93.5%`), mid-run disconnects (`98.3–99.1%`), bead-cal shifts (`9.96→0.12 fL`, `10.45→0.19 fL`), true Poisson `τ=7/10/14/18 µs` RBC `CorErr` **`-1.7% / -9.0% / -7.8% / -6.3%`** (raw `-40.7%` to `-76.6%`). Documented envelope limits: Lorentzian heavy tails (`72.9%`), foldover `τ=14/18 µs` (`72.6% / 65.8%`, `λτ = 0.40 > 1/e`), and PLT clumps (`WARN`, `79.0%`).
- **STM32L476RG hardware target (`firmware/target_stm32l4/`, `make target-stm32l4 && make audit-stm32l4`):** Bare-metal RM0351 target @ **80 MHz** — `ADC1+ADC2` Dual Regular Simultaneous @ `5.000 MSPS` (`TIM2_TRGO`), `DMA1_Channel1` circular ping-pong (`ADC_CDR`), 1-shot-per-half **`ADC_AWD1`** (`AWD1IE` masked until DMA swap), **`USART2` @ 2.000 Mbaud** (`BRR=40`, `2 KB TXEIE` + `64 B RXNEIE` `HP_CMD_*`), ART Accelerator 0-wait-state Flash (1 MB), `< 32 KB` static SRAM guard (out of 128 KB), `100 µA/MHz` LDO / `39 µA/MHz` SMPS!
- [cycle_model.hpp](../model/cycle_model.hpp) is calibrated against measured QEMU Thumb-2 counts and DS10198 energy specs.
- [run_qemu_parity.py](../tools/run_qemu_parity.py) (supporting both QEMU 8.2.2 and 11.x traces) feeds the exact same 5,120-sample-pair stream (`20 KB` Flash, `0 B` extra SRAM) into **Host C**, **C++ Model**, and the **QEMU `mps2-an386` CI emulation harness** — asserting **3-way bit-exact parity** across **`18/18`** fields plus RBC/PLT histograms (`13` events: `7 RBC` incl. `2 OFF_AXIS`, `4 PLT`, `1 COINC`, `1 UNKNOWN`), **`12/12`** binary frames (`1,124 B`, `FNV-1a=0x05D7D95D`), `bist_ok=1`, `dma_irq_cnt=10 (IPSR=16)`, `idle_wfi=19`, and stack HWMs `L1=181/256`, `L2=324/384`, `L3=294/384` free words.

### Real Timing, Energy, CPU-Load & QEMU Instruction Counts (STM32L476RG @ 80 MHz)
- **Layer 2 (`Classify_Task`):** modeled max **`380 cycles` (`4.75 µs @ 80 MHz`)** — **3.1× below** the `15 µs` (`1,200`-cycle) hard limit (`290.5–301.7 insns/ev` in `bench-load`; `268.7` non-BIST parity ELF). DS10198 datasheet-based L2 energy @ 80 MHz: **`94.0–96.8 nJ/pulse`** LDO (`24.0 mW`) / **`40.3–41.5 nJ/pulse`** SMPS (`10.3 mW`).
- **Fast-scan Layer 1 + L2 (`tools/bench_qemu_load.py`, QEMU `-accel tcg,one-insn-per-tb=on -d exec,nochain`, NO `AWD1`, incl. `first_buf`, fails on 0 insns):**
  - `first_buf (cold boot/reset, σ=0.5)`: **`4.00 L1 insns/pair` (`25.0%` @ 80 MHz)**
  - `quiet (σ=0.5)`: **`3.36 L1 insns/pair` (`21.0%` @ 80 MHz)**
  - `normal`: **`5.31 L1 insns/pair` (`33.2%`) + `290.5 L2 insns/ev` (`1.8%`) = `34.9%` total**
  - `high_count`: **`5.83 L1 insns/pair` (`36.4%`) + `293.3 L2 insns/ev` (`2.7%`) = `39.1%` total**
  - `burst_20k`: **`7.13 L1 insns/pair` (`44.5%`) + `301.7 L2 insns/ev` (`4.4%`) = `49.0%` total**
- **Calibrated `CycleModel` @ 80 MHz:** `normal 27.5%`, `high_count 34.7%`, `sustained_10k 35.6%`, `burst_20k 50.4%`.
- **Pending real-hardware step:** QEMU `mps2-an386` software TCG leaves `DWT->CYCCNT = 0`, so `bench-load` counts compiled Thumb-2 instructions, not silicon cycles with Flash/pipeline stalls. `main_stm32l4.c` enables `DWT->CYCCNT` for both L1 and L2 so real cycle counts can be recorded on a physical Nucleo-L476RG.

---

## 7. Real Bugs Our Test Bench Caught (Great Engineering Stories)

1. **Double-buffered seqlock off-by-one (`layer2_classify.c`):** Writer wrote `snap_buf[(next_seq >> 1) & 1]` while reader read `snap_buf[(snap_seq >> 1) & 1]`, reading the *opposite* empty buffer! Immediately caught as `samples_processed: host=0` on the very first test-bench run; fixed to `((next_seq + 1u) >> 1) & 1u`.
2. **Double-negative in M-shape generator (`pulse_gen.py`):** `exp(-((2*half_sep)^2) * inv_2s2)` negated an already-negative `inv_2s2`, producing `exp(+4.5) ≈ 90` and shrinking M-shaped pulses by `90×`! Caught when `off_axis_heavy` missed `55/61` M-shaped events.
3. **`.ARM.exidx` overlap in linker script (`mps2_an386.ld`):** `libgcc`'s `__udivmoddi4` emitted C++ unwind metadata overlapping `.data` LMA; fixed with `/DISCARD/ { *(.ARM.exidx*) *(.ARM.extab*) }`.
4. **Split M-shape & `SYS_EXIT` in QEMU (`main_target.c`):** Demo M-shape peaks were slightly too far apart (valley hit 0, splitting into 2 RBCs) and ARMv7-M semihosting needed `SYS_EXIT_EXTENDED (0x20)` rather than `0x18` for exit code `0`.

---

## 8. Likely Judge Q&A Cheat Sheet

- **Q: How do you prove there's zero floating-point in the firmware?**
  We use FreeRTOS `ARM_CM3` port (not `ARM_CM4F`), disable `CPACR` CP10/CP11 in `Reset_Handler`, compile with `-mfloat-abi=soft -Wfloat-conversion -Werror`, and run `tools/audit_elf.py --forbid-l2-div64` on the final `.elf` (`0` VFP ops, `0` `__aeabi_f*`/`__aeabi_d*` symbols, `.ARM.attributes` clean, **`0` libgcc divisions across all core firmware**).
- **Q: What overflows in Q16.16 if you aren't careful?**
  Raw AUC (`300 × 4095 = 1.23M > 32,767`) and running `∑V²` for RDW. We keep Layer 1 raw sums in `uint32_t`, normalize AUC (`>> 6`), and compute MCV/RDW/MPV from histograms with `uint64_t` and `hp_isqrt_u64`.
- **Q: How do you guarantee Layer 1 doesn't drop pulses when Layer 2 or 3 lags?**
  Strict FreeRTOS priorities (`4 > 2 > 1`), no mutexes across layers (lock-free SPSC rings + seqlock), and a 256-slot `PulseEventRing` (`8 KB` SRAM) that absorbs `12.8 ms` of complete Layer 2 stall at `20,000 ev/s`. Tested on Host (`10 ms` L2 stall peak `122/256`, `0` L1 queue drops; full L3 stall `167` L3 drops, `0` L1 drops) and QEMU FreeRTOS (`STALL_L2`, `STALL_L3_OVF`, `BURST`). *Zero drops* refers strictly to SPSC/DMA overflow — not 100% physical Poisson separation.
- **Q: Why use `W_eff = AUC / peak` instead of raw width?**
  Raw threshold-to-threshold width shrinks with amplitude/gain and rises when threshold lowers. `AUC / peak` cancels amplitude completely, keeping coincidence and clog detection stable under domain shift.
- **Q: What if the sample has a giant platelet AND an RBC fragment of identical volume?**
  Volume (`Ch1`) alone gives poor overlap-zone accuracy (`normal 25.0%`, `overlap_heavy 47.3%`, `off_axis_heavy 33.3%`, `domain_shift 55.9%`). Combining optical forward scatter (`Ch2/Ch1`), `W_eff`, and `form_factor` in a quantized 4-feature linear model (`abstain_margin = 1.00`) jumps overlap accuracy to `85.3–100.0%` under true Poisson arrivals (5-seed MC domain shift overall `75.8–81.0% → 82.0–89.7%`) and safely abstains as `UNKNOWN` on `ambiguous_overlap` (`226/269` matched `UNKNOWN, 84.0%`, `227` emitted, mean conf `53.7%`).
- **Q: What happens if a channel fails (stuck or open)?**
  Half-buffer variance/rail checks detect `CH1_FAULT` / `CH2_FAULT` immediately. On `CH1_FAULT`, firmware suppresses reported cell counts to `0` (`demo.sh` demonstrates this live); on `CH2_FAULT`, `weff_ema` stays active and clear-zone RBC/PLT counting continues safely.
- **Q: What are the exact Flash and SRAM sizes for default vs. parity builds?**
  **STM32L476RG (`hemopulse_stm32l4.elf`):** **`FLASH=27,772 B`**, **`SRAM=24,576/32,768 B`** (`8,192 B` free, incl. 2 KB `USART2` TX + 64 B RX rings). QEMU CI default: **`FLASH=27,772 B`**, **`SRAM=22,392/32,768 B`** (`10,376 B` free). Parity ELF: **`FLASH=47,432 B`**, **`SRAM=22,392/32,768 B`** (`10,376 B` free) — larger Flash only because it embeds the 5,120-sample-pair (`20 KB`) shared binary vector in `.rodata` Flash alongside boot BIST (`selftest.c`) with `0 B` extra SRAM.
- **Q: What are the key commands to reproduce everything?**
  ```bash
  make host model              # Host C + C++ model
  make test                    # 22-section unit tests + 32-case Poisson bench + --use-awd1
  make audit-elf               # QEMU CI harness build + zero-float/div/SRAM ELF audit
  make target-stm32l4 audit-stm32l4  # STM32L476RG @ 80 MHz RM0351 ELF + audit
  make parity-qemu             # 3-way Host == C++ == QEMU CI (8.2.2+11.x traces)
  make bench-load              # Reproducible QEMU Thumb-2 L1+L2 load benchmark
  make hidden-test             # Independent adversarial hidden-generator suite
  make demo                    # Live compound / fault / UNKNOWN / bead-cal / BIST demo
  make plots && make report-pdf       # Vector SVG charts + 1-page printable PDF report
  ```
