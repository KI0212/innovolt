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
5 MSPS Dual ADC -> DMA Ping-Pong Buffer (2 x 512 x 4 B = 4 KB)
       |
       v  (half-buffer ready every 102.4 us)
[Layer 1: Pulse_ISR_Task]      Priority 4 (HIGHEST) — NO classifier logic!
       |
       v  Lock-free SPSC Ring (256 x 32 B = 8 KB)
[Layer 2: Classify_Task]       Priority 2 (MEDIUM)  — Q16.16 math only!
       |
       v  Lock-free SPSC Ring (64 x 24 B = 1.5 KB) + double-buffered Seqlock Snapshot
[Layer 3: Telemetry_Task]      Priority 1 (LOWEST)  — Never blocks L1 or L2!
```

### Why NO mutexes between layers?
Mutexes allow **priority inversion**: if low-priority Layer 3 holds a mutex and waits on slow UART, high-priority Layer 1/2 get stuck waiting on Layer 3 and miss DMA deadlines. Instead:
- **Layer 1 → 2** and **Layer 2 → 3** use **lock-free SPSC ring buffers** ([spsc_ring.h](../firmware/common/spsc_ring.h)) with `__ATOMIC_ACQUIRE` / `__ATOMIC_RELEASE` barriers. Only the producer writes `head`; only the consumer writes `tail`.
- **Layer 2 → 3 summary stats** use a **double-buffered seqlock** (`snap_buf[2]` + `snap_seq`). Writer sets `snap_seq` odd while writing, then even when finished; reader checks that `snap_seq` was even and unchanged before/after copying.
- **Zero heap:** FreeRTOS is configured with `configSUPPORT_STATIC_ALLOCATION = 1` and `configSUPPORT_DYNAMIC_ALLOCATION = 0` ([FreeRTOSConfig.h](../firmware/target_mps2_an386/FreeRTOSConfig.h)). All memory is reserved at compile time.

### What happens if Layer 2 or Layer 3 stalls?
- **Layer 3 stalls indefinitely:** Layer 1 and Layer 2 keep running at full speed. Only optional *per-event flagged detail records* fill the 64-slot ring and increment `l2_telem_drop_cnt` (setting `HP_FLG_L3_DROP`). Aggregate counts, histograms, `MCV`, `RDW`, `MPV`, and all anomaly flags remain **100% exact**.
- **Layer 2 stalls briefly (e.g. 10 ms during a 23,280 ev/s burst):** Layer 1 never waits — it buffers up to `256` events (`~12.8 ms` at 20,000 ev/s) inside `PulseEventRing`. In our test bench, a 10 ms stall peaks at `179/256` slots used with **`0` drops**.

---

## 3. Layer 1: Signal Capture ([layer1_capture.c](../firmware/common/layer1_capture.c))

Layer 1 strictly obeys *"no classifier logic permitted here"*. It knows nothing about RBCs, PLTs, M-shapes, or coincidence. It only performs pure DSP waveform isolation:

1. **4-tap shift-only Moving Average Filter (MAF):**
   - `y[n] = (sum_of_last_4) >> 2` — updated incrementally (`sum += x_new - x_old`), **zero multiplications**.
   - Cuts white Gaussian noise standard deviation by $\sqrt{4} = 2\times$. A tiny `2 fL` platelet (`20` counts) goes from `4σ` to `8σ` SNR when `σ = 5`.
   - Trade-off sweep in `run_testbench.py` checks `1, 2, 4, 8` taps against PLT recall and false positives.
2. **Idle-only adaptive baseline & MAD noise estimate:**
   - Stored in Q12.4 sub-count fixed point (`<< 4`) to avoid rounding deadbands.
   - **Critical rule:** updated **only in `IDLE` state** (not inside a pulse!). Otherwise a burst of tall RBCs drags the baseline upward and hides tiny platelets.
   - Tracks noise via Mean Absolute Deviation (`mad += (|y - bl| - mad) >> 6`, every 8th idle sample). For Gaussian noise, `σ ≈ 1.253 × MAD`, so `thr_hi = clamp(6 × MAD, thr_hi_min=12, 160)` ≈ `4.8σ`.
   - **Hysteresis:** `thr_lo = thr_hi >> 1` (half of high threshold) plus a `4`-sample `END_HOLD` debounce prevents noise near the threshold from chopping one pulse into two fake pulses.
3. **Generic envelope extraction (`PulseEvent`, exact 32 bytes):**
   - Rather than copying 100+ raw ADC samples into the queue (which would explode the 32 KB SRAM budget!), Layer 1 accumulates `auc_ch1`, `auc_ch2`, `width_samples`, `peak_ch1`, `peak_ch2`, `t_peak_ch1`, and a simple monotonic extrema tracker (`peak1_ch1`, `valley_ch1`, `peak2_ch1`, `subpeak_cnt`) purely as waveform geometry.
   - Also checks per-half-buffer health: constant/rail-stuck ADC (`max == min`, `min >= 4080`, `max == 0`) sets `CH1_FAULT` or `CH2_FAULT`; baseline outside `[128, 512]` sets `BASELINE_DRIFT_CHx`; clipped samples set `ADC_SAT_CHx`.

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
  - *Our fix:* Compute `MCV`, `RDW`, and `MPV` directly from the **128-bin RBC histogram** (`2 fL/bin`) and **64-bin PLT histogram** (`0.5 fL/bin`) at snapshot time using integer `uint64_t` accumulators + `hp_isqrt_u64`. Measured Q16.16 vs. FP32 error: `dMCV ≤ 0.00002 fL`, `dRDW ≤ 0.058%`, `dMPV ≤ 0.00001 fL`!

### How we PROVE zero FPU / zero soft-float
1. FreeRTOS uses **`portable/GCC/ARM_CM3/port.c`** instead of `ARM_CM4F`, because `ARM_CM4F` emits `vpush`/`vpop` VFP context-switch instructions!
2. `Reset_Handler` ([startup_mps2.c](../firmware/target_mps2_an386/startup_mps2.c)) clears `CPACR` bits `[23:20]` to disable the FPU hardware.
3. Compiled with `-mfloat-abi=soft -ffreestanding -Wfloat-conversion -Wdouble-promotion -Werror`.
4. [audit_elf.py](../tools/audit_elf.py) disassembles the final `.elf` and fails the build if it sees **any** VFP mnemonic or **any** `__aeabi_f*` / `__aeabi_d*` soft-float symbol. Result: **`0` symbols, `0` VFP instructions**.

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
5. **Off-Axis (M-shaped):** Cell grazed the aperture wall → `subpeaks ≥ 2`, `dip_depth ≥ 14%`, symmetric peaks (`min/max ≥ 0.72`), `W_eff ≥ 17.0 µs` → `CLASS_OFF_AXIS`, excluded from MCV/RDW so it cannot inflate indices.
6. **Coincidence:** Two cells overlapped → `V_fl ≥ 145 fL`, OR `W_eff ≥ max(18.5 µs, weff_ema + 3 µs)`, OR asymmetric twin peaks (`subpeaks ≥ 2` and `dip ≥ 10%`) → `CLASS_COINCIDENT`, excluded from histograms, counted toward coincidence correction.
   - *Subtlety:* Comparing `W_eff` against `weff_ema + 3 µs` lets unimodal clogged RBCs still enter the MCV estimate so `compound_high_conc_clog_macro` still detects `MACROCYTIC` alongside `PARTIAL_CLOG`!
7. **Clear PLT (`< 16 fL`) / Clear RBC (`≥ 36 fL`):** Verified against scatter ratio (unless `CH2_FAULT` is active, in which case scatter checks fall back safely).
8. **Overlap Zone (`16–36 fL`):** Quantized 4-feature logistic regression (`[V_fl, scatter_ratio, W_eff, form_factor]`) trained offline in [train_classifier.py](../tools/train_classifier.py) and stored as `const q16_16_t` in [model_params.h](../firmware/common/model_params.h):
   - Score magnitude `|score|` indexes a **16-entry calibrated confidence LUT** (`ECE = 0.0166` on held-out validation data).
   - If `|score| < 0.75` (`HP_OVL_ABSTAIN_MARGIN_Q16`), we **do not guess** — emit `CLASS_UNKNOWN` with low confidence (`~50–58%`) and `HP_FEAT_MARGIN_LOW` in `feature_mask`.

### Paralyzable Poisson Coincidence Correction (Flash LUT)
When cells arrive randomly at true rate $R_{\text{true}}$ with aperture dead time $\tau = 10\,\mu\text{s}$, two cells within $\tau$ overlap:
$$R_{\text{obs}} = R_{\text{true}} e^{-R_{\text{true}} \tau} \iff x = u e^{-u} \quad (u = R_{\text{true}}\tau)$$
Inverting that equation requires the **Lambert $W_0$ function**, which is impossible to compute cheaply at runtime without floats. So `train_classifier.py` precomputes a **128-entry Q16.16 Flash LUT** for $u = -W_0(-x)$ on $x \in [0, 0.360]$ with linear interpolation (`512 B` of Flash, `0 B` of SRAM).
- Measured max absolute error vs. double-precision reference: **`0.000265`**.
- If estimated coincidence loss `≥ 12%` (cleanly above `10,000/s` ≈ `9.5%`), assert **both** `FLAG_HIGH_CONC` and `FLAG_AUTO_DILUTION`.

### Compound-Safe Flags
Every sample/instrument flag (`MICROCYTIC`, `MACROCYTIC`, `HIGH_ANISOCYTOSIS`, `PARTIAL_CLOG`, `BUBBLE`, `BASELINE_DRIFT_CH1/2`, `ADC_SAT_CH1/2`, `CH1/2_FAULT`, `HIGH_CONC`, `AUTO_DILUTION`, `L1_OVERRUN`, `L2_DROP`, `L3_DROP`) is an independent bit in a `uint32_t` bitmask — **never mutually exclusive `if / else if`**. That guarantees compound runs like `compound_high_conc_clog_macro` report every active flag at once.

Partial clog triggers on **(a)** `W_eff EMA ≥ 17.5 µs` **and** observed rate drop (`< 4,500/s`, i.e., `> 25%` below `6,000/s` nominal), **or (b)** severe `W_eff EMA ≥ 19.5 µs` alone (so clog is still flagged even during high-concentration compound runs).

---

## 6. Behavioural Model & 3-Way Verification

- [hemopulse_model.cpp](../model/hemopulse_model.cpp) is an **independent C++17 re-implementation** of the entire Q16.16 Layer 1 + Layer 2 chain (it does NOT call `layer1_capture.c` or `layer2_classify.c`).
- [cycle_model.hpp](../model/cycle_model.hpp) estimates ARM Cortex-M4 cycles per operation (`SMULL = 1`, `UDIV = 10`, etc.).
- [run_qemu_parity.py](../tools/run_qemu_parity.py) feeds the exact same 5,120-sample-pair stream (`20 KB` Flash, `0 B` extra SRAM) into **Host C**, **C++ Model**, and **ARM Cortex-M4 FreeRTOS on QEMU `mps2-an386`** — asserting **3-way bit-exact parity** on every count, Q16.16 index, and flag (`13` events: `5 RBC, 4 PLT, 1 COINC, 2 OFF_AXIS, 1 UNKNOWN`).

### Real Timing & CPU-Load Numbers (Why Be Honest About 80 MHz)
- **Layer 2 (`Classify_Task`):** max **`249 cycles` (`3.11 µs @ 80 MHz`)** — nearly **5× below** the `15 µs` (`1,200`-cycle) hard limit, consuming only `1.2–4.4%` CPU!
- **Layer 1 (`Pulse_ISR_Task`):** At `5 MSPS`, an 80 MHz CPU gets only `80 / 5 = 16.0` clock cycles per sample pair!
  - `normal` (`5,400 ev/s`): `76.1%` L1 + `1.2%` L2 = **`77.3%` @ 80 MHz** (`38.6%` @ 160 MHz)
  - `high_count` (`8,120 ev/s`): `79.6%` L1 + `1.8%` L2 = **`81.5%` @ 80 MHz** (`40.7%` @ 160 MHz)
  - `burst_20k` (`23,280 true ev/s`): `97.2%` L1 + `4.4%` L2 = **`101.6%` @ 80 MHz** (`50.8%` @ 160 MHz)
  - *Takeaway to tell judges:* Classification is effortlessly within 80 MHz, while pure-software 5 MSPS capture saturates 80 MHz at peak burst — on real silicon you run Cortex-M4 at **160+ MHz** (or Cortex-M7) or add a tiny DMA/FPGA hardware trigger. Judges love honest quantitative bottlenecks!
- **QEMU `DWT->CYCCNT` note:** QEMU `mps2-an386` software TCG does not advance `DWT->CYCCNT` (even with `-icount shift=0`), so `max_cyccnt` prints `0` on QEMU; hardware cycle counts come from real silicon or our documented `CycleModel`.

---

## 7. Real Bugs Our Test Bench Caught (Great Engineering Stories)

1. **Double-buffered seqlock off-by-one (`layer2_classify.c`):** Writer wrote `snap_buf[(next_seq >> 1) & 1]` while reader read `snap_buf[(snap_seq >> 1) & 1]`, reading the *opposite* empty buffer! Immediately caught as `samples_processed: host=0` on the very first test-bench run; fixed to `((next_seq + 1u) >> 1) & 1u`.
2. **Double-negative in M-shape generator (`pulse_gen.py`):** `exp(-((2*half_sep)^2) * inv_2s2)` negated an already-negative `inv_2s2`, producing `exp(+4.5) ≈ 90` and shrinking M-shaped pulses by `90×`! Caught when `off_axis_heavy` missed `55/61` M-shaped events.
3. **`.ARM.exidx` overlap in linker script (`mps2_an386.ld`):** `libgcc`'s `__udivmoddi4` emitted C++ unwind metadata overlapping `.data` LMA; fixed with `/DISCARD/ { *(.ARM.exidx*) *(.ARM.extab*) }`.
4. **Split M-shape & `SYS_EXIT` in QEMU (`main_target.c`):** Demo M-shape peaks were slightly too far apart (valley hit 0, splitting into 2 RBCs) and ARMv7-M semihosting needed `SYS_EXIT_EXTENDED (0x20)` rather than `0x18` for exit code `0`.

---

## 8. Likely Judge Q&A Cheat Sheet

- **Q: How do you prove there's zero floating-point in the firmware?**
  We use FreeRTOS `ARM_CM3` port (not `ARM_CM4F`), disable `CPACR` CP10/CP11 in `Reset_Handler`, compile with `-mfloat-abi=soft -Wfloat-conversion -Werror`, and run `tools/audit_elf.py` on the final `.elf` (0 VFP ops, 0 `__aeabi_f*`/`__aeabi_d*` symbols).
- **Q: What overflows in Q16.16 if you aren't careful?**
  Raw AUC (`300 × 4095 = 1.23M > 32,767`) and running `∑V²` for RDW. We keep Layer 1 raw sums in `uint32_t`, normalize AUC (`>> 6`), and compute MCV/RDW/MPV from histograms with `uint64_t` and `hp_isqrt_u64`.
- **Q: How do you guarantee Layer 1 doesn't drop pulses when Layer 2 or 3 lags?**
  Strict FreeRTOS priorities (`4 > 2 > 1`), no mutexes across layers (lock-free SPSC rings + seqlock), and a 256-slot `PulseEventRing` (`8 KB` SRAM) that absorbs `12.8 ms` of complete Layer 2 stall at `20,000 ev/s`. Tested with both 10 ms L2 stall and full-run L3 stall.
- **Q: Why use `W_eff = AUC / peak` instead of raw width?**
  Raw threshold-to-threshold width shrinks with amplitude/gain and rises when threshold lowers. `AUC / peak` cancels amplitude completely, keeping coincidence and clog detection stable under domain shift.
- **Q: What if the sample has a giant platelet AND an RBC fragment of identical volume?**
  Volume (`Ch1`) alone gives coin-flip accuracy (`20–49%` baseline in our table). Combining optical forward scatter (`Ch2/Ch1`), `W_eff`, and `form_factor` in a quantized 4-feature linear model hits `100%` on separable cases and safely abstains as `UNKNOWN` with low confidence (`~52.8%`) when scatter sits right on the boundary.
- **Q: What happens if a channel fails (stuck or open)?**
  Half-buffer variance/rail checks detect `CH1_FAULT` / `CH2_FAULT` immediately. On `CH1_FAULT`, firmware suppresses reported cell counts to `0` (`demo.sh` demonstrates this live).
- **Q: Why did `README` say `14.5 KB` Flash for the default build and `34 KB` for parity?**
  The default build generates its 30-event demo waveform procedurally (`14.5 KB` Flash total including FreeRTOS). The parity ELF embeds the 5,120-sample-pair shared binary vector (`20 KB`) in `.rodata` Flash so Host C, C++, and QEMU execute the exact same bytes with `0 B` extra SRAM.
- **Q: What are the key commands to reproduce everything?**
  ```bash
  python3 tools/train_classifier.py   # Train FP32 ref, export Q16.16 header + ECE
  make test                           # Host C + C++ model + Q16 unit tests + 23-case bench
  make parity-qemu                    # 3-way Host == C++ == Cortex-M4 QEMU + ELF audit
  make demo                           # Live compound / fault / UNKNOWN / domain-shift demo
  ```
