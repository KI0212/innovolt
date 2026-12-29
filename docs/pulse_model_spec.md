# Synthetic Dual-Channel Pulse Model Specification

Academic synthetic generator (`tools/pulse_gen.py`) for INNOVOLT PS 01 (HemoPulse). Judges evaluate with an independent hidden generator; all parameters below are synced directly with `tools/pulse_gen.py` for reproducibility and domain-shift testing.

## 1. Stream Format

- Sampling rate: `f_s = 5,000,000` samples/s per channel (`T_s = 0.2 us`).
- Container: interleaved little-endian `uint16_t` pairs `[ch1, ch2]` (4 bytes/sample-pair).
- ADC resolution: 12-bit unsigned (`0..4095`), clamped to `[0, 4095]`; saturation threshold `ADC_SAT_LEVEL = 4080`.
- Nominal baseline: `256` ADC counts on both channels (allows negative noise swings without clipping and leaves `3,839` counts headroom).
- Leading/trailing margins: `1,024` idle samples (`204.8 us`) leading for adaptive baseline settling and `600` idle samples (`120 us`) trailing so the final pulse closes cleanly.
- Channel 1 (impedance): pulse height proportional to cell volume (`10.0 counts / fL` nominal).
- Channel 2 (forward scatter): `h_sc = k_RI(class) * h_imp`, capturing refractive-index difference between hemoglobin-rich RBCs/fragments and hemoglobin-free platelets (with additive per-channel noise after scaling).

## 2. Cell & Artifact Models

All non-bimodal pulses use an asymmetric Gaussian with `skew = 1.35` (`sigma_fall = 1.35 * sigma_rise`, `FWHM = 1.17741 * (sigma_r + sigma_f)`). Off-axis pulses use two Gaussians separated by `0.56 * FWHM` with slight peak asymmetry (`1.00` vs. `0.96`).

| Class / Event | Volume `V` (fL) | Width `FWHM` (us) | Pulse Shape | Ch2 / Ch1 Ratio (`k_RI`) |
| --- | --- | --- | --- | --- |
| Normal RBC | `N(90.0, 5.5)` clipped `[65.0, 130.0]` | `U(10.0, 14.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.85, 0.06)` clipped `[0.55, 1.20]` |
| Microcytic RBC | `N(68.0, 4.5)` clipped `[48.0, 84.0]` | `U(10.0, 14.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.85, 0.06)` clipped `[0.55, 1.20]` |
| Macrocytic RBC | `N(114.0, 6.0)` clipped `[94.0, 136.0]`* | `U(10.0, 14.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.85, 0.06)` clipped `[0.55, 1.20]` |
| High anisocytosis RBC | `N(90.0, 18.0)` clipped `[52.0, 136.0]` | `U(10.0, 14.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.85, 0.06)` clipped `[0.55, 1.20]` |
| Normal platelet (PLT) | `N(9.0, 3.0)` clipped `[3.0, 15.5]` | `U(5.8, 9.2)` | Skewed Gaussian (`skew = 1.35`) | `N(0.32, 0.055)` clipped `[0.12, 0.52]` |
| Giant PLT (overlap) | `U(18.5, 33.5)` | `U(8.0, 12.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.30, 0.055)` clipped `[0.12, 0.50]` |
| Small RBC fragment (overlap) | `U(18.5, 33.5)` | `U(7.5, 11.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.82, 0.065)` clipped `[0.55, 1.10]` |
| Ambiguous overlap (`UNKNOWN`) | `U(20.0, 32.0)` | `U(8.5, 11.0)` | Skewed Gaussian (`skew = 1.35`) | `N(0.54, 0.025)` clipped `[0.46, 0.62]` |
| Off-axis (M-shaped) RBC | `N(rbc_mean, rbc_std + 2.0)` clipped `[rbc_min, rbc_max]` | `U(20.0, 28.0)` | Bimodal M-shape, `28–52%` central dip | `N(0.82, 0.06)` clipped `[0.55, 1.15]` |
| Coincident pair | Forced RBC + (70% RBC / 30% overlap) | `sep = U(0.35, 0.90) * w1` | Linear superposition clamped at `4095` | `0.5 * (k1 + k2)` truth metadata |
| Micro-bubble transient | `U(190.0, 360.0)` (often saturating) | `U(22.0, 38.0)` | Broad skewed Gaussian | `U(0.06, 0.20)` (low mismatched scatter) |

*\*`compound_high_conc_clog_macro` sets `rbc_min_fl = 96.0` (with `rbc_max_fl = 136.0`). All `k_RI` values add `spec.scatter_shift` before clipping (except `ambiguous_overlap`).*

## 3. Instrument Impairments

- **Electronic noise:** additive Gaussian `N(0, sigma_n)` per channel (`low`: `3.0`, `med`: `5.0`, `high`: `8.0` counts).
- **Baseline drift (`baseline_drift`):** linear ramp `300.0` counts over the run plus slow sine wave (`amp = 45.0` counts, `1.0` cycle).
- **Partial aperture clog:**
  - `partial_clog`: `clog_width_mult = 1.85`, `clog_rate_mult = 0.55`.
  - `compound_high_conc_clog_macro`: `clog_width_mult = 1.75`, `clog_rate_mult = 0.90`.
- **ADC saturation (`adc_sat`):** high gain `42.0 counts/fL` (`4.2x` nominal), clamping at `>= 4080`.
- **Channel fault:** `ch1_fault` uses `rail_high` (`4095`), `ch2_fault` uses `flat` (`256`); generator also supports `rail_low` (`0`).
- **Very high concentration (`very_high_conc`):** arrival rate `22,000` events/s, `coinc_force_frac = 0.18`, Poisson dead time `COINC_TAU_US = 10.0 us`.
- **Domain shift (`domain_shift`):** `seed + 1337`, `noise_level = "high"` (`sigma = 8.0`), gain `10.6 counts/fL` (`1.06x`), `baseline_offset = +38.0`, `scatter_shift = -0.04`, `rbc_mean = 93.0 fL`, `rbc_std = 7.0 fL`, `plt_mean = 10.2 fL`, `overlap_frac = 0.12`, `off_axis_frac = 0.08`.
- **Burst stress (`burst_20k`):** `0.10 s` duration, exponential inter-arrival at `31,250/s` with minimum gap `160` samples (`32 us`), yielding ~`20,000–23,300` events/s.

## 4. Condition Matrix (`ALL_CONDITIONS` — 19 Conditions)

`tools/pulse_gen.py` exposes 3 noise levels (`low`: `sigma=3`, `med`: `sigma=5`, `high`: `sigma=8`), 3 concentration levels (`low`: `2,000/s`, `nom`: `6,000/s`, `high`: `10,000/s`), and **19** named conditions (test bench runs 23 cases by adding `normal_{low,high}_noise` and `low_count_{low,high}_noise`):

1. `normal`
2. `low_count` (`2,000/s`)
3. `high_count` (`10,000/s`)
4. `microcytic` (`MICROCYTIC`)
5. `macrocytic` (`MACROCYTIC`)
6. `high_anisocytosis` (`HIGH_ANISOCYTOSIS`)
7. `overlap_heavy` (`rbc_frac = 0.45`, `overlap_frac = 0.35`)
8. `ambiguous_overlap` (`100%` borderline `k_RI ~ N(0.54, 0.025)` -> `UNKNOWN` abstention)
9. `off_axis_heavy` (`off_axis_frac = 0.25`)
10. `partial_clog` (`PARTIAL_CLOG`)
11. `bubble` (`bubble_frac = 0.06`, `BUBBLE`)
12. `baseline_drift` (`BASELINE_DRIFT_CH1`, `BASELINE_DRIFT_CH2`)
13. `adc_sat` (`gain = 42.0`, `ADC_SAT_CH1`)
14. `ch1_fault` (`rail_high`, `CH1_FAULT`, counts suppressed to `0`)
15. `ch2_fault` (`flat`, `CH2_FAULT`, scatter-free safe degradation)
16. `very_high_conc` (`22,000/s`, `HIGH_CONC`, `AUTO_DILUTION`)
17. `compound_high_conc_clog_macro` (`MACROCYTIC`, `PARTIAL_CLOG`, `HIGH_CONC`, `AUTO_DILUTION`)
18. `domain_shift` (held-out shifted seed/gain/offset/noise/scatter)
19. `burst_20k` (`100 ms` burst stress, `~2,000–2,330` events)
