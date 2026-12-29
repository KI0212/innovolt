# Synthetic Dual-Channel Pulse Model Specification

Academic synthetic generator (`tools/pulse_gen.py`) for INNOVOLT PS 01 (HemoPulse). Judges evaluate with an independent hidden generator; all parameters below are documented for reproducibility and domain-shift testing.

## 1. Stream Format

- Sampling rate: `f_s = 5,000,000` samples/s per channel (`T_s = 0.2 us`).
- Container: interleaved little-endian `uint16_t` pairs `[ch1, ch2]` (4 bytes/sample-pair).
- ADC resolution: 12-bit unsigned (`0..4095`), clamped to `[0, 4095]`.
- Nominal baseline: `256` ADC counts on both channels (allows negative noise swings without clipping and leaves `3,839` counts headroom).
- Channel 1 (impedance): pulse height proportional to cell volume (`10.0 counts / fL` nominal).
- Channel 2 (forward scatter): `h_sc = k_RI(class) * h_imp + scatter_noise`, capturing refractive-index difference between hemoglobin-rich RBCs/fragments and hemoglobin-free platelets.

## 2. Cell & Artifact Models

| Class / Event | Volume `V` (fL) | Width `FWHM` (us) | Pulse Shape | Ch2 / Ch1 Ratio (`k_RI`) |
| --- | --- | --- | --- | --- |
| Normal RBC | `N(90, 5.5)` clipped `[65, 130]` | `U(10.0, 14.5)` | Skewed Gaussian (`sigma_fall = 1.35 * sigma_rise`) | `N(0.85, 0.06)` |
| Microcytic RBC | `N(68, 5.0)` clipped `[48, 86]` | `U(9.0, 13.5)` | Skewed Gaussian | `N(0.82, 0.06)` |
| Macrocytic RBC | `N(114, 7.0)` clipped `[92, 140]` | `U(11.0, 16.0)` | Skewed Gaussian | `N(0.88, 0.06)` |
| High anisocytosis RBC | `N(90, 18.0)` clipped `[50, 140]` | `U(9.5, 15.5)` | Skewed Gaussian | `N(0.85, 0.08)` |
| Normal platelet (PLT) | `LogNormal` / `N(9.0, 3.2)` clipped `[2.5, 18.0]` | `U(5.5, 9.5)` | Skewed Gaussian | `N(0.32, 0.06)` |
| Giant PLT / clump (overlap) | `U(18.0, 34.0)` | `U(8.0, 13.0)` | Skewed Gaussian (slightly broader) | `N(0.30, 0.06)` |
| Small RBC fragment (overlap) | `U(18.0, 34.0)` | `U(7.0, 11.5)` | Skewed Gaussian | `N(0.82, 0.07)` |
| Off-axis (M-shaped) RBC | `N(90, 8.0)` clipped `[60, 125]` | `U(19.0, 29.0)` total | Two symmetric shifted Gaussians with 20–50% central valley | `N(0.80, 0.07)` |
| Coincident pair | Two superimposed cells with `dt in [0.15, 0.85] * (w1 + w2)` | Combined (wider / twin / flat plateau) | Linear superposition clamped at `4095` | Weighted mix |
| Micro-bubble transient | `U(180, 380)` (often saturating) | `U(18.0, 45.0)` | Broad skewed pulse | `U(0.05, 0.22)` (low mismatched scatter) |

## 3. Instrument Impairments

- **Electronic noise:** additive Gaussian `N(0, sigma_n)` per channel (`sigma_n in {3.0, 5.0, 8.0}` counts).
- **Baseline drift:** linear ramp (`0..180` counts over run) and/or slow sine (`±80` counts).
- **Partial aperture clog:** progressive width multiplier `1.5x..2.3x` combined with arrival-rate drop `30..55%`.
- **ADC saturation:** high gain (`1.8x–2.5x`) or bubble pulses clamping at `>= 4080` counts.
- **Channel fault:** Ch1 or Ch2 forced to flatline (constant `256`), rail-low (`0`), or rail-high (`4095`).
- **Very high concentration:** arrival rate `>= 18,000–25,000` events/s with Poisson coincidence window `tau = 10 us` (`> 15%` coincidence loss).
- **Domain shift (held-out):** altered PRNG seed, gain `0.90x–1.12x`, noise `sigma_n = 7.0`, baseline offset `+40` counts, shifted scatter ratio `±0.05`, and shifted RBC/PLT distributions.

## 4. Condition Matrix

`tools/pulse_gen.py` supports at least 12 named conditions across 3 noise levels (`low`: `sigma=3`, `med`: `sigma=5`, `high`: `sigma=8`) and 3 concentration levels (`low`: `2,000/s`, `nom`: `6,000/s`, `high`: `10,000/s`):

1. `normal`
2. `high_count`
3. `low_count`
4. `microcytic`
5. `macrocytic`
6. `high_anisocytosis`
7. `overlap_heavy`
8. `off_axis_heavy`
9. `partial_clog`
10. `bubble`
11. `baseline_drift`
12. `adc_sat`
13. `ch1_fault` / `ch2_fault`
14. `very_high_conc`
15. `compound_high_conc_clog_macro` (high concentration + partial clog + macrocytosis)
16. `domain_shift`
17. `burst_20k` (20,000 events/s for 100 ms = 2,000 events)
