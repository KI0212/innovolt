#!/usr/bin/env python3
"""Offline classifier trainer, Q16.16 quantizer, confidence calibrator, and LUT generator.

Generates `firmware/common/model_params.h` containing:
  - Fixed-point Q16.16 scaling constants and decision-tree thresholds
  - Quantized 4-feature linear model weights for the 16-36 fL overlap zone
  - 16-entry calibrated confidence LUT (uint8 Q0.8, 0..255)
  - 128-entry paralyzable Poisson coincidence correction LUT (-W0(-x))

Also prints the FP32 vs Q16.16 quantization error on the validation overlap set.
Pure Python stdlib (no external deps).
"""

from __future__ import annotations

import math
import os
import random
from typing import List, Tuple

Q16_ONE = 65536
COINC_TAU_US = 10.0
POISSON_LUT_SIZE = 128
POISSON_X_MAX = 0.360  # Strictly below 1/e (~0.36788) for monotonic Lambert W0 branch
CONF_LUT_SIZE = 16


def f_to_q16(x: float) -> int:
    v = int(round(x * Q16_ONE))
    return max(-2147483648, min(2147483647, v))


def lambert_w0_neg(x: float) -> float:
    """Solve u * exp(-u) = x for u in [0, 1]."""
    if x <= 0.0:
        return 0.0
    u = x / (1.0 - x) if x < 0.35 else 0.75
    u = min(max(u, 0.0), 0.999)
    for _ in range(40):
        eu = math.exp(-u)
        f = u * eu - x
        fp = (1.0 - u) * eu
        if abs(fp) < 1e-12:
            break
        du = f / fp
        u = min(max(u - du, 0.0), 0.9999)
        if abs(du) < 1e-12:
            break
    return u


def _gen_overlap_samples(n: int, seed: int) -> Tuple[List[List[float]], List[int]]:
    """Generate overlap-zone feature vectors [v_fl, s_ratio, w_eff_us, form_factor] and labels.

    Label: +1 = RBC fragment, 0 = Giant PLT / clump.
    Features mirror Layer 2 Q16.16 domain units with realistic measurement jitter.
    """
    rng = random.Random(seed)
    xs: List[List[float]] = []
    ys: List[int] = []
    for _ in range(n):
        is_rbc = 1 if rng.random() < 0.5 else 0
        vol = rng.uniform(16.5, 35.5)
        if is_rbc:
            s_ratio = max(0.30, min(1.30, rng.gauss(0.82, 0.11)))
            w_eff = max(5.0, min(16.0, rng.gauss(9.8, 1.5)))
            ff = max(0.30, min(0.75, rng.gauss(0.49, 0.05)))
        else:
            s_ratio = max(0.10, min(0.90, rng.gauss(0.30, 0.10)))
            w_eff = max(5.5, min(18.0, rng.gauss(10.6, 1.8)))
            ff = max(0.30, min(0.75, rng.gauss(0.51, 0.05)))
        # Center features roughly to keep Q16.16 weights well scaled
        xs.append([vol, s_ratio, w_eff, ff])
        ys.append(is_rbc)
    return xs, ys


def _sigmoid(z: float) -> float:
    if z > 20.0:
        return 1.0
    if z < -20.0:
        return 0.0
    return 1.0 / (1.0 + math.exp(-z))


def _train_logreg(xs: List[List[float]], ys: List[int], epochs: int = 800, lr: float = 0.25) -> Tuple[List[float], float]:
    """Simple L2-regularized logistic regression on normalized features, then un-normalized."""
    d = len(xs[0])
    n = len(xs)
    means = [sum(x[j] for x in xs) / n for j in range(d)]
    stds = [
        math.sqrt(sum((x[j] - means[j]) ** 2 for x in xs) / n) or 1.0
        for j in range(d)
    ]
    zxs = [[(x[j] - means[j]) / stds[j] for j in range(d)] for x in xs]

    w = [0.0] * d
    b = 0.0
    l2 = 0.005
    for _ in range(epochs):
        gw = [0.0] * d
        gb = 0.0
        for zx, y in zip(zxs, ys):
            p = _sigmoid(sum(w[j] * zx[j] for j in range(d)) + b)
            err = p - y
            for j in range(d):
                gw[j] += err * zx[j]
            gb += err
        inv_n = 1.0 / n
        for j in range(d):
            w[j] -= lr * (gw[j] * inv_n + l2 * w[j])
        b -= lr * (gb * inv_n)

    # Fold standardization back into raw feature weights & bias
    w_raw = [w[j] / stds[j] for j in range(d)]
    b_raw = b - sum(w[j] * means[j] / stds[j] for j in range(d))
    return w_raw, b_raw


def _build_conf_lut(xs: List[List[float]], ys: List[int], w_q: List[int], b_q: int, abstain_q: int) -> List[int]:
    """Empirical reliability LUT mapping quantized |score| bin (0..15) -> confidence (0..255).

    Bins cover |score| from 0.0 to 6.0 (step 0.4 in Q16.16).
    """
    max_margin = 6.0
    bins_ok = [0] * CONF_LUT_SIZE
    bins_tot = [0] * CONF_LUT_SIZE
    for x, y in zip(xs, ys):
        score_q = b_q
        for j in range(4):
            score_q += (w_q[j] * f_to_q16(x[j])) >> 16
        pred = 1 if score_q >= 0 else 0
        margin_f = abs(score_q) / Q16_ONE
        idx = min(CONF_LUT_SIZE - 1, int(margin_f / max_margin * CONF_LUT_SIZE))
        bins_tot[idx] += 1
        if pred == y:
            bins_ok[idx] += 1

    lut: List[int] = []
    prev_p = 0.50
    for i in range(CONF_LUT_SIZE):
        if bins_tot[i] >= 5:
            p = bins_ok[i] / bins_tot[i]
        else:
            # Smooth theoretical sigmoid fallback when bin is sparse
            m_mid = (i + 0.5) / CONF_LUT_SIZE * max_margin
            p = _sigmoid(m_mid)
        # Enforce monotone non-decreasing calibrated confidence
        p = max(prev_p, min(0.99, p))
        # Ensure abstention region stays clearly low-confidence
        if (i + 0.5) / CONF_LUT_SIZE * max_margin < abstain_q / Q16_ONE:
            p = min(p, 0.58)
        prev_p = p
        lut.append(int(round(p * 255.0)))
    return lut


def main() -> None:
    tx, ty = _gen_overlap_samples(4000, seed=101)
    vx, vy = _gen_overlap_samples(2000, seed=202)

    w_fp, b_fp = _train_logreg(tx, ty)
    w_q = [f_to_q16(v) for v in w_fp]
    b_q = f_to_q16(b_fp)
    abstain_margin = 0.75  # logit magnitude ~ p in [0.32, 0.68] -> abstain as UNKNOWN
    abstain_q = f_to_q16(abstain_margin)

    # Evaluate FP32 vs Q16.16 error budget on validation overlap set
    fp_ok = q_ok = q_accepted = q_acc_ok = 0
    max_score_err = 0.0
    for x, y in zip(vx, vy):
        sf = sum(w_fp[j] * x[j] for j in range(4)) + b_fp
        sq = b_q
        for j in range(4):
            sq += (w_q[j] * f_to_q16(x[j])) >> 16
        sf_from_q = sq / Q16_ONE
        max_score_err = max(max_score_err, abs(sf - sf_from_q))
        pf = 1 if sf >= 0.0 else 0
        pq = 1 if sq >= 0 else 0
        fp_ok += int(pf == y)
        q_ok += int(pq == y)
        if abs(sq) >= abstain_q:
            q_accepted += 1
            q_acc_ok += int(pq == y)

    conf_lut = _build_conf_lut(vx, vy, w_q, b_q, abstain_q)
    # Compute Expected Calibration Error (ECE) on independent held-out set (seed=303)
    ex, ey = _gen_overlap_samples(2000, seed=303)
    bin_n = [0] * CONF_LUT_SIZE
    bin_ok = [0] * CONF_LUT_SIZE
    bin_conf = [0.0] * CONF_LUT_SIZE
    for x, y in zip(ex, ey):
        sq = b_q
        for j in range(4):
            sq += (w_q[j] * f_to_q16(x[j])) >> 16
        pred = 1 if sq >= 0 else 0
        idx = min(CONF_LUT_SIZE - 1, int((abs(sq) / Q16_ONE) / 6.0 * CONF_LUT_SIZE))
        bin_n[idx] += 1
        bin_ok[idx] += int(pred == y)
        bin_conf[idx] += conf_lut[idx] / 255.0
    ece = sum(abs((bin_ok[i] / bin_n[i]) - (bin_conf[i] / bin_n[i])) * (bin_n[i] / len(ey))
              for i in range(CONF_LUT_SIZE) if bin_n[i] > 0)
    print(f"Held-out Q16.16 ECE (16b): {ece:.4f}")

    poisson_lut = [
        f_to_q16(lambert_w0_neg(POISSON_X_MAX * i / (POISSON_LUT_SIZE - 1)))
        for i in range(POISSON_LUT_SIZE)
    ]

    print(f"Overlap val FP32 acc       : {fp_ok / len(vy) * 100:.2f}%")
    print(f"Overlap val Q16.16 acc     : {q_ok / len(vy) * 100:.2f}%")
    print(f"Overlap selective acc      : {q_acc_ok / max(1, q_accepted) * 100:.2f}% "
          f"(coverage {q_accepted / len(vy) * 100:.1f}%, abstain {(1 - q_accepted / len(vy)) * 100:.1f}%)")
    print(f"Max Q16.16 score diff      : {max_score_err:.6f} logit units")
    print(f"Weights (FP32)             : {[round(v, 4) for v in w_fp]}, b={b_fp:.4f}")

    out_path = os.path.join("firmware", "common", "model_params.h")
    os.makedirs(os.path.dirname(out_path), exist_ok=True)
    lines = [
        "/* Auto-generated by tools/train_classifier.py — DO NOT EDIT MANUALLY. */",
        "#ifndef HEMOPULSE_MODEL_PARAMS_H",
        "#define HEMOPULSE_MODEL_PARAMS_H",
        "",
        "#include <stdint.h>",
        "#include \"q16.h\"",
        "",
        "/* Nominal ADC -> physical unit scaling (Q16.16) */",
        f"#define HP_INV_GAIN_FL_PER_CNT_Q16  ((q16_16_t){f_to_q16(1.0 / 10.0)})   /* 0.1 fL / ADC count */",
        f"#define HP_DT_US_Q16                ((q16_16_t){f_to_q16(0.2)})          /* 0.2 us / sample @ 5 MSPS */",
        f"#define HP_NOMINAL_BASELINE_CNT     ((uint16_t)256)",
        f"#define HP_ADC_SAT_LEVEL            ((uint16_t)4080)",
        "",
        "/* Decision tree thresholds (Q16.16 domain units) */",
        f"#define HP_THR_NOISE_VOL_Q16        ((q16_16_t){f_to_q16(2.0)})          /* < 2.0 fL -> glitch */",
        f"#define HP_THR_MIN_WIDTH_US_Q16     ((q16_16_t){f_to_q16(1.6)})          /* < 1.6 us -> glitch */",
        f"#define HP_THR_PLT_UPPER_VOL_Q16    ((q16_16_t){f_to_q16(16.0)})         /* < 16 fL -> clear PLT zone */",
        f"#define HP_THR_RBC_LOWER_VOL_Q16    ((q16_16_t){f_to_q16(36.0)})         /* >= 36 fL -> clear RBC zone */",
        f"#define HP_THR_COINC_VOL_Q16        ((q16_16_t){f_to_q16(145.0)})        /* >= 145 fL -> coincident */",
        f"#define HP_THR_COINC_WEFF_US_Q16    ((q16_16_t){f_to_q16(18.5)})         /* W_eff >= 18.5 us -> coincident */",
        f"#define HP_THR_OFFAXIS_DIP_Q16      ((q16_16_t){f_to_q16(0.14)})         /* >= 14% central valley dip */",
        f"#define HP_THR_OFFAXIS_SYM_Q16      ((q16_16_t){f_to_q16(0.72)})         /* min(p1,p2)/max(p1,p2) >= 0.72 */",
        f"#define HP_THR_OFFAXIS_WEFF_Q16     ((q16_16_t){f_to_q16(17.0)})         /* bimodal W_eff >= 17.0 us */",
        f"#define HP_THR_BUBBLE_VOL_Q16       ((q16_16_t){f_to_q16(165.0)})        /* giant bubble volume */",
        f"#define HP_THR_BUBBLE_SRATIO_Q16    ((q16_16_t){f_to_q16(0.30)})         /* low mismatched scatter */",
        f"#define HP_THR_PLT_MAX_SRATIO_Q16   ((q16_16_t){f_to_q16(0.60)})",
        f"#define HP_THR_RBC_MIN_SRATIO_Q16   ((q16_16_t){f_to_q16(0.45)})",
        "",
        "/* Quantized 4-feature overlap linear classifier: [v_fl, s_ratio, w_eff_us, form_factor] */",
        f"#define HP_OVL_W_VOL_Q16            ((q16_16_t){w_q[0]})",
        f"#define HP_OVL_W_SRATIO_Q16         ((q16_16_t){w_q[1]})",
        f"#define HP_OVL_W_WEFF_Q16           ((q16_16_t){w_q[2]})",
        f"#define HP_OVL_W_FF_Q16             ((q16_16_t){w_q[3]})",
        f"#define HP_OVL_BIAS_Q16             ((q16_16_t){b_q})",
        f"#define HP_OVL_ABSTAIN_MARGIN_Q16   ((q16_16_t){abstain_q})",
        f"#define HP_OVL_MAX_MARGIN_Q16       ((q16_16_t){f_to_q16(6.0)})",
        "",
        "/* Clinical-inspired academic index & instrument anomaly thresholds */",
        f"#define HP_THR_MICROCYTIC_MCV_Q16   ((q16_16_t){f_to_q16(80.0)})",
        f"#define HP_THR_MACROCYTIC_MCV_Q16   ((q16_16_t){f_to_q16(100.0)})",
        f"#define HP_THR_ANISO_RDW_Q16        ((q16_16_t){f_to_q16(14.5)})",
        f"#define HP_THR_CLOG_WEFF_US_Q16     ((q16_16_t){f_to_q16(17.5)})",
        f"#define HP_THR_CLOG_WEFF_HARD_Q16   ((q16_16_t){f_to_q16(19.5)})",
        f"#define HP_THR_AUTO_DILUTE_PCT_Q16  ((q16_16_t){f_to_q16(12.0)})",
        f"#define HP_THR_POISSON_X_MAX_Q16    ((q16_16_t){f_to_q16(POISSON_X_MAX)})",
        f"#define HP_THR_POISSON_FOLD_Q16     ((q16_16_t){f_to_q16(0.30)})",
        f"#define HP_MIN_RBC_FOR_INDICES      ((uint32_t)20)",
        "",
        f"#define HP_CONF_LUT_SIZE            {CONF_LUT_SIZE}",
        "static const uint8_t HP_CONF_LUT[HP_CONF_LUT_SIZE] = {",
        "    " + ", ".join(str(v) for v in conf_lut),
        "};",
        "",
        f"#define HP_POISSON_LUT_SIZE         {POISSON_LUT_SIZE}",
        "static const q16_16_t HP_POISSON_LUT[HP_POISSON_LUT_SIZE] = {",
    ]
    for i in range(0, POISSON_LUT_SIZE, 8):
        chunk = ", ".join(str(v) for v in poisson_lut[i:i + 8])
        lines.append(f"    {chunk},")
    lines.extend([
        "};",
        "",
        "#endif /* HEMOPULSE_MODEL_PARAMS_H */",
        "",
    ])
    with open(out_path, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    print(f"Wrote {out_path}")


if __name__ == "__main__":
    main()
