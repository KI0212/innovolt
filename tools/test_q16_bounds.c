/* Unit tests for Q16.16 saturation, isqrt_u64, Poisson Lambert-W0 LUT, and UNKNOWN abstention. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

#include "layer2_classify.h"
#include "model_params.h"
#include "protocol.h"
#include "q16.h"

static double lambert_w0_neg_ref(double x) {
    double u = (x < 0.35) ? x / (1.0 - x) : 0.75;
    int i;
    if (x <= 0.0) return 0.0;
    for (i = 0; i < 40; ++i) {
        double eu = exp(-u);
        double f = u * eu - x;
        double fp = (1.0 - u) * eu;
        if (fabs(fp) < 1e-12) break;
        u -= f / fp;
        if (u < 0.0) u = 0.0;
        if (u > 0.9999) u = 0.9999;
    }
    return u;
}

int main(void) {
    int failures = 0;
    /* 1. Saturation boundaries */
    if (q16_add_sat(Q16_MAX, 100) != Q16_MAX) { printf("FAIL: add_sat pos\n"); failures++; }
    if (q16_sub_sat(Q16_MIN, 100) != Q16_MIN) { printf("FAIL: sub_sat neg\n"); failures++; }
    if (q16_mul_sat(q16_from_int(1000), q16_from_int(1000)) != Q16_MAX) { printf("FAIL: mul_sat overflow\n"); failures++; }
    if (q16_div_sat(q16_from_int(10), 0) != Q16_MAX) { printf("FAIL: div_sat by zero pos\n"); failures++; }
    if (q16_div_sat(q16_from_int(-10), 0) != Q16_MIN) { printf("FAIL: div_sat by zero neg\n"); failures++; }

    /* 2. Exact integer sqrt */
    uint64_t sq_tests[4] = {0ull, 1ull, 144ull, 1000000000000ull};
    uint32_t sq_exp[4]   = {0u,   1u,   12u,    1000000u};
    for (int i = 0; i < 4; ++i) {
        uint32_t got = hp_isqrt_u64(sq_tests[i]);
        if (got != sq_exp[i]) {
            printf("FAIL: isqrt(%llu)=%u exp=%u\n", (unsigned long long)sq_tests[i], got, sq_exp[i]);
            failures++;
        }
    }

    /* 3. Raw AUC overflow safety (300 samples * 4095 counts = 1,228,500 > Q16 max 32,767) */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        PulseEvent ev;
        ClassifyResult res;
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        ev.ts_start = 100u;
        ev.auc_ch1 = 300u * 4095u;
        ev.auc_ch2 = 300u * 3000u;
        ev.width_samples = 300u;
        ev.peak_ch1 = 4095u;
        ev.peak_ch2 = 3000u;
        ev.t_peak_ch1 = 150u;
        ev.peak1_ch1 = 4095u;
        ev.valley_ch1 = 4095u;
        ev.peak2_ch1 = 0u;
        ev.flags = HP_EVF_SAT_CH1 | (1u << HP_EVF_SUBPEAK_SHIFT);
        ev.baseline_ch1 = 256u;
        ev.baseline_ch2 = 256u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        if (res.feat.auc_norm_q16 <= 0 || res.class_id != HP_CLS_ARTIFACT_SAT) {
            printf("FAIL: extreme AUC overflow/sat gate (auc_norm=%d cls=%u)\n",
                   res.feat.auc_norm_q16, res.class_id);
            failures++;
        }
    }

    /* 4. Poisson Lambert-W0 LUT error budget vs double reference */
    {
        double max_err = 0.0;
        for (int i = 0; i <= 350; ++i) {
            double x = (double)i / 1000.0;
            q16_16_t x_q = (q16_16_t)llround(x * 65536.0);
            double got = (double)layer2_poisson_lut_q16(x_q) / 65536.0;
            double ref = lambert_w0_neg_ref(x);
            double err = fabs(got - ref);
            if (err > max_err) max_err = err;
        }
        printf("Poisson LUT max abs err (x in [0, 0.35]): %.6f\n", max_err);
        if (max_err > 0.002) {
            printf("FAIL: Poisson LUT err %.6f > 0.002\n", max_err);
            failures++;
        }
    }

    /* 5. Direct overlap-zone UNKNOWN abstention + low confidence + feature_mask check */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        FlaggedEvent fe;
        PulseEvent ev;
        ClassifyResult res;
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        ev.ts_start = 500u;
        ev.width_samples = 80u;
        ev.peak_ch1 = 260u;    /* 26.0 fL (mid overlap zone) */
        ev.peak_ch2 = 140u;
        ev.auc_ch1 = 10400u;   /* W_eff = 8.0 us, FF = 0.50 */
        ev.auc_ch2 = 5512u;    /* S_ratio = 0.53 (right on decision boundary!) */
        ev.t_peak_ch1 = 40u;
        ev.peak1_ch1 = 260u;
        ev.valley_ch1 = 260u;
        ev.peak2_ch1 = 0u;
        ev.flags = (1u << HP_EVF_SUBPEAK_SHIFT);
        ev.baseline_ch1 = 256u;
        ev.baseline_ch2 = 256u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        if (res.class_id != HP_CLS_UNKNOWN || res.confidence_q8 >= 160u ||
            (res.feature_mask & HP_FEAT_MARGIN_LOW) == 0u || !FlaggedEventRing_pop(&fr, &fe)) {
            printf("FAIL: ambiguous UNKNOWN path (cls=%u conf=%u fmask=0x%x)\n",
                   res.class_id, res.confidence_q8, res.feature_mask);
            failures++;
        } else {
            printf("UNKNOWN abstention PASS (cls=%u conf_q8=%u ~%.1f%% fmask=0x%x)\n",
                   fe.class_id, fe.confidence_q8, (double)fe.confidence_q8 / 2.55, fe.feature_mask);
        }
    }

    if (failures == 0) {
        printf("UNIT TESTS: ALL PASSED\n");
    }
    return failures ? 1 : 0;
}
