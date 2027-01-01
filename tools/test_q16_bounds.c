/* Unit tests for Q16.16 saturation, pure-32-bit q16_ratio_u32, isqrt_u64,
 * Poisson Lambert-W0 LUT, UNKNOWN abstention, FNV-1a chain, Layer 3 partial-write
 * histogram + digest framing, bead gain calibration, and 10-point BIST. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "layer1_capture.h"
#include "layer2_classify.h"
#include "layer3_telemetry.h"
#include "model_params.h"
#include "protocol.h"
#include "q16.h"
#include "selftest.h"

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

static uint32_t xorshift32(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

typedef struct {
    uint8_t  buf[4096];
    uint32_t len;
    uint32_t calls;
    uint32_t max_chunk;
} PartialSink;

static uint32_t partial_write_cb(const uint8_t *data, uint32_t len, void *ctx) {
    PartialSink *s = (PartialSink *)ctx;
    uint32_t take = (len > s->max_chunk) ? s->max_chunk : len;
    if (s->len + take > (uint32_t)sizeof(s->buf)) {
        take = (uint32_t)sizeof(s->buf) - s->len;
    }
    for (uint32_t i = 0u; i < take; ++i) {
        s->buf[s->len + i] = data[i];
    }
    s->len += take;
    s->calls++;
    return take;
}

static uint16_t read_u16_le(const uint8_t *p) {
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}

static uint32_t read_u32_le(const uint8_t *p) {
    return (uint32_t)p[0] |
           ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) |
           ((uint32_t)p[3] << 24);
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
    {
        uint64_t sq_tests[4] = {0ull, 1ull, 144ull, 1000000000000ull};
        uint32_t sq_exp[4]   = {0u,   1u,   12u,    1000000u};
        for (int i = 0; i < 4; ++i) {
            uint32_t got = hp_isqrt_u64(sq_tests[i]);
            if (got != sq_exp[i]) {
                printf("FAIL: isqrt(%llu)=%u exp=%u\n", (unsigned long long)sq_tests[i], got, sq_exp[i]);
                failures++;
            }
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

    /* 6. Exhaustive edge + random-seeded tests for pure-32-bit q16_ratio_u32 */
    {
        typedef struct { uint32_t num; uint32_t den; } RatioCase;
        const RatioCase edges[] = {
            {0u, 0u}, {1u, 0u}, {0xFFFFFFFFu, 0u},
            {0u, 1u}, {0u, 0xFFFFFFFFu},
            {1u, 65535u}, {1u, 65536u}, {1u, 1000000u}, {1u, 0xFFFFFFFFu},
            {100u, 3u}, {65535u, 1u}, {65535u, 2u}, {10400u, 260u},
            {65536u, 1u}, {65536u, 2u}, {65536u, 3u}, {100000u, 3u},
            {1228500u, 4095u}, {2000000u, 3000u},
            {0x7FFF0000u, 1u}, {0xFFFF0000u, 2u}, {0xFFFFFFFFu, 1u},
            {0x10000000u, 0x02000000u}, {0x7FFFFFFFu, 0x01000001u},
            {0x010000FEu, 0x010000FFu}, {0xFFFFFFFFu, 0xFFFFFFFFu},
            {0x80000000u, 0x01000003u}, {0xFFFFFFFEu, 0x01000001u},
            {32767u * 1000u + 999u, 1000u}, {32768u * 1000u, 1000u},
            {0xFFFFFF00u, 0x02000000u}, {0x00FFFFFFu, 0x01000000u},
        };
        int max_lsb_err = 0;
        int ratio_fail = 0;
        for (size_t i = 0; i < sizeof(edges) / sizeof(edges[0]); ++i) {
            uint32_t num = edges[i].num;
            uint32_t den = edges[i].den;
            q16_16_t got = q16_ratio_u32(num, den);
            if (den == 0u) {
                if (got != Q16_MAX) {
                    printf("FAIL: q16_ratio_u32(%u,0)=%d exp Q16_MAX\n", num, got);
                    ratio_fail++;
                }
                continue;
            }
            double ref_d = ((double)num / (double)den) * 65536.0;
            int32_t exp = (ref_d >= (double)Q16_MAX) ? Q16_MAX : (int32_t)floor(ref_d);
            int64_t diff = llabs((int64_t)got - (int64_t)exp);
            if (diff > max_lsb_err) max_lsb_err = (int)diff;
            if (diff > 1) {
                printf("FAIL: q16_ratio_u32(%u,%u)=%d exp=%d (diff=%lld)\n",
                       num, den, got, exp, (long long)diff);
                ratio_fail++;
            }
        }

        uint32_t rng = 0xC0FFEE42u;
        for (int i = 0; i < 100000; ++i) {
            uint32_t a = xorshift32(&rng);
            uint32_t b = xorshift32(&rng);
            uint32_t mode = (uint32_t)i & 3u;
            uint32_t num, den;
            if (mode == 0u) {
                num = a & 0xFFFFu;
                den = (b & 0xFFFFu) | 1u;
            } else if (mode == 1u) {
                num = a & 0x0FFFFFFFu;
                den = (b & 0x00FFFFFFu) | 1u;
            } else if (mode == 2u) {
                den = (b | 0x01000000u);
                num = a;
            } else {
                den = (b % 500000u) + 1u;
                num = (a % (den * 100u + 1u));
            }
            q16_16_t got = q16_ratio_u32(num, den);
            double ref_d = ((double)num / (double)den) * 65536.0;
            int32_t exp = (ref_d >= (double)Q16_MAX) ? Q16_MAX : (int32_t)floor(ref_d);
            int64_t diff = llabs((int64_t)got - (int64_t)exp);
            if (diff > max_lsb_err) max_lsb_err = (int)diff;
            if (diff > 1) {
                if (ratio_fail < 8) {
                    printf("FAIL: rand q16_ratio_u32(%u,%u)=%d exp=%d (diff=%lld)\n",
                           num, den, got, exp, (long long)diff);
                }
                ratio_fail++;
            }
        }
        printf("q16_ratio_u32 (edges + 100k rand): max_err=%d LSB (%s)\n",
               max_lsb_err, ratio_fail == 0 ? "PASS" : "FAIL");
        if (ratio_fail > 0) failures += ratio_fail;
    }

    /* 7. hp_fnv1a_update known-answer vectors + incremental equivalence */
    {
        uint32_t h_empty = hp_fnv1a_update(HP_FNV1A_INIT, (const uint8_t *)"", 0u);
        uint32_t h_a = hp_fnv1a_update(HP_FNV1A_INIT, (const uint8_t *)"a", 1u);
        uint32_t h_foo = hp_fnv1a_update(HP_FNV1A_INIT, (const uint8_t *)"foobar", 6u);
        uint32_t h_inc = hp_fnv1a_update(HP_FNV1A_INIT, (const uint8_t *)"foo", 3u);
        h_inc = hp_fnv1a_update(h_inc, (const uint8_t *)"bar", 3u);
        if (h_empty != 0x811c9dc5u || h_a != 0xe40c292cu || h_foo != 0xbf9cf968u || h_inc != h_foo) {
            printf("FAIL: FNV-1a vectors empty=0x%x a=0x%x foobar=0x%x inc=0x%x\n",
                   h_empty, h_a, h_foo, h_inc);
            failures++;
        } else {
            printf("hp_fnv1a_update PASS (0x%08x)\n", h_foo);
        }
    }

    /* 8. Layer 3 partial-write (7-byte callback) histograms + LOG_DIGEST verification */
    {
        Layer2State l2;
        Layer3State l3;
        PartialSink sink;
        layer2_init(&l2, 0u);
        layer3_init(&l3);
        for (uint32_t i = 0u; i < HP_RBC_HIST_BINS; ++i) l2.rbc_hist[i] = i * 3u + 1u;
        for (uint32_t i = 0u; i < HP_PLT_HIST_BINS; ++i) l2.plt_hist[i] = i * 2u + 5u;

        memset(&sink, 0, sizeof(sink));
        sink.max_chunk = 7u;

        int h_ok = layer3_publish_histograms(&l3, &l2, partial_write_cb, &sink);
        int d_ok = layer3_publish_log_digest(&l3, partial_write_cb, &sink);
        uint32_t exp_bytes = 6u * (8u + (uint32_t)sizeof(HistogramChunk) + 2u) +
                             (8u + (uint32_t)sizeof(LogDigestPayload) + 2u);

        uint32_t pos = 0u, frames = 0u, rolling = HP_FNV1A_INIT;
        uint32_t rbc_got[HP_RBC_HIST_BINS], plt_got[HP_PLT_HIST_BINS];
        uint16_t prev_seq = 0u, last_seq_before = 0u;
        uint32_t frames_before = 0u;
        int digest_seen = 0, digest_ok = 0, frame_bad = 0;
        memset(rbc_got, 0, sizeof(rbc_got));
        memset(plt_got, 0, sizeof(plt_got));

        while (pos + 10u <= sink.len) {
            if (sink.buf[pos] != HP_FRAME_SYNC0 || sink.buf[pos + 1u] != HP_FRAME_SYNC1) {
                frame_bad++;
                break;
            }
            uint8_t mtype = sink.buf[pos + 3u];
            uint16_t seq = read_u16_le(&sink.buf[pos + 4u]);
            uint16_t plen = read_u16_le(&sink.buf[pos + 6u]);
            uint32_t end = pos + 8u + (uint32_t)plen + 2u;
            if (end > sink.len) { frame_bad++; break; }
            uint16_t got_crc = read_u16_le(&sink.buf[pos + 8u + plen]);
            uint16_t exp_crc = hp_crc16_ccitt(&sink.buf[pos + 2u], 6u + (uint32_t)plen);
            if (got_crc != exp_crc) frame_bad++;
            if (frames > 0u && seq != (uint16_t)(prev_seq + 1u)) frame_bad++;

            if (mtype == HP_MSG_HISTOGRAM && plen == sizeof(HistogramChunk)) {
                const uint8_t *pl = &sink.buf[pos + 8u];
                uint8_t kind = pl[0], off = pl[1], cnt = pl[2];
                for (uint32_t k = 0u; k < (uint32_t)cnt; ++k) {
                    uint32_t val = read_u32_le(&pl[4u + 4u * k]);
                    if (kind == HP_HIST_KIND_RBC && (off + k) < HP_RBC_HIST_BINS) rbc_got[off + k] = val;
                    else if (kind == HP_HIST_KIND_PLT && (off + k) < HP_PLT_HIST_BINS) plt_got[off + k] = val;
                    else frame_bad++;
                }
            } else if (mtype == HP_MSG_LOG_DIGEST && plen == sizeof(LogDigestPayload)) {
                const uint8_t *pl = &sink.buf[pos + 8u];
                uint32_t fc = read_u32_le(&pl[0]);
                uint32_t rh = read_u32_le(&pl[4]);
                uint16_t ls = read_u16_le(&pl[8]);
                digest_seen = 1;
                digest_ok = (fc == frames_before && rh == rolling && ls == last_seq_before);
            } else {
                frame_bad++;
            }
            if (mtype != HP_MSG_LOG_DIGEST) {
                rolling = hp_fnv1a_update(rolling, &sink.buf[pos], end - pos);
                frames_before++;
                last_seq_before = seq;
            }
            prev_seq = seq;
            frames++;
            pos = end;
        }
        int hist_match = (memcmp(rbc_got, l2.rbc_hist, sizeof(rbc_got)) == 0) &&
                         (memcmp(plt_got, l2.plt_hist, sizeof(plt_got)) == 0);
        if (!h_ok || !d_ok || sink.len != exp_bytes || pos != sink.len ||
            frames != 7u || frame_bad != 0 || !hist_match || !digest_seen || !digest_ok) {
            printf("FAIL: Layer3 7B partial write (h=%d d=%d len=%u/%u frames=%u bad=%d hist=%d dig=%d/%d)\n",
                   h_ok, d_ok, sink.len, exp_bytes, frames, frame_bad, hist_match, digest_seen, digest_ok);
            failures++;
        } else {
            printf("Layer3 7B partial-write hist+digest PASS (%u B over %u calls)\n", sink.len, sink.calls);
        }
    }

    /* 9. layer2_calibrate_from_bead unit test */
    {
        Layer2State l2;
        PulseEvent bead;
        StatsSnapshot snap;
        layer2_init(&l2, 0u);
        memset(&bead, 0, sizeof(bead));
        bead.width_samples = 60u;
        bead.peak_ch1 = 575u; /* 50.0 fL @ 11.5 cnt/fL */
        bead.auc_ch1 = 17250u;
        bead.auc_ch2 = 15525u;
        bead.flags = (1u << HP_EVF_SUBPEAK_SHIFT);

        /* Reject bad inputs */
        if (layer2_calibrate_from_bead(&l2, NULL, q16_from_int(50)) != 0 ||
            layer2_calibrate_from_bead(&l2, &bead, 0) != 0) {
            printf("FAIL: calibrate accepted invalid input\n");
            failures++;
        }
        /* Accept clean 50 fL bead */
        int ok = layer2_calibrate_from_bead(&l2, &bead, q16_from_int(50));
        layer2_finalize_snapshot(&l2, 0u, 1000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        q16_16_t exp_gain = (q16_16_t)llround((50.0 / 575.0) * 65536.0);
        if (!ok || abs(snap.inv_gain_fl_per_cnt_q16 - exp_gain) > 1 ||
            (snap.active_flags & HP_FLG_CALIBRATED) == 0u) {
            printf("FAIL: bead cal ok=%d gain=%d exp=%d flags=0x%x\n",
                   ok, snap.inv_gain_fl_per_cnt_q16, exp_gain, snap.active_flags);
            failures++;
        } else {
            printf("layer2_calibrate_from_bead PASS (gain_q16=%d exp=%d)\n",
                   snap.inv_gain_fl_per_cnt_q16, exp_gain);
        }
    }

    /* 10. 10-point Built-In Self-Test (BIST) */
    {
        static Layer1State l1;
        static Layer2State l2;
        static Layer3State l3;
        static PulseEventRing ev_ring;
        static FlaggedEventRing fl_ring;
        uint32_t mask = 0u;
        int ok = hp_run_bist(&l1, &l2, &l3, &ev_ring, &fl_ring, &mask);
        if (!ok || mask != HP_BIST_ALL_PASS_MASK) {
            printf("FAIL: hp_run_bist ok=%d mask=0x%x (exp 0x%x)\n", ok, mask, HP_BIST_ALL_PASS_MASK);
            failures++;
        } else {
            printf("hp_run_bist PASS (mask=0x%x)\n", mask);
        }
    }

    /* 11. HP_FLG_AUTO_GAIN_REDUCE: fires on severe saturation, stays clear on nominal/mild */
    {
        Layer2State l2;
        StatsSnapshot snap;

        /* 11a: sat_corrupted_conc (6/20 = 30% sat, obs_rate = 5000 Hz < 12000 Hz) */
        layer2_init(&l2, 0u);
        l2.rbc_count = 14u;
        l2.sat_count = 6u;
        l2.total_events = 20u;
        layer2_finalize_snapshot(&l2, HP_FLG_ADC_SAT_CH1, 20000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if ((snap.active_flags & HP_FLG_AUTO_GAIN_REDUCE) == 0u ||
            (snap.active_flags & (HP_FLG_HIGH_CONC | HP_FLG_AUTO_DILUTION)) != 0u) {
            printf("FAIL: AUTO_GAIN_REDUCE sat_corrupted_conc flags=0x%x\n", snap.active_flags);
            failures++;
        }

        /* 11b: high-rate 15% sat (3/20, obs_rate = 20000 Hz >= 12000 Hz) -> still flags */
        layer2_init(&l2, 0u);
        l2.rbc_count = 17u;
        l2.sat_count = 3u;
        l2.total_events = 20u;
        layer2_finalize_snapshot(&l2, HP_FLG_ADC_SAT_CH2, 5000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if ((snap.active_flags & HP_FLG_AUTO_GAIN_REDUCE) == 0u) {
            printf("FAIL: AUTO_GAIN_REDUCE 15%% high-rate flags=0x%x\n", snap.active_flags);
            failures++;
        }

        /* 11c: mild saturation (2/20 = 10% < 15%) -> must NOT fire */
        layer2_init(&l2, 0u);
        l2.rbc_count = 18u;
        l2.sat_count = 2u;
        l2.total_events = 20u;
        layer2_finalize_snapshot(&l2, HP_FLG_ADC_SAT_CH1, 20000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if ((snap.active_flags & HP_FLG_AUTO_GAIN_REDUCE) != 0u) {
            printf("FAIL: AUTO_GAIN_REDUCE false positive at 10%% flags=0x%x\n", snap.active_flags);
            failures++;
        }

        /* 11d: nominal clean stream (0 sat, no ADC_SAT flag) -> must NOT fire */
        layer2_init(&l2, 0u);
        l2.rbc_count = 187u;
        l2.plt_count = 75u;
        l2.coincident_count = 1u;
        l2.total_events = 263u;
        layer2_finalize_snapshot(&l2, 0u, 250000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if ((snap.active_flags & HP_FLG_AUTO_GAIN_REDUCE) != 0u) {
            printf("FAIL: AUTO_GAIN_REDUCE false positive on nominal flags=0x%x\n", snap.active_flags);
            failures++;
        } else {
            printf("HP_FLG_AUTO_GAIN_REDUCE PASS (sat>=15%%/corrupt fires, 10%%/nominal clear)\n");
        }
    }

    /* 12. Mid-run CH1_FAULT invalidates counts, indices, and ALL histogram bins */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        PulseEvent ev;
        ClassifyResult res;
        StatsSnapshot snap;
        uint32_t i;
        int hist_nonzero = 0;

        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);

        /* Feed pre-fault RBC + PLT + COINCIDENT events so counters, histograms, and indices populate. */
        memset(&ev, 0, sizeof(ev));
        ev.flags = (1u << HP_EVF_SUBPEAK_SHIFT);
        ev.baseline_ch1 = 256u;
        ev.baseline_ch2 = 256u;
        for (i = 0u; i < 24u; ++i) {
            ev.ts_start = 1000u + i * 1000u;
            ev.width_samples = 120u;
            ev.peak_ch1 = 900u;  /* ~90 fL RBC */
            ev.peak_ch2 = 800u;
            ev.auc_ch1 = 54000u; /* W_eff = 12.0 us */
            ev.auc_ch2 = 43200u; /* S_ratio = 0.80 */
            layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        }
        for (i = 0u; i < 8u; ++i) {
            ev.ts_start = 30000u + i * 1000u;
            ev.width_samples = 70u;
            ev.peak_ch1 = 100u;  /* ~10 fL PLT */
            ev.peak_ch2 = 35u;
            ev.auc_ch1 = 3500u;  /* W_eff = 7.0 us */
            ev.auc_ch2 = 1120u;  /* S_ratio = 0.32 */
            layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        }
        ev.ts_start = 40000u;
        ev.width_samples = 180u;
        ev.peak_ch1 = 1600u; /* ~160 fL COINCIDENT */
        ev.peak_ch2 = 1280u;
        ev.auc_ch1 = 160000u;
        ev.auc_ch2 = 128000u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);

        layer2_finalize_snapshot(&l2, 0u, 50000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if (snap.rbc_count == 0u || snap.plt_count == 0u ||
            snap.mcv_fl_q16 == 0 || snap.mpv_fl_q16 == 0) {
            printf("FAIL: mid-run CH1_FAULT setup produced empty pre-fault state\n");
            failures++;
        }

        /* Now inject CH1_FAULT mid-run and finalize. */
        layer2_finalize_snapshot(&l2, HP_FLG_CH1_FAULT, 60000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        for (i = 0u; i < HP_RBC_HIST_BINS; ++i) {
            if (l2.rbc_hist[i] != 0u) hist_nonzero++;
        }
        for (i = 0u; i < HP_PLT_HIST_BINS; ++i) {
            if (l2.plt_hist[i] != 0u) hist_nonzero++;
        }
        if ((snap.active_flags & HP_FLG_CH1_FAULT) == 0u ||
            snap.rbc_count != 0u || snap.plt_count != 0u ||
            snap.rbc_count_corrected != 0u || snap.plt_count_corrected != 0u ||
            snap.mcv_fl_q16 != 0 || snap.rdw_pct_q16 != 0 ||
            snap.mpv_fl_q16 != 0 || snap.coinc_loss_pct_q16 != 0 ||
            hist_nonzero != 0) {
            printf("FAIL: mid-run CH1_FAULT invalidation (rbc=%u plt=%u rbc_c=%u plt_c=%u mcv=%d rdw=%d mpv=%d loss=%d hnz=%d flags=0x%x)\n",
                   snap.rbc_count, snap.plt_count, snap.rbc_count_corrected, snap.plt_count_corrected,
                   snap.mcv_fl_q16, snap.rdw_pct_q16, snap.mpv_fl_q16, snap.coinc_loss_pct_q16,
                   hist_nonzero, snap.active_flags);
            failures++;
        } else {
            printf("Mid-run CH1_FAULT full invalidation PASS (counts/indices/all hist bins zeroed)\n");
        }
    }

    /* 13. Coincidence doublet recovery conservation & rounding check */
    {
        Layer2State l2;
        StatsSnapshot snap;

        /* Parity-like mixture: rbc=5, plt=4, coinc=1 -> rbc_bias=0, rem=2 -> (6, 5), total=11 */
        layer2_init(&l2, 0u);
        l2.rbc_count = 5u;
        l2.plt_count = 4u;
        l2.coincident_count = 1u;
        l2.total_events = 10u;
        layer2_finalize_snapshot(&l2, 0u, 5120u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if (snap.rbc_count_corrected != 6u || snap.plt_count_corrected != 5u ||
            (snap.rbc_count_corrected + snap.plt_count_corrected) !=
                (snap.rbc_count + snap.plt_count + 2u * snap.coincident_count)) {
            printf("FAIL: doublet recovery (5,4,1) got (%u,%u)\n",
                   snap.rbc_count_corrected, snap.plt_count_corrected);
            failures++;
        }

        /* Zero single-cell mixture: rbc=0, plt=0, coinc=3 -> (6, 0) */
        layer2_init(&l2, 0u);
        l2.coincident_count = 3u;
        l2.total_events = 3u;
        layer2_finalize_snapshot(&l2, 0u, 5000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if (snap.rbc_count_corrected != 6u || snap.plt_count_corrected != 0u) {
            printf("FAIL: doublet recovery (0,0,3) got (%u,%u)\n",
                   snap.rbc_count_corrected, snap.plt_count_corrected);
            failures++;
        } else {
            printf("Doublet recovery conservation PASS (5,4,1->6,5; 0,0,3->6,0)\n");
        }
    }

    /* 14. Consecutive silent-Ch2 latch (< 50% total) & unclipped TRUNC_END -> COINCIDENT */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        PulseEvent ev;
        ClassifyResult res;
        StatsSnapshot snap;
        uint32_t i;

        /* 14a: 20 healthy RBCs + 12 consecutive silent-Ch2 RBCs (12/32 = 37.5% < 50%) */
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        memset(&ev, 0, sizeof(ev));
        ev.flags = (1u << HP_EVF_SUBPEAK_SHIFT);
        ev.width_samples = 120u;
        ev.peak_ch1 = 900u;
        ev.auc_ch1 = 54000u;
        ev.baseline_ch1 = 256u;
        ev.baseline_ch2 = 256u;
        for (i = 0u; i < 20u; ++i) {
            ev.ts_start = 1000u + i * 1000u;
            ev.peak_ch2 = 800u;
            ev.auc_ch2 = 43200u;
            layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        }
        if ((l2.ch2_fault_latched != 0u)) {
            printf("FAIL: CH2_FAULT latched falsely on healthy pulses\n");
            failures++;
        }
        for (i = 0u; i < 12u; ++i) {
            ev.ts_start = 25000u + i * 1000u;
            ev.peak_ch2 = 4u;
            ev.auc_ch2 = 120u; /* < 120 * 3 = 360 */
            layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        }
        layer2_finalize_snapshot(&l2, 0u, 50000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        if ((snap.active_flags & HP_FLG_CH2_FAULT) == 0u || l2.ch2_fault_latched == 0u) {
            printf("FAIL: consecutive CH2_FAULT latch missed 12/32 (flags=0x%x)\n", snap.active_flags);
            failures++;
        }

        /* 14b: unclipped TRUNC_END -> COINCIDENT (not SAT); clipped SAT_CH1 -> ARTIFACT_SAT */
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        memset(&ev, 0, sizeof(ev));
        ev.ts_start = 2000u;
        ev.width_samples = 512u;
        ev.peak_ch1 = 1300u;
        ev.peak_ch2 = 900u;
        ev.auc_ch1 = 300000u;
        ev.auc_ch2 = 220000u;
        ev.flags = HP_EVF_TRUNC_END | (3u << HP_EVF_SUBPEAK_SHIFT);
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        if (res.class_id != HP_CLS_COINCIDENT || l2.coincident_count != 1u || l2.sat_count != 0u) {
            printf("FAIL: unclipped TRUNC_END got cls=%u coinc=%u sat=%u\n",
                   res.class_id, l2.coincident_count, l2.sat_count);
            failures++;
        }
        ev.flags = HP_EVF_SAT_CH1 | HP_EVF_TRUNC_END | (1u << HP_EVF_SUBPEAK_SHIFT);
        ev.peak_ch1 = 4095u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        if (res.class_id != HP_CLS_ARTIFACT_SAT || l2.sat_count != 1u) {
            printf("FAIL: clipped SAT_CH1|TRUNC_END got cls=%u sat=%u\n",
                   res.class_id, l2.sat_count);
            failures++;
        } else {
            printf("CH2 consecutive latch & TRUNC_END->COINCIDENT PASS\n");
        }
    }

    /* 15. STM32L4 ADC_AWD1-assisted Layer 1 fast-path */
    {
        Layer1Config cfg;
        Layer1State l1;
        PulseEventRing ring;
        AdcSamplePair buf[HP_DMA_HALF_SAMPLES];
        PulseEvent ev;
        uint32_t i;
        uint32_t exp_sum1 = 0u, exp_sum2 = 0u;
        int sec15_fail = 0;

        cfg.maf_taps = 4u;
        cfg.min_pulse_samples = 6u;
        cfg.max_pulse_samples = 512u;
        cfg.end_debounce = 4u;
        cfg.thr_hi_min = 12u;
        cfg.sat_level = 4080u;

        layer1_init(&l1, &cfg);
        PulseEventRing_init(&ring);

        /* Warmup half (awd_triggered=0 must still run full path while idle_samples < 128) */
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = (uint16_t)(256u + (i & 1u));
            buf[i].ch2 = (uint16_t)(256u + ((i >> 1) & 1u));
        }
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        if (l1.total_samples != HP_DMA_HALF_SAMPLES || l1.idle_samples != HP_DMA_HALF_SAMPLES) {
            printf("FAIL: AWD1 warmup total=%u idle=%u\n", l1.total_samples, l1.idle_samples);
            sec15_fail++;
        }

        /* Quiet halves (awd_triggered=0): O(1) path skips full scan without fault. */
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = (uint16_t)(256u + (i & 3u));
            buf[i].ch2 = (uint16_t)(255u + (i & 3u));
        }
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        (void)exp_sum1; (void)exp_sum2;
        if (l1.total_samples != 3u * HP_DMA_HALF_SAMPLES ||
            l1.idle_samples != 3u * HP_DMA_HALF_SAMPLES ||
            __atomic_load_n(&l1.sticky_health_flags, __ATOMIC_RELAXED) != 0u) {
            printf("FAIL: AWD1 quiet halves total=%u idle=%u flags=0x%x\n",
                   l1.total_samples, l1.idle_samples,
                   __atomic_load_n(&l1.sticky_health_flags, __ATOMIC_RELAXED));
            sec15_fail++;
        }

        /* Active half (awd_triggered=1): real 40-sample pulse must emit cleanly */
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = (uint16_t)(256u + (i & 1u));
            buf[i].ch2 = (uint16_t)(256u + ((i >> 1) & 1u));
        }
        for (i = 100u; i < 140u; ++i) {
            buf[i].ch1 = 556u; /* +300 counts */
            buf[i].ch2 = 456u; /* +200 counts */
        }
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 1u, &ring);
        if (l1.total_samples != 4u * HP_DMA_HALF_SAMPLES || l1.pulses_emitted != 1u ||
            !PulseEventRing_pop(&ring, &ev) || ev.width_samples < 32u || ev.peak_ch1 < 250u) {
            printf("FAIL: AWD1 active pulse total=%u emitted=%u\n",
                   l1.total_samples, l1.pulses_emitted);
            sec15_fail++;
        }

        /* Quiet flatline half must still latch CH1_FAULT/CH2_FAULT and clear BASELINE_DRIFT_* */
        layer1_init(&l1, &cfg);
        PulseEventRing_init(&ring);
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = (uint16_t)(256u + (i & 1u));
            buf[i].ch2 = (uint16_t)(256u + (i & 1u));
        }
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        __atomic_store_n(&l1.sticky_health_flags,
                         HP_FLG_BASELINE_DRIFT_CH1 | HP_FLG_BASELINE_DRIFT_CH2,
                         __ATOMIC_RELAXED);
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = 256u;
            buf[i].ch2 = 256u;
        }
        /* Feed 3 consecutive quiet flat halves so streak-debounced fault latches reliably. */
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        layer1_process_half_awd(&l1, buf, HP_DMA_HALF_SAMPLES, 0u, &ring);
        {
            uint32_t flg = __atomic_load_n(&l1.sticky_health_flags, __ATOMIC_RELAXED);
            if ((flg & (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT)) != (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT) ||
                (flg & (HP_FLG_BASELINE_DRIFT_CH1 | HP_FLG_BASELINE_DRIFT_CH2)) != 0u) {
                printf("FAIL: AWD1 quiet flatline fault flags=0x%x\n", flg);
                sec15_fail++;
            }
        }

        if (sec15_fail == 0) {
            printf("layer1_process_half_awd PASS (O(1) quiet + streak fault + active pulse)\n");
        } else {
            failures += sec15_fail;
        }
    }

    /* 16. OFF_AXIS counts as an RBC while staying excluded from rbc_hist (Finding #8) */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        PulseEvent ev;
        ClassifyResult res;
        uint32_t hist_sum = 0u;
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        memset(&ev, 0, sizeof(ev));
        ev.ts_start = 1000u;
        ev.width_samples = 170u; /* 34 us */
        ev.peak_ch1 = 900u;      /* 90 fL */
        ev.peak_ch2 = 738u;
        ev.auc_ch1 = 90000u;     /* W_eff = 20.0 us */
        ev.auc_ch2 = 73800u;     /* S_ratio = 0.82 */
        ev.peak1_ch1 = 900u;
        ev.valley_ch1 = 540u;    /* dip = 0.40 */
        ev.peak2_ch1 = 860u;     /* sym = 0.95 */
        ev.flags = (2u << HP_EVF_SUBPEAK_SHIFT);
        layer2_classify_event(&l2, &ev, 0u, &fr, &res);
        for (uint32_t i = 0u; i < HP_RBC_HIST_BINS; ++i) hist_sum += l2.rbc_hist[i];
        if (res.class_id != HP_CLS_OFF_AXIS || l2.off_axis_count != 1u ||
            l2.rbc_count != 1u || hist_sum != 0u) {
            printf("FAIL: OFF_AXIS count/hist (cls=%u off=%u rbc=%u hist_sum=%u)\n",
                   res.class_id, l2.off_axis_count, l2.rbc_count, hist_sum);
            failures++;
        } else {
            printf("OFF_AXIS RBC count / hist exclusion PASS\n");
        }
    }

    /* 17. Poisson geometric renewal + Lambert-W0 unresolved coincidence recovery (Finding #7) */
    {
        Layer2State l2;
        StatsSnapshot snap;
        layer2_init(&l2, 0u);
        l2.rbc_count = 300u;
        l2.plt_count = 100u;
        l2.coincident_count = 200u;
        l2.total_events = 600u;
        layer2_finalize_snapshot(&l2, 0u, 300000u, 0u, 0u);
        (void)layer2_read_snapshot(&l2, &snap);
        /* n_doublet = 800, n_geom = 600^2 / 400 = 900 > 800! */
        if (snap.rbc_count_corrected + snap.plt_count_corrected < 899u) {
            printf("FAIL: Poisson unresolved recovery got %u + %u (expected ~900)\n",
                   snap.rbc_count_corrected, snap.plt_count_corrected);
            failures++;
        } else {
            printf("Poisson unresolved recovery PASS (tot_corr=%u)\n",
                   snap.rbc_count_corrected + snap.plt_count_corrected);
        }
    }

    /* 18. Margin-calibrated confidence across gates (Finding #10) */
    {
        Layer2State l2;
        FlaggedEventRing fr;
        PulseEvent ev;
        ClassifyResult r_edge, r_deep;
        layer2_init(&l2, 0u);
        FlaggedEventRing_init(&fr);
        memset(&ev, 0, sizeof(ev));
        ev.flags = (1u << HP_EVF_SUBPEAK_SHIFT);
        /* Clear RBC near 36 fL boundary vs deep inside 90 fL */
        ev.width_samples = 110u; ev.peak_ch1 = 370u; ev.auc_ch1 = 20000u; ev.auc_ch2 = 16000u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &r_edge);
        ev.width_samples = 120u; ev.peak_ch1 = 900u; ev.auc_ch1 = 54000u; ev.auc_ch2 = 45900u;
        layer2_classify_event(&l2, &ev, 0u, &fr, &r_deep);
        if (r_edge.class_id != HP_CLS_RBC || r_deep.class_id != HP_CLS_RBC ||
            r_deep.confidence_q8 <= r_edge.confidence_q8) {
            printf("FAIL: calibrated RBC confidence edge=%u deep=%u\n",
                   r_edge.confidence_q8, r_deep.confidence_q8);
            failures++;
        } else {
            printf("Margin-calibrated confidence PASS (RBC edge=%u < deep=%u)\n",
                   r_edge.confidence_q8, r_deep.confidence_q8);
        }
    }

    /* 19. hp_cmd_decoder + run reset / fault clear preserving calibration (Finding #13) */
    {
        HpCmdDecoder dec;
        uint8_t pkt[16];
        uint32_t len;
        uint8_t got = 0u;
        Layer1State l1; Layer2State l2; Layer3State l3;
        Layer1Config cfg = {4u, 6u, 512u, 4u, 12u, 4080u};
        q16_16_t cal_gain = 5698;

        hp_cmd_decoder_init(&dec);
        len = hp_pack_frame(pkt, (uint32_t)sizeof(pkt), HP_CMD_CLEAR_FAULTS, 7u, NULL, 0u);
        for (uint32_t i = 0u; i < len; ++i) {
            uint8_t r = hp_cmd_decoder_feed(&dec, pkt[i]);
            if (r != 0u) got = r;
        }
        if (got != HP_CMD_CLEAR_FAULTS) {
            printf("FAIL: cmd decoder got=0x%x exp 0x%x\n", got, HP_CMD_CLEAR_FAULTS);
            failures++;
        }
        /* Corrupt CRC must be rejected */
        pkt[len - 1u] ^= 0xFFu;
        got = 0u;
        for (uint32_t i = 0u; i < len; ++i) {
            uint8_t r = hp_cmd_decoder_feed(&dec, pkt[i]);
            if (r != 0u) got = r;
        }
        if (got != 0u) {
            printf("FAIL: cmd decoder accepted bad CRC\n");
            failures++;
        }
        layer1_init(&l1, &cfg);
        l1.sticky_health_flags = HP_FLG_CH1_FAULT;
        l1.ch1_flat_streak = 5u;
        layer1_clear_faults(&l1);
        layer2_init(&l2, 0u);
        l2.calibrated = 1u;
        l2.inv_gain_fl_per_cnt_q16 = cal_gain;
        l2.ch2_fault_latched = 1u;
        l2.rbc_count = 42u;
        l2.active_flags = HP_FLG_CALIBRATED | HP_FLG_CH2_FAULT;
        layer2_clear_faults(&l2);
        layer2_reset_run(&l2);
        layer3_init(&l3);
        l3.seq_no = 99u;
        layer3_reset_run(&l3);
        if (l1.sticky_health_flags != 0u || l1.ch1_flat_streak != 0u ||
            l2.ch2_fault_latched != 0u || l2.rbc_count != 0u ||
            l2.calibrated != 1u || l2.inv_gain_fl_per_cnt_q16 != cal_gain ||
            (l2.active_flags & HP_FLG_CALIBRATED) == 0u ||
            (l2.active_flags & HP_FLG_CH2_FAULT) != 0u || l3.seq_no != 0u) {
            printf("FAIL: reset/clear_faults semantics\n");
            failures++;
        } else {
            printf("Commands, clear_faults & run reset (cal preserved) PASS\n");
        }
    }

    /* 20. Low-noise (0.5-count) stream must NOT falsely latch CH*_FAULT, real disconnect MUST (N1) */
    {
        Layer1State l1;
        Layer1Config cfg = {4u, 6u, 512u, 4u, 12u, 4080u};
        PulseEventRing ring;
        AdcSamplePair buf[HP_DMA_HALF_SAMPLES];
        uint32_t h, i;
        int n1_fail = 0;

        layer1_init(&l1, &cfg);
        PulseEventRing_init(&ring);
        /* 20 consecutive halves where all 4 skewed health-check points sit exactly on 256,
         * while sample index 100 carries a tiny +/-1 count fluctuation (~0.5-count noise). */
        for (h = 0u; h < 20u; ++h) {
            for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
                buf[i].ch1 = 256u;
                buf[i].ch2 = 256u;
            }
            buf[100].ch1 = (uint16_t)(256u + ((h & 1u) ? 1u : (uint16_t)-1));
            buf[101].ch2 = (uint16_t)(256u + ((h & 1u) ? (uint16_t)-1 : 1u));
            layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ring);
        }
        if ((l1.sticky_health_flags & (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT)) != 0u) {
            printf("FAIL: N1 low-noise stream latched false fault flags=0x%x\n", l1.sticky_health_flags);
            n1_fail++;
        }
        /* Now feed 3 genuinely flat halves (disconnect) -> MUST latch both faults. */
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = 256u;
            buf[i].ch2 = 256u;
        }
        layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ring);
        layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ring);
        layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ring);
        if ((l1.sticky_health_flags & (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT)) !=
            (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT)) {
            printf("FAIL: N1 genuine disconnect failed to latch flags=0x%x\n", l1.sticky_health_flags);
            n1_fail++;
        }
        if (n1_fail == 0) {
            printf("N1 low-noise no-false-fault + real disconnect PASS\n");
        } else {
            failures += n1_fail;
        }
    }

    /* 21. Forced mid-pop preemption during reset via consumer-side drain() (N2) */
    {
        PulseEventRing ring;
        PulseEvent ev;
        uint32_t saved_t, h_after, k;
        int n2_fail = 0;

        PulseEventRing_init(&ring);
        memset(&ev, 0, sizeof(ev));
        for (k = 0u; k < 10u; ++k) {
            ev.ts_start = k + 1u;
            if (!PulseEventRing_push(&ring, &ev)) n2_fail++;
        }
        /* Consumer reads tail = 3, gets preempted before storing tail = 4. */
        for (k = 0u; k < 3u; ++k) {
            if (!PulseEventRing_pop(&ring, &ev)) n2_fail++;
        }
        saved_t = ring.tail; /* == 3 */
        /* Producer pauses (does NOT call init!); consumer resumes & finishes pop, then drains. */
        ring.tail = saved_t + 1u; /* == 4 */
        h_after = ring.head;      /* == 10 (monotonic, never reset to 0!) */
        PulseEventRing_drain(&ring);
        if (PulseEventRing_count(&ring) != 0u || ring.head != h_after || ring.tail != h_after) {
            printf("FAIL: N2 drain count=%u head=%u tail=%u\n",
                   PulseEventRing_count(&ring), ring.head, ring.tail);
            n2_fail++;
        }
        /* Subsequent pushes and pops for the new run must succeed cleanly. */
        ev.ts_start = 999u;
        if (!PulseEventRing_push(&ring, &ev) || !PulseEventRing_pop(&ring, &ev) || ev.ts_start != 999u) {
            printf("FAIL: N2 post-drain push/pop failed\n");
            n2_fail++;
        }
        if (n2_fail == 0) {
            printf("N2 consumer-side ring drain reset (no underflow) PASS\n");
        } else {
            failures += n2_fail;
        }
    }

    /* 22. End-to-end streaming reset + fast blk4 first-buffer warmup (N2 + N4) */
    {
        Layer1State l1; Layer2State l2; Layer3State l3;
        Layer1Config cfg = {4u, 6u, 512u, 4u, 12u, 4080u};
        PulseEventRing ev_ring;
        FlaggedEventRing fl_ring;
        AdcSamplePair buf[HP_DMA_HALF_SAMPLES];
        PulseEvent ev;
        ClassifyResult res;
        uint32_t i;
        int n4_fail = 0;

        layer1_init(&l1, &cfg);
        layer2_init(&l2, 0u);
        layer3_init(&l3);
        PulseEventRing_init(&ev_ring);
        FlaggedEventRing_init(&fl_ring);

        /* Put a pulse in the first buffer after index 128 -> must warm up cleanly and detect it. */
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            buf[i].ch1 = (uint16_t)(256u + ((i & 1u) ? 1u : 0u));
            buf[i].ch2 = (uint16_t)(256u + ((i & 1u) ? 0u : 1u));
        }
        for (i = 200u; i < 260u; ++i) {
            buf[i].ch1 = 1100u;
            buf[i].ch2 = 900u;
        }
        layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ev_ring);
        if (l1.idle_samples < 128u || l1.pulses_emitted != 1u ||
            (l1.sticky_health_flags & HP_FLG_L1_OVERRUN) != 0u) {
            printf("FAIL: N4 first-buffer warmup idle=%u emitted=%u flags=0x%x\n",
                   l1.idle_samples, l1.pulses_emitted, l1.sticky_health_flags);
            n4_fail++;
        }

        /* Simulate full 3-stage reset mid-stream without losing ring consistency. */
        layer1_reset_run(&l1);
        PulseEventRing_drain(&ev_ring);
        layer2_reset_run(&l2);
        FlaggedEventRing_drain(&fl_ring);
        layer3_reset_run(&l3);

        if (PulseEventRing_count(&ev_ring) != 0u || FlaggedEventRing_count(&fl_ring) != 0u ||
            l1.idle_samples != 0u || l1.total_samples != 0u) {
            printf("FAIL: N2/N4 post-reset state inconsistent\n");
            n4_fail++;
        }

        /* Re-run first buffer after reset and classify cleanly. */
        layer1_process_half(&l1, buf, HP_DMA_HALF_SAMPLES, &ev_ring);
        while (PulseEventRing_pop(&ev_ring, &ev)) {
            layer2_classify_event(&l2, &ev, l1.sticky_health_flags, &fl_ring, &res);
        }
        if (l2.rbc_count != 1u || l2.total_events != 1u) {
            printf("FAIL: N2/N4 post-reset pulse classify rbc=%u total=%u\n",
                   l2.rbc_count, l2.total_events);
            n4_fail++;
        }
        if (n4_fail == 0) {
            printf("N2/N4 streaming reset + fast blk4 first-buffer warmup PASS\n");
        } else {
            failures += n4_fail;
        }
    }

    if (failures == 0) {
        printf("UNIT TESTS: ALL PASSED\n");
    }
    return failures ? 1 : 0;
}
