#include "selftest.h"
#include "model_params.h"

static void default_l1_cfg(Layer1Config *cfg) {
    cfg->maf_taps = 4u;
    cfg->min_pulse_samples = 6u;
    cfg->max_pulse_samples = 512u;
    cfg->end_debounce = 4u;
    cfg->thr_hi_min = 12u;
    cfg->sat_level = HP_ADC_SAT_LEVEL;
}

static void feed_idle(Layer1State *l1, PulseEventRing *ev_ring, uint32_t count) {
    AdcSamplePair buf[32];
    uint32_t i;
    for (i = 0u; i < 32u; ++i) {
        buf[i].ch1 = HP_NOMINAL_BASELINE_CNT;
        buf[i].ch2 = HP_NOMINAL_BASELINE_CNT;
    }
    while (count > 0u) {
        uint32_t n = (count > 32u) ? 32u : count;
        layer1_process_half(l1, buf, n, ev_ring);
        count -= n;
    }
}

static uint16_t tri_val(int32_t dx, int32_t half_w, uint32_t amp) {
    int32_t adx = (dx < 0) ? -dx : dx;
    if (adx >= half_w || half_w <= 0) {
        return 0u;
    }
    return (uint16_t)((amp * (uint32_t)(half_w - adx)) / (uint32_t)half_w);
}

static int inject_and_classify(Layer1State *l1, Layer2State *l2,
                               PulseEventRing *ev_ring, FlaggedEventRing *fl_ring,
                               uint32_t amp1, uint32_t amp2, int32_t half_w,
                               int bimodal, ClassifyResult *out_res) {
    Layer1Config cfg;
    AdcSamplePair buf[32];
    PulseEvent ev;
    uint32_t fill = 0u;
    int32_t total;
    int32_t i;

    default_l1_cfg(&cfg);
    layer1_init(l1, &cfg);
    layer2_init(l2, 0u);
    PulseEventRing_init(ev_ring);
    FlaggedEventRing_init(fl_ring);

    /* Complete 128-sample warmup with a small steady margin. */
    feed_idle(l1, ev_ring, 160u);

    if (bimodal != 0) {
        /* Two overlapping triangular lobes: R_lobe=50, half_sep=35 ->
         * peak1=amp1, peak2=0.96*amp1, valley=0.588*amp1 (dip ~0.39, sym ~0.96),
         * total width ~169 samples (33.8 us), W_eff ~19.6 us. */
        int32_t r_lobe = 50;
        int32_t half_sep = 35;
        uint32_t a1_r = (amp1 * 96u) / 100u;
        uint32_t a2_r = (amp2 * 96u) / 100u;
        total = 2 * (half_sep + r_lobe) + 1;
        for (i = 0; i < total; ++i) {
            int32_t x = i - (half_sep + r_lobe);
            uint32_t v1 = (uint32_t)tri_val(x + half_sep, r_lobe, amp1) +
                          (uint32_t)tri_val(x - half_sep, r_lobe, a1_r);
            uint32_t v2 = (uint32_t)tri_val(x + half_sep, r_lobe, amp2) +
                          (uint32_t)tri_val(x - half_sep, r_lobe, a2_r);
            uint32_t s1 = (uint32_t)HP_NOMINAL_BASELINE_CNT + v1;
            uint32_t s2 = (uint32_t)HP_NOMINAL_BASELINE_CNT + v2;
            buf[fill].ch1 = (uint16_t)((s1 > 4095u) ? 4095u : s1);
            buf[fill].ch2 = (uint16_t)((s2 > 4095u) ? 4095u : s2);
            fill++;
            if (fill == 32u) {
                layer1_process_half(l1, buf, fill, ev_ring);
                fill = 0u;
            }
        }
    } else {
        total = 2 * half_w + 1;
        for (i = 0; i < total; ++i) {
            int32_t x = i - half_w;
            uint32_t s1 = (uint32_t)HP_NOMINAL_BASELINE_CNT + (uint32_t)tri_val(x, half_w, amp1);
            uint32_t s2 = (uint32_t)HP_NOMINAL_BASELINE_CNT + (uint32_t)tri_val(x, half_w, amp2);
            buf[fill].ch1 = (uint16_t)((s1 > 4095u) ? 4095u : s1);
            buf[fill].ch2 = (uint16_t)((s2 > 4095u) ? 4095u : s2);
            fill++;
            if (fill == 32u) {
                layer1_process_half(l1, buf, fill, ev_ring);
                fill = 0u;
            }
        }
    }
    if (fill > 0u) {
        layer1_process_half(l1, buf, fill, ev_ring);
    }
    feed_idle(l1, ev_ring, 32u);
    layer1_flush(l1, ev_ring);

    if (!PulseEventRing_pop(ev_ring, &ev)) {
        return 0;
    }
    layer2_classify_event(l2, &ev, 0u, fl_ring, out_res);
    return 1;
}

typedef struct {
    uint8_t  out[128];
    uint32_t len;
    uint32_t calls;
} BistUartMock;

static uint32_t bist_uart_write_7b(const uint8_t *data, uint32_t len, void *ctx) {
    BistUartMock *m = (BistUartMock *)ctx;
    uint32_t n;
    uint32_t i;
    m->calls++;
    /* Return 0 on every 3rd call to exercise partial-write retry/resume state. */
    if ((m->calls % 3u) == 0u) {
        return 0u;
    }
    n = (len > 7u) ? 7u : len;
    if (m->len + n > (uint32_t)sizeof(m->out)) {
        n = (uint32_t)sizeof(m->out) - m->len;
    }
    for (i = 0u; i < n; ++i) {
        m->out[m->len + i] = data[i];
    }
    m->len += n;
    return n;
}

int hp_run_bist(Layer1State *l1, Layer2State *l2, Layer3State *l3,
                PulseEventRing *ev_ring, FlaggedEventRing *fl_ring,
                uint32_t *out_passed_mask) {
    uint32_t mask = 0u;
    Layer1Config cfg;
    ClassifyResult res;

    /* Bit 0: Q16.16 ratio/div saturation, isqrt_u64, and Poisson LUT sanity. */
    {
        int ok = 1;
        q16_16_t p1 = layer2_poisson_lut_q16(10000);
        if (q16_ratio_u32(100u, 0u) != Q16_MAX) ok = 0;
        if (q16_ratio_u32(1u, 2u) != Q16_HALF) ok = 0;
        if (q16_ratio_u32(100000u, 1u) != Q16_MAX) ok = 0;
        if (q16_ratio_u32(300000u, 100000u) != q16_from_int(3)) ok = 0;
        if (q16_ratio_u32(0x10000000u, 0x04000000u) != q16_from_int(4)) ok = 0;
        if (q16_ratio_u32(0x01000000u, 0x02000000u) != Q16_HALF) ok = 0;
        if (q16_div_sat(Q16_MIN, -Q16_ONE) != Q16_MAX) ok = 0;
        if (q16_div_sat(Q16_ONE, 0) != Q16_MAX) ok = 0;
        if (q16_div_sat(-Q16_ONE, 0) != Q16_MIN) ok = 0;
        if (hp_isqrt_u64(0ull) != 0u || hp_isqrt_u64(144ull) != 12u ||
            hp_isqrt_u64(1000000000000ull) != 1000000u) ok = 0;
        if (layer2_poisson_lut_q16(0) != 0 ||
            layer2_poisson_lut_q16(HP_THR_POISSON_X_MAX_Q16) != HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u] ||
            p1 <= 10000) ok = 0;
        if (ok != 0) mask |= (1u << 0);
    }

    /* Bit 1: CRC-16/CCITT-FALSE and FNV-1a 32-bit known-answer vectors. */
    {
        static const uint8_t vec[9] = { '1','2','3','4','5','6','7','8','9' };
        uint16_t crc = hp_crc16_ccitt(vec, 9u);
        uint32_t fnv = hp_fnv1a_update(HP_FNV1A_INIT, vec, 9u);
        if (crc == 0x29B1u && fnv == 0xBB86B11Cu) {
            mask |= (1u << 1);
        }
    }

    /* Bit 2: Normal RBC (90 fL, k=0.85, W_eff=12.0 us). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 900u, 765u, 60, 0, &res) &&
        res.class_id == (uint8_t)HP_CLS_RBC) {
        mask |= (1u << 2);
    }

    /* Bit 3: Normal PLT (10 fL, k=0.32, W_eff=7.0 us). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 100u, 32u, 35, 0, &res) &&
        res.class_id == (uint8_t)HP_CLS_PLT) {
        mask |= (1u << 3);
    }

    /* Bit 4: Off-axis M-shape (90 fL, k=0.82, bimodal dip ~0.39, sym ~0.96). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 900u, 738u, 0, 1, &res) &&
        res.class_id == (uint8_t)HP_CLS_OFF_AXIS) {
        mask |= (1u << 4);
    }

    /* Bit 5: Coincident doublet (170 fL > 145 fL, k=0.85). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 1700u, 1445u, 65, 0, &res) &&
        res.class_id == (uint8_t)HP_CLS_COINCIDENT) {
        mask |= (1u << 5);
    }

    /* Bit 6: Bubble (240 fL, k=0.12). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 2400u, 288u, 80, 0, &res) &&
        res.class_id == (uint8_t)HP_CLS_BUBBLE) {
        mask |= (1u << 6);
    }

    /* Bit 7: Ambiguous overlap (26 fL, k=0.54, FF=0.50 -> UNKNOWN + MARGIN_LOW). */
    if (inject_and_classify(l1, l2, ev_ring, fl_ring, 260u, 140u, 45, 0, &res) &&
        res.class_id == (uint8_t)HP_CLS_UNKNOWN &&
        (res.feature_mask & HP_FEAT_MARGIN_LOW) != 0u) {
        mask |= (1u << 7);
    }

    /* Bit 8: Calibration bead API sanity (50 fL bead @ 575 counts -> ~5698 Q16.16 fL/cnt). */
    {
        PulseEvent bev;
        int ok = 1;
        layer2_init(l2, 0u);
        bev.ts_start = 0u;
        bev.auc_ch1 = 0u;
        bev.auc_ch2 = 0u;
        bev.width_samples = 60u;
        bev.peak_ch1 = 10u; /* too small -> must reject */
        bev.peak_ch2 = 5u;
        bev.t_peak_ch1 = 30u;
        bev.peak1_ch1 = 10u;
        bev.valley_ch1 = 10u;
        bev.peak2_ch1 = 0u;
        bev.flags = 0u;
        bev.baseline_ch1 = HP_NOMINAL_BASELINE_CNT;
        bev.baseline_ch2 = HP_NOMINAL_BASELINE_CNT;
        if (layer2_calibrate_from_bead(l2, (const PulseEvent *)0, q16_from_int(50)) != 0) ok = 0;
        if (layer2_calibrate_from_bead(l2, &bev, q16_from_int(50)) != 0) ok = 0;
        bev.peak_ch1 = 575u;
        bev.flags = HP_EVF_SAT_CH1;
        if (layer2_calibrate_from_bead(l2, &bev, q16_from_int(50)) != 0) ok = 0;
        bev.flags = 0u;
        if (layer2_calibrate_from_bead(l2, &bev, 0) != 0) ok = 0;
        if (layer2_calibrate_from_bead(l2, &bev, q16_from_int(50)) != 1) ok = 0;
        if (l2->inv_gain_fl_per_cnt_q16 < 5690 || l2->inv_gain_fl_per_cnt_q16 > 5710) ok = 0;
        if (l2->calibrated != 1u || (l2->active_flags & HP_FLG_CALIBRATED) == 0u) ok = 0;
        if (ok != 0) mask |= (1u << 8);
    }

    /* Bit 9: Layer 3 partial-write resumable framing + CRC + LOG_DIGEST check. */
    {
        BistUartMock m;
        FlaggedEvent fe;
        uint32_t tries = 0u;
        int ok = 1;
        uint32_t pos = 0u;
        uint32_t f_idx = 0u;
        m.len = 0u;
        m.calls = 0u;
        layer3_init(l3);
        FlaggedEventRing_init(fl_ring);

        fe.seq_ts = 100u;
        fe.height_fl_q16 = q16_from_int(170);
        fe.auc_norm_q16 = q16_from_int(200);
        fe.width_us_q16 = q16_from_int(20);
        fe.scatter_ratio_q8 = 217u;
        fe.feature_mask = HP_FEAT_VOL;
        fe.class_id = (uint8_t)HP_CLS_COINCIDENT;
        fe.confidence_q8 = 228u;
        fe.dip_depth_q8 = 0u;
        fe.form_factor_q8 = 128u;
        (void)FlaggedEventRing_push(fl_ring, &fe);
        fe.seq_ts = 200u;
        (void)FlaggedEventRing_push(fl_ring, &fe);

        while ((FlaggedEventRing_count(fl_ring) > 0u || l3->tx_len > 0u) && tries < 64u) {
            (void)layer3_drain_flagged(l3, fl_ring, 2u, bist_uart_write_7b, &m);
            tries++;
        }
        tries = 0u;
        while (!layer3_publish_log_digest(l3, bist_uart_write_7b, &m) && tries < 64u) {
            tries++;
        }

        if (m.len != 90u || l3->frames_sent != 3u || l3->flagged_sent != 2u ||
            l3->tx_partial_retries == 0u) {
            ok = 0;
        }
        while (ok != 0 && pos + 10u <= m.len) {
            uint16_t seq = (uint16_t)((uint16_t)m.out[pos + 4u] | ((uint16_t)m.out[pos + 5u] << 8));
            uint16_t plen = (uint16_t)((uint16_t)m.out[pos + 6u] | ((uint16_t)m.out[pos + 7u] << 8));
            uint32_t end = pos + 8u + (uint32_t)plen + 2u;
            uint16_t got_crc;
            uint16_t exp_crc;
            if (m.out[pos] != HP_FRAME_SYNC0 || m.out[pos + 1u] != HP_FRAME_SYNC1 ||
                end > m.len || seq != (uint16_t)f_idx) {
                ok = 0;
                break;
            }
            got_crc = (uint16_t)((uint16_t)m.out[pos + 8u + plen] |
                                 ((uint16_t)m.out[pos + 9u + plen] << 8));
            exp_crc = hp_crc16_ccitt(&m.out[pos + 2u], 6u + (uint32_t)plen);
            if (got_crc != exp_crc) {
                ok = 0;
                break;
            }
            if (f_idx == 2u) {
                uint32_t fc = (uint32_t)m.out[pos + 8u] |
                              ((uint32_t)m.out[pos + 9u] << 8) |
                              ((uint32_t)m.out[pos + 10u] << 16) |
                              ((uint32_t)m.out[pos + 11u] << 24);
                uint32_t h = (uint32_t)m.out[pos + 12u] |
                             ((uint32_t)m.out[pos + 13u] << 8) |
                             ((uint32_t)m.out[pos + 14u] << 16) |
                             ((uint32_t)m.out[pos + 15u] << 24);
                if (m.out[pos + 3u] != HP_MSG_LOG_DIGEST || fc != 2u ||
                    h != hp_fnv1a_update(HP_FNV1A_INIT, m.out, 68u)) {
                    ok = 0;
                }
            }
            pos = end;
            f_idx++;
        }
        if (ok != 0 && f_idx == 3u && pos == m.len) {
            mask |= (1u << 9);
        }
    }

    /* Restore clean initialized state across all caller-owned structs/rings. */
    default_l1_cfg(&cfg);
    layer1_init(l1, &cfg);
    layer2_init(l2, 0u);
    layer3_init(l3);
    PulseEventRing_init(ev_ring);
    FlaggedEventRing_init(fl_ring);

    if (out_passed_mask != (uint32_t *)0) {
        *out_passed_mask = mask;
    }
    return (mask == HP_BIST_ALL_PASS_MASK) ? 1 : 0;
}
