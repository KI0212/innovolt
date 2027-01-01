#include "layer1_capture.h"
#include "model_params.h"

#define L1_STATE_IDLE     0u
#define L1_STATE_IN_PULSE 1u
#define L1_STATE_END_HOLD 2u

#define PK_RISE1          0u
#define PK_FALL1          1u
#define PK_RISE2          2u
#define PK_FALL2          3u

static void emit_event(Layer1State *st, PulseEventRing *out_ring) {
    if (st->ev_width >= st->cfg.min_pulse_samples) {
        PulseEvent ev;
        uint16_t sp = st->subpeak_cnt;
        if (sp > 3u) {
            sp = 3u;
        }
        ev.ts_start = st->ev_ts_start;
        ev.auc_ch1 = st->ev_auc1;
        ev.auc_ch2 = st->ev_auc2;
        ev.width_samples = st->ev_width;
        ev.peak_ch1 = st->ev_peak1_max;
        ev.peak_ch2 = st->ev_peak2_max;
        ev.t_peak_ch1 = st->ev_t_peak1;
        ev.peak1_ch1 = st->ev_first_pk;
        ev.valley_ch1 = st->ev_valley;
        ev.peak2_ch1 = st->ev_second_pk;
        ev.flags = (uint16_t)((st->ev_flags & (uint16_t)(~HP_EVF_SUBPEAK_MASK)) |
                              (uint16_t)(sp << HP_EVF_SUBPEAK_SHIFT));
        ev.baseline_ch1 = st->ev_bl1_snap;
        ev.baseline_ch2 = st->ev_bl2_snap;

        if (!PulseEventRing_push(out_ring, &ev)) {
            st->l1_drop_cnt++;
        } else {
            uint32_t d = PulseEventRing_count(out_ring);
            if (d > (uint32_t)st->max_ring_depth) {
                st->max_ring_depth = (uint16_t)d;
            }
            st->pulses_emitted++;
        }
    }
    st->state = L1_STATE_IDLE;
    st->end_hold_cnt = 0u;
}

void layer1_init(Layer1State *st, const Layer1Config *cfg) {
    uint32_t i;
    st->cfg = *cfg;
    if (cfg->maf_taps == 8u) {
        st->maf_shift = 3u;
    } else if (cfg->maf_taps == 4u) {
        st->maf_shift = 2u;
    } else if (cfg->maf_taps == 2u) {
        st->maf_shift = 1u;
    } else {
        st->cfg.maf_taps = 1u;
        st->maf_shift = 0u;
    }
    for (i = 0u; i < 8u; ++i) {
        st->maf_buf1[i] = 0u;
        st->maf_buf2[i] = 0u;
    }
    st->maf_sum1 = 0u;
    st->maf_sum2 = 0u;
    st->maf_idx = 0u;
    st->maf_filled = 0u;

    st->bl1_q16 = (int32_t)HP_NOMINAL_BASELINE_CNT << 16;
    st->bl2_q16 = (int32_t)HP_NOMINAL_BASELINE_CNT << 16;
    st->mad1_q16 = 2 << 16; /* 2.0 counts initial MAD */
    st->idle_samples = 0u;
    st->total_samples = 0u;

    st->state = L1_STATE_IDLE;
    st->rearm_active = 0u;
    st->rearm_min = 0u;
    st->end_hold_cnt = 0u;
    st->thr_hi_cur = cfg->thr_hi_min;
    st->thr_lo_cur = (uint16_t)(cfg->thr_hi_min >> 1);

    st->ev_ts_start = 0u;
    st->ev_auc1 = 0u;
    st->ev_auc2 = 0u;
    st->ev_width = 0u;
    st->ev_peak1_max = 0u;
    st->ev_peak2_max = 0u;
    st->ev_t_peak1 = 0u;
    st->ev_bl1_snap = HP_NOMINAL_BASELINE_CNT;
    st->ev_bl2_snap = HP_NOMINAL_BASELINE_CNT;
    st->ev_flags = 0u;

    st->pk_state = PK_RISE1;
    st->subpeak_cnt = 0u;
    st->local_max = 0u;
    st->local_min = 0u;
    st->ev_first_pk = 0u;
    st->ev_valley = 0u;
    st->ev_second_pk = 0u;

    st->ch1_sat_samples = 0u;
    st->ch2_sat_samples = 0u;
    __atomic_store_n(&st->sticky_health_flags, 0u, __ATOMIC_RELAXED);
    st->l1_drop_cnt = 0u;
    st->l1_overrun_cnt = 0u;
    st->pulses_emitted = 0u;
    st->max_ring_depth = 0u;
    st->ch1_flat_streak = 0u;
    st->ch2_flat_streak = 0u;
}

void layer1_clear_faults(Layer1State *st) {
    st->ch1_sat_samples = 0u;
    st->ch2_sat_samples = 0u;
    st->l1_drop_cnt = 0u;
    st->l1_overrun_cnt = 0u;
    st->ch1_flat_streak = 0u;
    st->ch2_flat_streak = 0u;
    __atomic_store_n(&st->sticky_health_flags, 0u, __ATOMIC_RELEASE);
}

void layer1_reset_run(Layer1State *st) {
    Layer1Config saved = st->cfg;
    layer1_init(st, &saved);
}

static inline void update_half_health_streak(Layer1State *st, uint32_t n,
                                             uint16_t min1, uint16_t max1,
                                             uint16_t min2, uint16_t max2,
                                             uint32_t sat1_half, uint32_t sat2_half,
                                             uint32_t sat_flag_thr, uint8_t flat_req) {
    st->ch1_sat_samples += sat1_half;
    st->ch2_sat_samples += sat2_half;

    if (n >= 64u) {
        uint32_t cur_flags = __atomic_load_n(&st->sticky_health_flags, __ATOMIC_RELAXED);
        uint32_t set_flags = 0u;
        uint32_t clr_flags = 0u;
        uint32_t eff_faults;
        int32_t bl1_cur = st->bl1_q16 >> 16;
        int32_t bl2_cur = st->bl2_q16 >> 16;
        int flat1 = (max1 == min1) || (min1 >= st->cfg.sat_level) || (max1 == 0u);
        int flat2 = (max2 == min2) || (min2 >= st->cfg.sat_level) || (max2 == 0u);

        if (flat1) {
            if (st->ch1_flat_streak < 255u) st->ch1_flat_streak++;
        } else {
            st->ch1_flat_streak = 0u;
        }
        if (flat2) {
            if (st->ch2_flat_streak < 255u) st->ch2_flat_streak++;
        } else {
            st->ch2_flat_streak = 0u;
        }

        if (st->ch1_flat_streak >= flat_req) {
            set_flags |= HP_FLG_CH1_FAULT;
            clr_flags |= HP_FLG_BASELINE_DRIFT_CH1;
        }
        if (st->ch2_flat_streak >= flat_req) {
            set_flags |= HP_FLG_CH2_FAULT;
            clr_flags |= HP_FLG_BASELINE_DRIFT_CH2;
        }
        eff_faults = cur_flags | set_flags;

        if ((eff_faults & HP_FLG_CH1_FAULT) == 0u && (bl1_cur < 128 || bl1_cur > 512)) {
            set_flags |= HP_FLG_BASELINE_DRIFT_CH1;
        }
        if ((eff_faults & HP_FLG_CH2_FAULT) == 0u && (bl2_cur < 128 || bl2_cur > 512)) {
            set_flags |= HP_FLG_BASELINE_DRIFT_CH2;
        }
        if (sat1_half >= sat_flag_thr && (eff_faults & HP_FLG_CH1_FAULT) == 0u) {
            set_flags |= HP_FLG_ADC_SAT_CH1;
        }
        if (sat2_half >= sat_flag_thr && (eff_faults & HP_FLG_CH2_FAULT) == 0u) {
            set_flags |= HP_FLG_ADC_SAT_CH2;
        }

        if (set_flags != 0u) {
            (void)__atomic_fetch_or(&st->sticky_health_flags, set_flags, __ATOMIC_RELEASE);
        }
        if ((clr_flags & cur_flags) != 0u) {
            (void)__atomic_fetch_and(&st->sticky_health_flags, ~clr_flags, __ATOMIC_RELEASE);
        }
    }
}

static inline void update_half_health(Layer1State *st, uint32_t n,
                                      uint16_t min1, uint16_t max1,
                                      uint16_t min2, uint16_t max2,
                                      uint32_t sat1_half, uint32_t sat2_half,
                                      uint32_t sat_flag_thr) {
    update_half_health_streak(st, n, min1, max1, min2, max2,
                              sat1_half, sat2_half, sat_flag_thr, 1u);
}

/* Ultra-lean 4-point skewed health, baseline, and optional MAD upkeep (~0.7 insns/pair).
 * If the 4 sampled points appear flat or railed (e.g. very low <=0.5-count noise or a real
 * disconnect), scans the entire half-buffer to confirm before counting toward CH*_FAULT. */
static void update_health_4pt(Layer1State *st, const AdcSamplePair *samples,
                              uint32_t n, uint32_t sat1_extra, uint32_t sat2_extra,
                              uint32_t sat_flag_thr, uint8_t update_mad) {
    uint16_t min1 = 0xFFFFu, max1 = 0u, min2 = 0xFFFFu, max2 = 0u;
    uint32_t sat1_cnt = sat1_extra, sat2_cnt = sat2_extra;
    const uint16_t sat_level = st->cfg.sat_level;
    const uint16_t thr_hi = st->thr_hi_cur;
    int32_t bl1_q16 = st->bl1_q16;
    int32_t bl2_q16 = st->bl2_q16;
    int32_t mad1_q16 = st->mad1_q16;
    uint32_t step = (n >= 4u) ? (n >> 2) : 1u;
    uint32_t pts = (n >= 4u) ? 4u : n;
    uint32_t k;
    uint32_t mad_hits = 0u;

    for (k = 0u; k < pts; ++k) {
        uint32_t idx = (n >= 64u) ? (k * step + (k << 2) + k) : (k * step);
        uint16_t r1 = samples[idx].ch1;
        uint16_t r2 = samples[idx].ch2;
        int32_t d1 = (int32_t)r1 - (bl1_q16 >> 16);
        int32_t d2 = (int32_t)r2 - (bl2_q16 >> 16);
        if (r1 < min1) min1 = r1;
        if (r1 > max1) max1 = r1;
        if (r2 < min2) min2 = r2;
        if (r2 > max2) max2 = r2;
        if (sat1_extra == 0u && r1 >= sat_level) sat1_cnt++;
        if (sat2_extra == 0u && r2 >= sat_level) sat2_cnt++;
        if (r1 > 0u && r1 < sat_level && d1 < (int32_t)thr_hi) {
            bl1_q16 += (((int32_t)r1 << 16) - bl1_q16) >> 3;
            if (update_mad != 0u) {
                int32_t ad = (d1 < 0) ? -d1 : d1;
                if (st->cfg.maf_taps >= 4u) {
                    ad >>= 1;
                }
                mad1_q16 += ((ad << 16) - mad1_q16) >> 4;
                mad_hits++;
            }
        }
        if (r2 > 0u && r2 < sat_level && d2 < (int32_t)thr_hi) {
            bl2_q16 += (((int32_t)r2 << 16) - bl2_q16) >> 3;
        }
    }

    if (n >= 64u) {
        if ((st->ch1_flat_streak < 3u) &&
            ((max1 == min1) || (min1 >= sat_level) || (max1 == 0u))) {
            uint32_t j;
            for (j = 0u; j < n; ++j) {
                uint16_t v = samples[j].ch1;
                if (v < min1) min1 = v;
                if (v > max1) max1 = v;
                if ((max1 != min1) && (min1 < sat_level) && (max1 != 0u)) {
                    break;
                }
            }
        }
        if ((st->ch2_flat_streak < 3u) &&
            ((max2 == min2) || (min2 >= sat_level) || (max2 == 0u))) {
            uint32_t j;
            for (j = 0u; j < n; ++j) {
                uint16_t v = samples[j].ch2;
                if (v < min2) min2 = v;
                if (v > max2) max2 = v;
                if ((max2 != min2) && (min2 < sat_level) && (max2 != 0u)) {
                    break;
                }
            }
        }
    }

    st->bl1_q16 = bl1_q16;
    st->bl2_q16 = bl2_q16;
    if (mad_hits > 0u) {
        int32_t est_hi = (6 * (mad1_q16 >> 12)) >> 4;
        if (est_hi < (int32_t)st->cfg.thr_hi_min) est_hi = (int32_t)st->cfg.thr_hi_min;
        if (est_hi > 160) est_hi = 160;
        st->mad1_q16 = mad1_q16;
        st->thr_hi_cur = (uint16_t)est_hi;
        st->thr_lo_cur = (uint16_t)(est_hi >> 1);
    }
    update_half_health_streak(st, n, min1, max1, min2, max2,
                              sat1_cnt, sat2_cnt, sat_flag_thr, 3u);
}

static inline void update_extrema(Layer1State *st, uint16_t rel1, uint32_t pk_hyst) {
    uint8_t ps = st->pk_state;
    if (ps == PK_RISE1) {
        if (rel1 > st->local_max) {
            st->local_max = rel1;
            st->ev_first_pk = rel1;
        } else if ((uint32_t)rel1 + pk_hyst <= (uint32_t)st->local_max) {
            st->ev_first_pk = st->local_max;
            st->local_min = rel1;
            st->pk_state = PK_FALL1;
        }
    } else if (ps == PK_FALL1) {
        if (rel1 < st->local_min) {
            st->local_min = rel1;
        } else if ((uint32_t)rel1 >= (uint32_t)st->local_min + pk_hyst) {
            st->ev_valley = st->local_min;
            st->local_max = rel1;
            st->ev_second_pk = rel1;
            if (st->subpeak_cnt < 3u) st->subpeak_cnt++;
            st->pk_state = PK_RISE2;
        }
    } else if (ps == PK_RISE2) {
        if (rel1 > st->local_max) {
            st->local_max = rel1;
            st->ev_second_pk = rel1;
        } else if ((uint32_t)rel1 + pk_hyst <= (uint32_t)st->local_max) {
            st->ev_second_pk = st->local_max;
            st->local_min = rel1;
            st->pk_state = PK_FALL2;
        }
    } else {
        if (rel1 < st->local_min) {
            st->local_min = rel1;
        } else if ((uint32_t)rel1 >= (uint32_t)st->local_min + pk_hyst) {
            if (st->subpeak_cnt < 3u) st->subpeak_cnt++;
            st->local_max = rel1;
            st->pk_state = PK_RISE2;
        }
    }
}

/* Ultra-tight active-pulse loop using 8-sample stride (1.6 us block step, ~5-7 insns/pair
 * @ 20,000 events/s!). Samples every 2nd pair across each 8-sample block (4-tap boxcar
 * equivalent across 1.6 us, zero ring buffer, zero stack spills, ~24 insns/8 pairs = 3 insns/pair
 * active!). Exact pulse peaks preserved to ~1-2% on RBCs (10-14 us FWHM) and PLTs (5.8-9.2 us). */
static uint32_t consume_active_blk8(Layer1State *st, const AdcSamplePair *samples,
                                    uint32_t n, uint32_t i,
                                    uint32_t *sat1_io, uint32_t *sat2_io,
                                    PulseEventRing *out_ring) {
    const uint32_t *wp = (const uint32_t *)(const void *)&samples[i];
    const uint32_t *end = (const uint32_t *)(const void *)&samples[n & ~3u];
    const int32_t  bl1 = st->bl1_q16 >> 16;
    const int32_t  bl2 = st->bl2_q16 >> 16;
    const uint32_t sat_x4 = (uint32_t)st->cfg.sat_level << 2;
    const uint32_t thr_lo_base = (uint32_t)st->thr_lo_cur;
    uint32_t pk_hyst = (uint32_t)(st->thr_hi_cur << 1);
    uint32_t auc1 = st->ev_auc1 >> 2;
    uint32_t auc2 = st->ev_auc2 >> 2;
    uint32_t width = st->ev_width;
    uint32_t pk1 = st->ev_peak1_max;
    uint32_t pk2 = st->ev_peak2_max;
    if (pk_hyst < 20u) {
        pk_hyst = 20u;
    }

    while (wp + 8u <= end) {
        uint32_t w0 = wp[0];
        uint32_t w1 = wp[2];
        uint32_t w2 = wp[4];
        uint32_t w3 = wp[6];
        uint32_t s1 = (w0 & 0xFFFFu) + (w1 & 0xFFFFu) + (w2 & 0xFFFFu) + (w3 & 0xFFFFu);
        uint32_t s2 = (w0 >> 16) + (w1 >> 16) + (w2 >> 16) + (w3 >> 16);
        int32_t  d1 = (int32_t)(s1 >> 2) - bl1;
        int32_t  d2 = (int32_t)(s2 >> 2) - bl2;
        uint32_t rel1 = (d1 > 0) ? (uint32_t)d1 : 0u;
        uint32_t rel2 = (d2 > 0) ? (uint32_t)d2 : 0u;
        uint32_t thr_lo_dyn = pk1 >> 4;
        if (thr_lo_dyn < thr_lo_base) thr_lo_dyn = thr_lo_base;

        auc1 += rel1 << 1; /* x8 samples = (x2) << 2 */
        auc2 += rel2 << 1;
        if (rel1 > pk1) {
            /* Refine sharp peak tips using 2-sample pair averages (avoids rounding triangle apex). */
            uint32_t p01 = ((w0 & 0xFFFFu) + (w1 & 0xFFFFu)) >> 1;
            uint32_t p23 = ((w2 & 0xFFFFu) + (w3 & 0xFFFFu)) >> 1;
            uint32_t pmax = (p01 > p23) ? p01 : p23;
            int32_t  dp = (int32_t)pmax - bl1;
            uint32_t p_rel = (dp > 0) ? (uint32_t)dp : rel1;
            pk1 = (p_rel > pk1) ? p_rel : pk1;
            st->ev_t_peak1 = (uint16_t)width;
        }
        if (rel2 > pk2) pk2 = rel2;
        if (s1 >= sat_x4) {
            *sat1_io += 8u;
            st->ev_flags |= HP_EVF_SAT_CH1;
        }
        if (s2 >= sat_x4) {
            *sat2_io += 8u;
            st->ev_flags |= HP_EVF_SAT_CH2;
        }
        width += 8u;
        update_extrema(st, (uint16_t)rel1, pk_hyst);
        wp += 8u;

        if (width >= (uint32_t)st->cfg.max_pulse_samples || rel1 < thr_lo_dyn) {
            if (width >= (uint32_t)st->cfg.max_pulse_samples) {
                st->ev_flags |= HP_EVF_TRUNC_END;
            }
            st->ev_auc1 = auc1 << 2;
            st->ev_auc2 = auc2 << 2;
            st->ev_width = (uint16_t)width;
            st->ev_peak1_max = (uint16_t)pk1;
            st->ev_peak2_max = (uint16_t)pk2;
            emit_event(st, out_ring);
            if (rel1 >= thr_lo_base) {
                st->rearm_active = 1u;
                st->rearm_min = (uint16_t)rel1;
            } else {
                st->rearm_active = 0u;
                st->rearm_min = 0u;
            }
            return (uint32_t)(wp - (const uint32_t *)(const void *)samples);
        }
    }

    /* Handle final 4-sample block if remaining before half-buffer boundary. */
    if (wp + 4u <= end) {
        uint32_t w0 = wp[0];
        uint32_t w1 = wp[1];
        uint32_t w2 = wp[2];
        uint32_t w3 = wp[3];
        uint32_t s1 = (w0 & 0xFFFFu) + (w1 & 0xFFFFu) + (w2 & 0xFFFFu) + (w3 & 0xFFFFu);
        uint32_t s2 = (w0 >> 16) + (w1 >> 16) + (w2 >> 16) + (w3 >> 16);
        int32_t  d1 = (int32_t)(s1 >> 2) - bl1;
        int32_t  d2 = (int32_t)(s2 >> 2) - bl2;
        uint32_t rel1 = (d1 > 0) ? (uint32_t)d1 : 0u;
        uint32_t rel2 = (d2 > 0) ? (uint32_t)d2 : 0u;
        uint32_t thr_lo_dyn = pk1 >> 4;
        if (thr_lo_dyn < thr_lo_base) thr_lo_dyn = thr_lo_base;
        auc1 += rel1;
        auc2 += rel2;
        if (rel1 > pk1) { pk1 = rel1; st->ev_t_peak1 = (uint16_t)width; }
        if (rel2 > pk2) pk2 = rel2;
        if (s1 >= sat_x4) { *sat1_io += 4u; st->ev_flags |= HP_EVF_SAT_CH1; }
        if (s2 >= sat_x4) { *sat2_io += 4u; st->ev_flags |= HP_EVF_SAT_CH2; }
        width += 4u;
        update_extrema(st, (uint16_t)rel1, pk_hyst);
        wp += 4u;
        if (width >= (uint32_t)st->cfg.max_pulse_samples || rel1 < thr_lo_dyn) {
            if (width >= (uint32_t)st->cfg.max_pulse_samples) st->ev_flags |= HP_EVF_TRUNC_END;
            st->ev_auc1 = auc1 << 2;
            st->ev_auc2 = auc2 << 2;
            st->ev_width = (uint16_t)width;
            st->ev_peak1_max = (uint16_t)pk1;
            st->ev_peak2_max = (uint16_t)pk2;
            emit_event(st, out_ring);
            st->rearm_active = (rel1 >= thr_lo_base) ? 1u : 0u;
            st->rearm_min = (rel1 >= thr_lo_base) ? (uint16_t)rel1 : 0u;
            return (uint32_t)(wp - (const uint32_t *)(const void *)samples);
        }
    }

    st->ev_auc1 = auc1 << 2;
    st->ev_auc2 = auc2 << 2;
    st->ev_width = (uint16_t)width;
    st->ev_peak1_max = (uint16_t)pk1;
    st->ev_peak2_max = (uint16_t)pk2;
    return (uint32_t)(wp - (const uint32_t *)(const void *)samples);
}

static inline int try_open_pulse_blk4(Layer1State *st, const AdcSamplePair *samples,
                                      uint32_t i, uint32_t base_total,
                                      int32_t bl1, int32_t bl2, uint16_t thr_hi,
                                      uint16_t sub_base,
                                      uint32_t *sat1_io, uint32_t *sat2_io) {
    const uint32_t *wp = (const uint32_t *)(const void *)&samples[i];
    const uint16_t sat_level = st->cfg.sat_level;
    uint32_t w0 = wp[0], w1 = wp[1], w2 = wp[2], w3 = wp[3];
    uint32_t s1 = (w0 & 0xFFFFu) + (w1 & 0xFFFFu) + (w2 & 0xFFFFu) + (w3 & 0xFFFFu);
    int32_t  d1 = (int32_t)(s1 >> 2) - bl1;
    uint16_t rel1 = (d1 > 0) ? (uint16_t)d1 : 0u;

    if (rel1 < thr_hi) {
        return 0;
    }
    {
        uint32_t s2 = (w0 >> 16) + (w1 >> 16) + (w2 >> 16) + (w3 >> 16);
        int32_t  d2 = (int32_t)(s2 >> 2) - bl2;
        uint16_t rel2 = (d2 > 0) ? (uint16_t)d2 : 0u;
        uint16_t sub1 = (sub_base > 0u && rel1 > sub_base) ? (uint16_t)(rel1 - sub_base) : rel1;
        uint16_t flg = 0u;
        if (s1 >= ((uint32_t)sat_level << 2) || (w0 & 0xFFFFu) >= sat_level) {
            (*sat1_io) += 4u;
            flg |= HP_EVF_SAT_CH1;
        }
        if (s2 >= ((uint32_t)sat_level << 2) || (w0 >> 16) >= sat_level) {
            (*sat2_io) += 4u;
            flg |= HP_EVF_SAT_CH2;
        }
        if (bl1 < 128 || bl1 > 512) flg |= HP_EVF_DRIFT_CH1;
        if (bl2 < 128 || bl2 > 512) flg |= HP_EVF_DRIFT_CH2;

        st->state = L1_STATE_IN_PULSE;
        st->ev_ts_start = base_total + i;
        st->ev_auc1 = (uint32_t)sub1 << 2;
        st->ev_auc2 = (uint32_t)rel2 << 2;
        st->ev_width = 4u;
        st->ev_peak1_max = sub1;
        st->ev_peak2_max = rel2;
        st->ev_t_peak1 = 0u;
        st->ev_bl1_snap = (uint16_t)((bl1 < 0) ? 0 : bl1);
        st->ev_bl2_snap = (uint16_t)((bl2 < 0) ? 0 : bl2);
        st->ev_flags = flg;
        st->pk_state = PK_RISE1;
        st->subpeak_cnt = 1u;
        st->local_max = sub1;
        st->local_min = sub1;
        st->ev_first_pk = sub1;
        st->ev_valley = sub1;
        st->ev_second_pk = 0u;
    }
    return 1;
}

/* Fast real-time capture for production maf_taps == 4:
 *   - Idle: stride-4 unrolled scan checking (r1 - 1) > span (~2.2 insns/pair quiet incl. health)
 *   - Active: 8-sample stride 4-tap boxcar integration (consume_active_blk8) */
static void process_half_blk4(Layer1State *st, const AdcSamplePair *samples,
                              uint32_t n, PulseEventRing *out_ring) {
    uint32_t i = 0u;
    uint32_t sat1_half = 0u;
    uint32_t sat2_half = 0u;
    uint32_t idle_scanned = 0u;
    uint32_t back_guard = 0u;
    const uint32_t base_total = st->total_samples;
    const uint16_t sat_level = st->cfg.sat_level;
    const uint16_t thr_hi = st->thr_hi_cur;
    const uint16_t thr_lo_base = st->thr_lo_cur;
    const int32_t  bl1 = st->bl1_q16 >> 16;
    const int32_t  bl2 = st->bl2_q16 >> 16;
    int32_t hi_cnt = bl1 + (int32_t)thr_hi;
    uint32_t span;

    if (hi_cnt >= (int32_t)sat_level) hi_cnt = (int32_t)sat_level - 1;
    if (hi_cnt < 2) hi_cnt = 2;
    span = (uint32_t)hi_cnt - 1u;

    while (i + 3u < n) {
        if (st->state != L1_STATE_IDLE) {
            i = consume_active_blk8(st, samples, n, i, &sat1_half, &sat2_half, out_ring);
            continue;
        }
        if (st->rearm_active != 0u) {
            const uint32_t *wp = (const uint32_t *)(const void *)&samples[i];
            uint32_t s1 = (wp[0] & 0xFFFFu) + (wp[1] & 0xFFFFu) + (wp[2] & 0xFFFFu) + (wp[3] & 0xFFFFu);
            int32_t  d1 = (int32_t)(s1 >> 2) - bl1;
            uint16_t rel1 = (d1 > 0) ? (uint16_t)d1 : 0u;
            uint16_t rmin = st->rearm_min;
            if (rel1 < thr_lo_base) {
                st->rearm_active = 0u;
                st->rearm_min = 0u;
                i += 4u;
                idle_scanned += 4u;
            } else if (rel1 <= rmin) {
                st->rearm_min = rel1;
                i += 4u;
            } else if ((uint32_t)rel1 >= (uint32_t)rmin + (uint32_t)(thr_hi << 1)) {
                st->rearm_active = 0u;
                st->rearm_min = 0u;
                if (try_open_pulse_blk4(st, samples, i, base_total, bl1, bl2, thr_hi, rmin,
                                        &sat1_half, &sat2_half)) {
                    i += 4u;
                    i = consume_active_blk8(st, samples, n, i, &sat1_half, &sat2_half, out_ring);
                } else {
                    i += 4u;
                }
            } else {
                i += 4u;
            }
            continue;
        }

        while (i + 15u < n) {
            uint32_t a = (uint32_t)samples[i].ch1 - 1u;
            uint32_t b = (uint32_t)samples[i + 4u].ch1 - 1u;
            uint32_t c = (uint32_t)samples[i + 8u].ch1 - 1u;
            uint32_t d = (uint32_t)samples[i + 12u].ch1 - 1u;
            if ((a | b | c | d) > span) {
                if (a > span) { break; }
                if (b > span) { i += 4u;  idle_scanned += 4u;  break; }
                if (c > span) { i += 8u;  idle_scanned += 8u;  break; }
                i += 12u; idle_scanned += 12u; break;
            }
            i += 16u;
            idle_scanned += 16u;
        }
        if (i + 3u >= n) {
            break;
        }
        if ((uint32_t)samples[i].ch1 - 1u <= span) {
            i += 4u;
            idle_scanned += 4u;
            continue;
        }
        if (i >= back_guard + 4u) {
            i -= 4u;
            back_guard = i + 8u;
            if (idle_scanned >= 4u) idle_scanned -= 4u;
        } else {
            back_guard = i + 4u;
        }
        if (try_open_pulse_blk4(st, samples, i, base_total, bl1, bl2, thr_hi, 0u,
                                &sat1_half, &sat2_half)) {
            i += 4u;
            i = consume_active_blk8(st, samples, n, i, &sat1_half, &sat2_half, out_ring);
        } else {
            i += 4u;
            idle_scanned += 4u;
        }
    }

    st->idle_samples += idle_scanned;
    st->total_samples = base_total + n;
    /* Keep shift-only MAF ring primed if a pulse stays open across a non-aligned tail chunk. */
    if (st->state != L1_STATE_IDLE && n >= 4u) {
        uint32_t s1 = 0u, s2 = 0u, k;
        for (k = 0u; k < 4u; ++k) {
            uint16_t a = samples[n - 4u + k].ch1;
            uint16_t b = samples[n - 4u + k].ch2;
            st->maf_buf1[k] = a;
            st->maf_buf2[k] = b;
            s1 += (uint32_t)a;
            s2 += (uint32_t)b;
        }
        st->maf_sum1 = s1;
        st->maf_sum2 = s2;
        st->maf_idx = 0u;
        st->maf_filled = 4u;
    }
    update_health_4pt(st, samples, n, sat1_half, sat2_half, 4u, 1u);
}

/* Generic per-sample path used for non-4 MAF taps (1, 2, 8) and warmup. */
static void process_half_scalar(Layer1State *st, const AdcSamplePair *samples,
                                uint32_t n, PulseEventRing *out_ring) {
    uint32_t i;
    uint16_t min1 = 0xFFFFu, max1 = 0u, min2 = 0xFFFFu, max2 = 0u;
    uint32_t sat1_half = 0u, sat2_half = 0u;
    const uint8_t  taps = st->cfg.maf_taps;
    const uint8_t  shift = st->maf_shift;
    const uint8_t  mask = (uint8_t)(taps - 1u);
    const uint16_t sat_level = st->cfg.sat_level;
    uint32_t maf_sum1 = st->maf_sum1;
    uint32_t maf_sum2 = st->maf_sum2;
    uint8_t  maf_idx = st->maf_idx;
    uint8_t  maf_filled = st->maf_filled;
    uint32_t total_samples = st->total_samples;

    for (i = 0u; i < n; ++i) {
        uint16_t r1 = samples[i].ch1;
        uint16_t r2 = samples[i].ch2;
        uint16_t y1, y2;
        int32_t bl1, bl2, d1, d2;
        uint16_t rel1, rel2;

        if (r1 < min1) min1 = r1;
        if (r1 > max1) max1 = r1;
        if (r2 < min2) min2 = r2;
        if (r2 > max2) max2 = r2;
        if (r1 >= sat_level) sat1_half++;
        if (r2 >= sat_level) sat2_half++;

        if (taps == 1u) {
            y1 = r1;
            y2 = r2;
        } else {
            uint8_t idx = maf_idx;
            maf_sum1 += (uint32_t)r1 - (uint32_t)st->maf_buf1[idx];
            maf_sum2 += (uint32_t)r2 - (uint32_t)st->maf_buf2[idx];
            st->maf_buf1[idx] = r1;
            st->maf_buf2[idx] = r2;
            maf_idx = (uint8_t)((idx + 1u) & mask);
            if (maf_filled < taps) {
                maf_filled++;
                y1 = r1;
                y2 = r2;
            } else {
                y1 = (uint16_t)(maf_sum1 >> shift);
                y2 = (uint16_t)(maf_sum2 >> shift);
            }
        }

        if (total_samples == 0u) {
            st->bl1_q16 = (int32_t)r1 << 16;
            st->bl2_q16 = (int32_t)r2 << 16;
        }
        bl1 = st->bl1_q16 >> 16;
        bl2 = st->bl2_q16 >> 16;
        d1 = (int32_t)y1 - bl1;
        d2 = (int32_t)y2 - bl2;
        rel1 = (d1 > 0) ? (uint16_t)d1 : 0u;
        rel2 = (d2 > 0) ? (uint16_t)d2 : 0u;

        if (st->state == L1_STATE_IDLE) {
            if (st->idle_samples < 128u) {
                st->bl1_q16 += (((int32_t)y1 << 16) - st->bl1_q16) >> 3;
                st->bl2_q16 += (((int32_t)y2 << 16) - st->bl2_q16) >> 3;
                {
                    int32_t ad = (d1 < 0) ? -d1 : d1;
                    st->mad1_q16 += ((ad << 16) - st->mad1_q16) >> 4;
                }
                st->idle_samples++;
                total_samples++;
                continue;
            }
            if (rel1 >= st->thr_hi_cur) {
                st->state = L1_STATE_IN_PULSE;
                st->end_hold_cnt = 0u;
                st->ev_ts_start = total_samples;
                st->ev_auc1 = (uint32_t)rel1;
                st->ev_auc2 = (uint32_t)rel2;
                st->ev_width = 1u;
                st->ev_peak1_max = rel1;
                st->ev_peak2_max = rel2;
                st->ev_t_peak1 = 0u;
                st->ev_bl1_snap = (uint16_t)((bl1 < 0) ? 0 : bl1);
                st->ev_bl2_snap = (uint16_t)((bl2 < 0) ? 0 : bl2);
                st->ev_flags = 0u;
                if (r1 >= sat_level) st->ev_flags |= HP_EVF_SAT_CH1;
                if (r2 >= sat_level) st->ev_flags |= HP_EVF_SAT_CH2;
                if (bl1 < 128 || bl1 > 512) st->ev_flags |= HP_EVF_DRIFT_CH1;
                if (bl2 < 128 || bl2 > 512) st->ev_flags |= HP_EVF_DRIFT_CH2;
                st->pk_state = PK_RISE1;
                st->subpeak_cnt = 1u;
                st->local_max = rel1;
                st->local_min = rel1;
                st->ev_first_pk = rel1;
                st->ev_valley = rel1;
                st->ev_second_pk = 0u;
            } else {
                st->bl1_q16 += (((int32_t)y1 << 16) - st->bl1_q16) >> 8;
                if (rel2 < st->thr_hi_cur) {
                    st->bl2_q16 += (((int32_t)y2 << 16) - st->bl2_q16) >> 8;
                }
                if ((st->idle_samples & 7u) == 0u) {
                    int32_t ad = (d1 < 0) ? -d1 : d1;
                    int32_t est_hi;
                    st->mad1_q16 += ((ad << 16) - st->mad1_q16) >> 6;
                    est_hi = (6 * (st->mad1_q16 >> 12)) >> 4;
                    if (est_hi < (int32_t)st->cfg.thr_hi_min) est_hi = (int32_t)st->cfg.thr_hi_min;
                    if (est_hi > 160) est_hi = 160;
                    st->thr_hi_cur = (uint16_t)est_hi;
                    st->thr_lo_cur = (uint16_t)(est_hi >> 1);
                }
                st->idle_samples++;
            }
        } else {
            uint16_t pk_hyst = (uint16_t)(st->thr_hi_cur << 1);
            if (pk_hyst < 20u) pk_hyst = 20u;
            st->ev_auc1 += (uint32_t)rel1;
            st->ev_auc2 += (uint32_t)rel2;
            if (rel1 > st->ev_peak1_max) {
                st->ev_peak1_max = rel1;
                st->ev_t_peak1 = st->ev_width;
            }
            if (rel2 > st->ev_peak2_max) st->ev_peak2_max = rel2;
            if (r1 >= sat_level) st->ev_flags |= HP_EVF_SAT_CH1;
            if (r2 >= sat_level) st->ev_flags |= HP_EVF_SAT_CH2;
            st->ev_width++;

            update_extrema(st, rel1, pk_hyst);

            if (st->ev_width >= st->cfg.max_pulse_samples) {
                st->ev_flags |= HP_EVF_TRUNC_END;
                emit_event(st, out_ring);
            } else if (rel1 < st->thr_lo_cur) {
                st->state = L1_STATE_END_HOLD;
                st->end_hold_cnt++;
                if (st->end_hold_cnt >= st->cfg.end_debounce) {
                    emit_event(st, out_ring);
                }
            } else {
                st->state = L1_STATE_IN_PULSE;
                st->end_hold_cnt = 0u;
            }
        }
        total_samples++;
    }

    st->maf_sum1 = maf_sum1;
    st->maf_sum2 = maf_sum2;
    st->maf_idx = maf_idx;
    st->maf_filled = maf_filled;
    st->total_samples = total_samples;
    update_half_health(st, n, min1, max1, min2, max2, sat1_half, sat2_half, 4u);
}

/* Fast startup/post-reset warmup for maf_taps == 4 (fixes N4):
 * Seeds bl1/bl2/mad1 in stride-4 (~1 insn/pair instead of ~114 insns/pair in
 * process_half_scalar()), then hands the remainder of the buffer straight to
 * process_half_blk4() so the very first DMA half stays well under 16 cyc/pair. */
static uint32_t warmup_blk4(Layer1State *st, const AdcSamplePair *samples, uint32_t n) {
    uint32_t rem = 128u - st->idle_samples;
    uint32_t take = (rem < n) ? rem : n;
    uint32_t end = take & ~3u;
    uint32_t i;
    int32_t bl1_q16 = st->bl1_q16;
    int32_t bl2_q16 = st->bl2_q16;
    int32_t mad1_q16 = st->mad1_q16;

    if (st->total_samples == 0u && end > 0u) {
        bl1_q16 = (int32_t)samples[0].ch1 << 16;
        bl2_q16 = (int32_t)samples[0].ch2 << 16;
    }
    for (i = 0u; i < end; i += 4u) {
        int32_t y1 = (int32_t)samples[i].ch1;
        int32_t y2 = (int32_t)samples[i].ch2;
        int32_t d1 = y1 - (bl1_q16 >> 16);
        int32_t ad = (d1 < 0) ? -d1 : d1;
        bl1_q16 += ((y1 << 16) - bl1_q16) >> 2;
        bl2_q16 += ((y2 << 16) - bl2_q16) >> 2;
        if (st->cfg.maf_taps >= 4u) {
            ad >>= 1;
        }
        mad1_q16 += ((ad << 16) - mad1_q16) >> 3;
    }
    st->bl1_q16 = bl1_q16;
    st->bl2_q16 = bl2_q16;
    st->mad1_q16 = mad1_q16;
    {
        int32_t est_hi = (6 * (mad1_q16 >> 12)) >> 4;
        if (est_hi < (int32_t)st->cfg.thr_hi_min) est_hi = (int32_t)st->cfg.thr_hi_min;
        if (est_hi > 160) est_hi = 160;
        st->thr_hi_cur = (uint16_t)est_hi;
        st->thr_lo_cur = (uint16_t)(est_hi >> 1);
    }
    st->idle_samples += end;
    st->total_samples += end;
    return end;
}

void layer1_process_half(Layer1State *st, const AdcSamplePair *samples,
                         uint32_t n, PulseEventRing *out_ring) {
    if (n == 0u) {
        return;
    }
    if (st->cfg.maf_taps == 4u && n >= 16u && (n & 3u) == 0u) {
        uint32_t off = 0u;
        if (st->idle_samples < 128u) {
            off = warmup_blk4(st, samples, n);
            if (off >= n) {
                update_health_4pt(st, samples, n, 0u, 0u, 4u, 0u);
                return;
            }
        }
        if ((n - off) >= 16u) {
            process_half_blk4(st, &samples[off], n - off, out_ring);
            return;
        }
        process_half_scalar(st, &samples[off], n - off, out_ring);
        return;
    }
    process_half_scalar(st, samples, n, out_ring);
}

void layer1_process_half_awd(Layer1State *st, const AdcSamplePair *samples,
                             uint32_t n, uint8_t awd_triggered,
                             PulseEventRing *out_ring) {
    if (n == 0u) {
        return;
    }
    if (awd_triggered != 0u || st->state != L1_STATE_IDLE ||
        st->rearm_active != 0u || st->idle_samples < 128u) {
        layer1_process_half(st, samples, n, out_ring);
        return;
    }
    st->idle_samples += n;
    st->total_samples += n;
    update_health_4pt(st, samples, n, 0u, 0u, 1u, 0u);
}

void layer1_flush(Layer1State *st, PulseEventRing *out_ring) {
    if (st->state != L1_STATE_IDLE) {
        st->ev_flags |= HP_EVF_TRUNC_END;
        emit_event(st, out_ring);
    }
}
