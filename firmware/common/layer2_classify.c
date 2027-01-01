#include "layer2_classify.h"
#include "model_params.h"

/* Layer 2 refinement constants (pure Q16.16, matched bit-for-bit in C++ model). */
#define HP_THR_OFFAXIS_MAX_DIP_Q16      ((q16_16_t)42598)    /* 0.65: deeper valleys are separate Poisson doublets */
#define HP_THR_OFFAXIS_MAX_WIDTH_Q16    ((q16_16_t)3670016)  /* 56.0 us upper width bound for true M-shape */
#define HP_THR_OFFAXIS_MAX_WEFF_Q16     ((q16_16_t)1736704)  /* 26.5 us upper W_eff bound for true M-shape */
#define HP_THR_COINC_CLOG_EMA_Q16       ((q16_16_t)1114112)  /* 17.0 us: above this, stream is clogged */
#define HP_THR_COINC_ADAPT_LO_Q16       ((q16_16_t)996147)   /* 15.2 us floor for unclogged adaptive W_eff thr */
#define HP_THR_COINC_ADAPT_DELTA_Q16    ((q16_16_t)163840)   /* +2.5 us above unclogged W_eff EMA */
#define HP_THR_COINC_ADAPT_HI_DELTA_Q16 ((q16_16_t)327680)   /* +5.0 us above clogged W_eff EMA */
#define HP_THR_COINC_FLAT_VOL_Q16       ((q16_16_t)7864320)  /* 120.0 fL */
#define HP_THR_COINC_FLAT_FF_Q16        ((q16_16_t)28180)    /* 0.43 flat-top form factor */
#define HP_THR_COINC_MIN_FF_Q16         ((q16_16_t)19661)    /* 0.30: below this, heavy-tail Lorentzian wing */
#define HP_CLOG_WIN_SAMPLES             50000u               /* 10 ms @ 5 MSPS */
#define HP_SAT_CONC_RATE_CEIL_HZ        12000u
#define HP_FAULT_FLAG_MASK              (HP_FLG_CH1_FAULT | HP_FLG_CH2_FAULT | \
                                         HP_FLG_BASELINE_DRIFT_CH1 | HP_FLG_BASELINE_DRIFT_CH2 | \
                                         HP_FLG_ADC_SAT_CH1 | HP_FLG_ADC_SAT_CH2 | \
                                         HP_FLG_L1_OVERRUN | HP_FLG_L2_DROP | \
                                         HP_FLG_L3_DROP | HP_FLG_AUTO_GAIN_REDUCE)

/* Exact Q16.16 reciprocal for Poisson LUT indexing: round((127 * 65536 / 23593) * 65536).
 * Eliminates 64-bit division completely in layer2_poisson_lut_q16(). */
#define HP_POISSON_IDX_SCALE_Q16        23119438ull

static uint8_t q16_to_q8_unit(q16_16_t x) {
    int32_t v;
    if (x <= 0) {
        return 0u;
    }
    v = x >> 8;
    if (v > 255) {
        return 255u;
    }
    return (uint8_t)v;
}

static uint16_t q16_to_q8_u16(q16_16_t x) {
    int32_t v;
    if (x <= 0) {
        return 0u;
    }
    v = x >> 8;
    if (v > 65535) {
        return 65535u;
    }
    return (uint16_t)v;
}

static uint8_t conf_from_margin(q16_16_t abs_margin_q16) {
    uint32_t idx;
    if (abs_margin_q16 <= 0) {
        return HP_CONF_LUT[0];
    }
    if (abs_margin_q16 >= HP_OVL_MAX_MARGIN_Q16) {
        return HP_CONF_LUT[HP_CONF_LUT_SIZE - 1u];
    }
    idx = (uint32_t)abs_margin_q16 / (uint32_t)(HP_OVL_MAX_MARGIN_Q16 / HP_CONF_LUT_SIZE);
    if (idx >= HP_CONF_LUT_SIZE) {
        idx = HP_CONF_LUT_SIZE - 1u;
    }
    return HP_CONF_LUT[idx];
}

/* Map a raw Q16.16 decision margin scaled by (margin / scale) * 6.0 onto HP_CONF_LUT.
 * Gives margin-calibrated confidence across ALL gates, not just the 16-36 fL overlap zone. */
static q16_16_t norm_margin_q16(q16_16_t raw_margin_q16, q16_16_t scale_q16) {
    q16_16_t r;
    if (raw_margin_q16 <= 0 || scale_q16 <= 0) {
        return 0;
    }
    r = q16_div_sat(raw_margin_q16, scale_q16);
    if (r > q16_from_int(1)) {
        r = q16_from_int(1);
    }
    return q16_mul_sat(r, HP_OVL_MAX_MARGIN_Q16);
}

static q16_16_t q16_min(q16_16_t a, q16_16_t b) {
    return (a < b) ? a : b;
}

static q16_16_t q16_max(q16_16_t a, q16_16_t b) {
    return (a > b) ? a : b;
}

q16_16_t layer2_poisson_lut_q16(q16_16_t x_q16) {
    uint64_t pos_q16;
    uint32_t idx;
    uint32_t frac;
    q16_16_t y0;
    q16_16_t y1;
    if (x_q16 <= 0) {
        return 0;
    }
    if (x_q16 >= HP_THR_POISSON_X_MAX_Q16) {
        return HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u];
    }
    pos_q16 = ((uint64_t)(uint32_t)x_q16 * HP_POISSON_IDX_SCALE_Q16) >> Q16_SHIFT;
    idx = (uint32_t)(pos_q16 >> Q16_SHIFT);
    frac = (uint32_t)(pos_q16 & 0xFFFFu);
    if (idx >= (HP_POISSON_LUT_SIZE - 1u)) {
        return HP_POISSON_LUT[HP_POISSON_LUT_SIZE - 1u];
    }
    y0 = HP_POISSON_LUT[idx];
    y1 = HP_POISSON_LUT[idx + 1u];
    return q16_add_sat(y0, (q16_16_t)(((int64_t)(y1 - y0) * (int64_t)frac) >> Q16_SHIFT));
}

static void zero_snapshot(StatsSnapshot *s) {
    uint32_t *p = (uint32_t *)s;
    uint32_t words = (uint32_t)(sizeof(StatsSnapshot) / sizeof(uint32_t));
    uint32_t i;
    for (i = 0u; i < words; ++i) {
        p[i] = 0u;
    }
}

void layer2_init(Layer2State *st, uint8_t baseline_mode) {
    uint32_t i;
    st->baseline_mode = baseline_mode;
    st->calibrated = 0u;
    st->ch2_fault_latched = 0u;
    st->reserved = 0u;
    st->inv_gain_fl_per_cnt_q16 = HP_INV_GAIN_FL_PER_CNT_Q16;
    st->log_digest = HP_FNV1A_INIT;
    for (i = 0u; i < HP_RBC_HIST_BINS; ++i) st->rbc_hist[i] = 0u;
    for (i = 0u; i < HP_PLT_HIST_BINS; ++i) st->plt_hist[i] = 0u;
    st->rbc_count = 0u;
    st->plt_count = 0u;
    st->coincident_count = 0u;
    st->off_axis_count = 0u;
    st->unknown_count = 0u;
    st->noise_count = 0u;
    st->sat_count = 0u;
    st->bubble_count = 0u;
    st->total_events = 0u;
    st->weff_ema_us_q16 = 0;
    st->weff_ema_samples = 0u;
    st->rbc_like_seen = 0u;
    st->ch2_zero_seen = 0u;
    st->cur_win_idx = 0u;
    st->cur_win_events = 0u;
    st->win_cnt_0 = 0u;
    st->win_cnt_last = 0u;
    st->has_win_0 = 0u;
    st->has_win_last = 0u;
    st->ch2_consec_zero = 0u;
    st->active_flags = 0u;
    st->l2_telem_drop_cnt = 0u;
    st->max_classify_cycles = 0u;
    st->sum_classify_cycles = 0u;
    st->classify_calls = 0u;
    zero_snapshot(&st->snap_buf[0]);
    zero_snapshot(&st->snap_buf[1]);
    st->snap_seq = 0u;
}

void layer2_clear_faults(Layer2State *st) {
    st->ch2_fault_latched = 0u;
    st->ch2_consec_zero = 0u;
    st->rbc_like_seen = 0u;
    st->ch2_zero_seen = 0u;
    st->active_flags &= ~HP_FAULT_FLAG_MASK;
}

void layer2_reset_run(Layer2State *st) {
    uint8_t saved_mode = st->baseline_mode;
    uint8_t saved_cal = st->calibrated;
    q16_16_t saved_gain = st->inv_gain_fl_per_cnt_q16;
    layer2_init(st, saved_mode);
    st->calibrated = saved_cal;
    st->inv_gain_fl_per_cnt_q16 = saved_gain;
    if (saved_cal != 0u) {
        st->active_flags |= HP_FLG_CALIBRATED;
    }
}

int layer2_calibrate_from_bead(Layer2State *st, const PulseEvent *bead_ev,
                               q16_16_t known_vol_fl_q16) {
    if (st == (Layer2State *)0 || bead_ev == (const PulseEvent *)0) {
        return 0;
    }
    if (bead_ev->peak_ch1 < 20u || known_vol_fl_q16 <= 0) {
        return 0;
    }
    if ((bead_ev->flags & (HP_EVF_SAT_CH1 | HP_EVF_TRUNC_START | HP_EVF_TRUNC_END)) != 0u) {
        return 0;
    }
    st->inv_gain_fl_per_cnt_q16 = q16_div_sat(known_vol_fl_q16,
                                              q16_from_int((int32_t)bead_ev->peak_ch1));
    st->calibrated = 1u;
    st->active_flags |= HP_FLG_CALIBRATED;
    return 1;
}

void layer2_set_log_digest(Layer2State *st, uint32_t digest) {
    st->log_digest = digest;
}

static void extract_features(const Layer2State *st, const PulseEvent *ev, PulseFeatures *f) {
    uint32_t p1 = (uint32_t)ev->peak_ch1;
    uint32_t w = (uint32_t)ev->width_samples;
    uint32_t subpeaks = ((uint32_t)ev->flags & HP_EVF_SUBPEAK_MASK) >> HP_EVF_SUBPEAK_SHIFT;

    f->height_fl_q16 = q16_mul_sat(q16_from_int((int32_t)p1), st->inv_gain_fl_per_cnt_q16);
    f->width_us_q16 = q16_mul_sat(q16_from_int((int32_t)w), HP_DT_US_Q16);
    f->auc_norm_q16 = q16_from_int((int32_t)(ev->auc_ch1 >> 6));

    if (p1 > 0u) {
        q16_16_t weff_samples = q16_ratio_u32(ev->auc_ch1, p1);
        f->weff_us_q16 = q16_mul_sat(weff_samples, HP_DT_US_Q16);
    } else {
        f->weff_us_q16 = 0;
    }

    if (p1 > 0u && w > 0u) {
        f->form_factor_q16 = q16_ratio_u32(ev->auc_ch1, p1 * w);
    } else {
        f->form_factor_q16 = 0;
    }

    if (ev->auc_ch1 > 0u) {
        f->scatter_ratio_q16 = q16_ratio_u32(ev->auc_ch2, ev->auc_ch1);
    } else {
        f->scatter_ratio_q16 = 0;
    }

    f->dip_depth_q16 = 0;
    f->peak_sym_q16 = 0;
    if (subpeaks >= 2u && ev->peak1_ch1 > 0u && ev->peak2_ch1 > 0u) {
        uint32_t minp = (ev->peak1_ch1 < ev->peak2_ch1) ? ev->peak1_ch1 : ev->peak2_ch1;
        uint32_t maxp = (ev->peak1_ch1 > ev->peak2_ch1) ? ev->peak1_ch1 : ev->peak2_ch1;
        f->peak_sym_q16 = q16_ratio_u32(minp, maxp);
        if (ev->valley_ch1 < minp) {
            f->dip_depth_q16 = q16_ratio_u32(minp - ev->valley_ch1, minp);
        }
    }
}

static void record_histogram_rbc(Layer2State *st, q16_16_t vol_q16) {
    int32_t bin = q16_to_int_trunc(vol_q16) >> 1; /* 2 fL per bin */
    if (bin < 0) bin = 0;
    if (bin >= (int32_t)HP_RBC_HIST_BINS) bin = (int32_t)(HP_RBC_HIST_BINS - 1u);
    st->rbc_hist[bin]++;
}

static void record_histogram_plt(Layer2State *st, q16_16_t vol_q16) {
    int32_t bin = vol_q16 >> 15; /* 0.5 fL per bin */
    if (bin < 0) bin = 0;
    if (bin >= (int32_t)HP_PLT_HIST_BINS) bin = (int32_t)(HP_PLT_HIST_BINS - 1u);
    st->plt_hist[bin]++;
}

static void push_flagged(Layer2State *st, FlaggedEventRing *ring,
                         const PulseEvent *ev, const ClassifyResult *res) {
    FlaggedEvent fe;
    fe.seq_ts = ev->ts_start;
    fe.height_fl_q16 = res->feat.height_fl_q16;
    fe.auc_norm_q16 = res->feat.auc_norm_q16;
    fe.width_us_q16 = res->feat.width_us_q16;
    fe.scatter_ratio_q8 = q16_to_q8_u16(res->feat.scatter_ratio_q16);
    fe.feature_mask = res->feature_mask;
    fe.class_id = res->class_id;
    fe.confidence_q8 = res->confidence_q8;
    fe.dip_depth_q8 = q16_to_q8_unit(res->feat.dip_depth_q16);
    fe.form_factor_q8 = q16_to_q8_unit(res->feat.form_factor_q16);
    if (!FlaggedEventRing_push(ring, &fe)) {
        st->l2_telem_drop_cnt++;
    }
}

void layer2_classify_event(Layer2State *st, const PulseEvent *ev,
                           uint32_t l1_health_flags,
                           FlaggedEventRing *flagged_ring,
                           ClassifyResult *out_res) {
    PulseFeatures f;
    uint32_t subpeaks = ((uint32_t)ev->flags & HP_EVF_SUBPEAK_MASK) >> HP_EVF_SUBPEAK_SHIFT;
    uint8_t cls = (uint8_t)HP_CLS_UNKNOWN;
    uint8_t conf = HP_CONF_LUT[0];
    uint16_t fmask = 0u;
    int push_flag = 0;

    uint32_t eff_health = l1_health_flags | ((st->ch2_fault_latched != 0u) ? HP_FLG_CH2_FAULT : 0u);
    uint32_t widx = ev->ts_start / HP_CLOG_WIN_SAMPLES;

    extract_features(st, ev, &f);
    st->total_events++;

    /* Track 10 ms event-rate windows for progressive clog rate-drop detection. */
    if (widx == st->cur_win_idx) {
        st->cur_win_events++;
    } else {
        if (st->has_win_0 == 0u) {
            if (st->cur_win_events > 0u) {
                st->win_cnt_0 = st->cur_win_events;
                st->has_win_0 = 1u;
            }
        } else {
            st->win_cnt_last = st->cur_win_events;
            st->has_win_last = 1u;
        }
        if (widx > st->cur_win_idx + 1u && st->has_win_0 != 0u) {
            st->win_cnt_last = 0u;
            st->has_win_last = 1u;
        }
        st->cur_win_idx = widx;
        st->cur_win_events = 1u;
    }

    /* Track Ch2 flatness specifically during Ch1 pulse activity (catches silent scatter channel). */
    if (f.height_fl_q16 >= HP_THR_RBC_LOWER_VOL_Q16 && f.height_fl_q16 < HP_THR_COINC_VOL_Q16) {
        st->rbc_like_seen++;
        if (ev->auc_ch2 < (ev->width_samples * 3u)) {
            st->ch2_zero_seen++;
            if (st->ch2_consec_zero < 65535u) {
                st->ch2_consec_zero++;
            }
        } else {
            st->ch2_consec_zero = 0u;
        }
    }
    if (st->ch2_consec_zero >= 12u ||
        (st->rbc_like_seen >= 16u && st->ch2_zero_seen * 2u >= st->rbc_like_seen)) {
        st->ch2_fault_latched = 1u;
        eff_health |= HP_FLG_CH2_FAULT;
    }

    /* Update Ch1 effective-width EMA on unimodal RBC-sized events for clog tracking. */
    if (subpeaks <= 1u &&
        f.height_fl_q16 >= HP_THR_RBC_LOWER_VOL_Q16 &&
        f.height_fl_q16 < HP_THR_COINC_VOL_Q16 &&
        (ev->flags & HP_EVF_SAT_CH1) == 0u &&
        (((eff_health & HP_FLG_CH2_FAULT) != 0u) ||
         f.scatter_ratio_q16 >= HP_THR_RBC_MIN_SRATIO_Q16)) {
        if (st->weff_ema_samples == 0u) {
            st->weff_ema_us_q16 = f.weff_us_q16;
        } else if (st->weff_ema_samples < 16u) {
            st->weff_ema_us_q16 = q16_add_sat(
                st->weff_ema_us_q16,
                (f.weff_us_q16 - st->weff_ema_us_q16) >> 2);
        } else {
            st->weff_ema_us_q16 = q16_add_sat(
                st->weff_ema_us_q16,
                (f.weff_us_q16 - st->weff_ema_us_q16) >> 4);
        }
        st->weff_ema_samples++;
    }

    /* Never report cell counts when Ch1 itself has failed. */
    if ((eff_health & HP_FLG_CH1_FAULT) != 0u) {
        cls = (uint8_t)HP_CLS_ARTIFACT_SAT;
        conf = conf_from_margin(HP_OVL_MAX_MARGIN_Q16);
        fmask = HP_FEAT_FAULT;
        st->sat_count++;
        push_flag = 1;
        goto done;
    }

    /* Optional classical fixed-threshold baseline mode (for test-bench comparison). */
    if (st->baseline_mode != 0u) {
        if ((ev->flags & HP_EVF_SAT_CH1) != 0u) {
            cls = (uint8_t)HP_CLS_ARTIFACT_SAT;
            conf = conf_from_margin(HP_OVL_MAX_MARGIN_Q16);
            fmask = HP_FEAT_SAT;
            st->sat_count++;
            push_flag = 1;
        } else if (f.height_fl_q16 < HP_THR_NOISE_VOL_Q16) {
            q16_16_t m = norm_margin_q16(HP_THR_NOISE_VOL_Q16 - f.height_fl_q16, q16_from_int(1));
            cls = (uint8_t)HP_CLS_ARTIFACT_NOISE;
            conf = conf_from_margin(m);
            fmask = HP_FEAT_VOL;
            st->noise_count++;
            push_flag = 1;
        } else if (f.height_fl_q16 < q16_from_int(25)) {
            q16_16_t m = norm_margin_q16(q16_from_int(25) - f.height_fl_q16, q16_from_int(10));
            cls = (uint8_t)HP_CLS_PLT;
            conf = conf_from_margin(m);
            fmask = HP_FEAT_VOL;
            st->plt_count++;
            record_histogram_plt(st, f.height_fl_q16);
        } else if (f.height_fl_q16 <= q16_from_int(140)) {
            q16_16_t m = q16_min(
                norm_margin_q16(f.height_fl_q16 - q16_from_int(25), q16_from_int(25)),
                norm_margin_q16(q16_from_int(140) - f.height_fl_q16, q16_from_int(25)));
            cls = (uint8_t)HP_CLS_RBC;
            conf = conf_from_margin(m);
            fmask = HP_FEAT_VOL;
            st->rbc_count++;
            record_histogram_rbc(st, f.height_fl_q16);
        } else {
            q16_16_t m = norm_margin_q16(f.height_fl_q16 - q16_from_int(140), q16_from_int(25));
            cls = (uint8_t)HP_CLS_COINCIDENT;
            conf = conf_from_margin(m);
            fmask = HP_FEAT_VOL;
            st->coincident_count++;
            push_flag = 1;
        }
        goto done;
    }

    /* Gate 0: Bubble (giant Ch1 + mismatched low scatter) or ADC saturation / truncation. */
    if (f.height_fl_q16 >= HP_THR_BUBBLE_VOL_Q16 &&
        f.scatter_ratio_q16 < HP_THR_BUBBLE_SRATIO_Q16 &&
        (eff_health & HP_FLG_CH2_FAULT) == 0u) {
        q16_16_t mv = norm_margin_q16(f.height_fl_q16 - HP_THR_BUBBLE_VOL_Q16, q16_from_int(25));
        q16_16_t ms = norm_margin_q16(HP_THR_BUBBLE_SRATIO_Q16 - f.scatter_ratio_q16, 6554 /* 0.10 */);
        cls = (uint8_t)HP_CLS_BUBBLE;
        conf = conf_from_margin(q16_min(mv, ms));
        fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO |
                           (((ev->flags & HP_EVF_SAT_CH1) != 0u) ? HP_FEAT_SAT : 0u));
        st->bubble_count++;
        st->active_flags |= HP_FLG_BUBBLE;
        push_flag = 1;
    } else if ((ev->flags & HP_EVF_SAT_CH1) != 0u) {
        cls = (uint8_t)HP_CLS_ARTIFACT_SAT;
        conf = conf_from_margin(HP_OVL_MAX_MARGIN_Q16);
        fmask = HP_FEAT_SAT;
        st->sat_count++;
        push_flag = 1;
    } else if ((ev->flags & (HP_EVF_TRUNC_START | HP_EVF_TRUNC_END)) != 0u) {
        q16_16_t m = norm_margin_q16(f.width_us_q16 - q16_from_int(40), q16_from_int(40));
        cls = (uint8_t)HP_CLS_COINCIDENT;
        conf = conf_from_margin(m);
        fmask = (uint16_t)(HP_FEAT_WEFF | HP_FEAT_VOL);
        st->coincident_count++;
        push_flag = 1;
    }
    /* Gate 1: Short/tiny noise glitch. */
    else if (f.height_fl_q16 < HP_THR_NOISE_VOL_Q16 || f.width_us_q16 < HP_THR_MIN_WIDTH_US_Q16) {
        q16_16_t mv = norm_margin_q16(HP_THR_NOISE_VOL_Q16 - f.height_fl_q16, q16_from_int(1));
        q16_16_t mw = norm_margin_q16(HP_THR_MIN_WIDTH_US_Q16 - f.width_us_q16, 52429 /* 0.8 us */);
        cls = (uint8_t)HP_CLS_ARTIFACT_NOISE;
        conf = conf_from_margin(q16_max(mv, mw));
        fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_WEFF);
        st->noise_count++;
        push_flag = 1;
    }
    /* Gate 2: Off-axis (M-shaped) single RBC:
     * Still counts as an RBC in rbc_count (Finding #8), while keeping its distorted
     * volume OUT of rbc_hist so MCV/RDW remain unbiased. */
    else if (subpeaks >= 2u &&
             f.dip_depth_q16 >= HP_THR_OFFAXIS_DIP_Q16 &&
             f.dip_depth_q16 <= HP_THR_OFFAXIS_MAX_DIP_Q16 &&
             f.peak_sym_q16 >= HP_THR_OFFAXIS_SYM_Q16 &&
             f.weff_us_q16 >= HP_THR_OFFAXIS_WEFF_Q16 &&
             f.weff_us_q16 <= HP_THR_OFFAXIS_MAX_WEFF_Q16 &&
             f.width_us_q16 <= HP_THR_OFFAXIS_MAX_WIDTH_Q16 &&
             f.height_fl_q16 < HP_THR_COINC_VOL_Q16) {
        q16_16_t md = q16_min(
            norm_margin_q16(f.dip_depth_q16 - HP_THR_OFFAXIS_DIP_Q16, 13107 /* 0.20 */),
            norm_margin_q16(HP_THR_OFFAXIS_MAX_DIP_Q16 - f.dip_depth_q16, 13107));
        q16_16_t ms = norm_margin_q16(f.peak_sym_q16 - HP_THR_OFFAXIS_SYM_Q16, 13107);
        q16_16_t mv = norm_margin_q16(HP_THR_COINC_VOL_Q16 - f.height_fl_q16, q16_from_int(25));
        cls = (uint8_t)HP_CLS_OFF_AXIS;
        conf = conf_from_margin(q16_min(q16_min(md, ms), mv));
        fmask = (uint16_t)(HP_FEAT_SUBPEAK | HP_FEAT_DIP | HP_FEAT_WEFF);
        st->off_axis_count++;
        st->rbc_count++; /* Off-axis M-shape is still a physical RBC; volume excluded from rbc_hist. */
        push_flag = 1;
    }
    /* Gate 3: Coincident pair (excess volume, asymmetric/deep twin peaks, flat-top, or W_eff outlier vs EMA).
     * Form-factor guard (>= 0.30) avoids falsely calling heavy-tail single Lorentzian cells coincident. */
    else {
        q16_16_t weff_coinc_thr = HP_THR_COINC_WEFF_US_Q16;
        int flat_top_coinc = 0;
        int weff_coinc;
        if (st->weff_ema_samples >= 4u) {
            if (st->weff_ema_us_q16 >= HP_THR_COINC_CLOG_EMA_Q16) {
                q16_16_t adaptive_hi = q16_add_sat(st->weff_ema_us_q16, HP_THR_COINC_ADAPT_HI_DELTA_Q16);
                if (adaptive_hi > weff_coinc_thr) {
                    weff_coinc_thr = adaptive_hi;
                }
            } else {
                q16_16_t adaptive_lo = q16_add_sat(st->weff_ema_us_q16, HP_THR_COINC_ADAPT_DELTA_Q16);
                if (adaptive_lo < HP_THR_COINC_ADAPT_LO_Q16) {
                    adaptive_lo = HP_THR_COINC_ADAPT_LO_Q16;
                }
                if (adaptive_lo < weff_coinc_thr) {
                    weff_coinc_thr = adaptive_lo;
                }
            }
        }
        if (st->weff_ema_us_q16 < HP_THR_COINC_CLOG_EMA_Q16 &&
            f.height_fl_q16 >= HP_THR_COINC_FLAT_VOL_Q16 &&
            f.form_factor_q16 >= HP_THR_COINC_FLAT_FF_Q16) {
            flat_top_coinc = 1;
        }
        weff_coinc = (f.weff_us_q16 >= weff_coinc_thr && f.form_factor_q16 >= HP_THR_COINC_MIN_FF_Q16);
        if (f.height_fl_q16 >= HP_THR_COINC_VOL_Q16 ||
            weff_coinc != 0 ||
            flat_top_coinc != 0 ||
            (subpeaks >= 2u && f.dip_depth_q16 >= 6554 /* 0.10 */)) {
            q16_16_t mv = norm_margin_q16(f.height_fl_q16 - HP_THR_COINC_VOL_Q16, q16_from_int(25));
            q16_16_t mw = weff_coinc ? norm_margin_q16(f.weff_us_q16 - weff_coinc_thr, q16_from_int(3)) : 0;
            q16_16_t md = (subpeaks >= 2u) ? norm_margin_q16(f.dip_depth_q16 - 6554, 13107) : 0;
            q16_16_t mf = flat_top_coinc ? norm_margin_q16(f.form_factor_q16 - HP_THR_COINC_FLAT_FF_Q16, 6554) : 0;
            cls = (uint8_t)HP_CLS_COINCIDENT;
            conf = conf_from_margin(q16_max(q16_max(mv, mw), q16_max(md, mf)));
            fmask = (uint16_t)(HP_FEAT_WEFF |
                               ((f.height_fl_q16 >= HP_THR_COINC_VOL_Q16 || flat_top_coinc != 0) ? HP_FEAT_VOL : 0u) |
                               ((flat_top_coinc != 0) ? HP_FEAT_FF : 0u) |
                               ((subpeaks >= 2u) ? HP_FEAT_SUBPEAK : 0u));
            st->coincident_count++;
            push_flag = 1;
        }
        /* Gate 4: Clear PLT zone (< 16 fL). */
        else if (f.height_fl_q16 < HP_THR_PLT_UPPER_VOL_Q16) {
            q16_16_t mv = q16_min(
                norm_margin_q16(HP_THR_PLT_UPPER_VOL_Q16 - f.height_fl_q16, q16_from_int(6)),
                norm_margin_q16(f.height_fl_q16 - HP_THR_NOISE_VOL_Q16, q16_from_int(4)));
            if ((eff_health & HP_FLG_CH2_FAULT) != 0u) {
                cls = (uint8_t)HP_CLS_PLT;
                conf = conf_from_margin(mv >> 1);
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_FAULT);
                st->plt_count++;
                record_histogram_plt(st, f.height_fl_q16);
                push_flag = 1;
            } else if (f.scatter_ratio_q16 <= HP_THR_PLT_MAX_SRATIO_Q16) {
                q16_16_t ms = norm_margin_q16(HP_THR_PLT_MAX_SRATIO_Q16 - f.scatter_ratio_q16, 16384 /* 0.25 */);
                cls = (uint8_t)HP_CLS_PLT;
                conf = conf_from_margin(q16_min(mv, ms));
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO);
                st->plt_count++;
                record_histogram_plt(st, f.height_fl_q16);
            } else {
                q16_16_t ms = norm_margin_q16(f.scatter_ratio_q16 - HP_THR_PLT_MAX_SRATIO_Q16, 16384);
                cls = (uint8_t)HP_CLS_UNKNOWN;
                conf = conf_from_margin(ms >> 2);
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO | HP_FEAT_MARGIN_LOW);
                st->unknown_count++;
                push_flag = 1;
            }
        }
        /* Gate 5: Clear RBC zone (>= 36 fL). */
        else if (f.height_fl_q16 >= HP_THR_RBC_LOWER_VOL_Q16) {
            q16_16_t mv = q16_min(
                norm_margin_q16(f.height_fl_q16 - HP_THR_RBC_LOWER_VOL_Q16, q16_from_int(20)),
                norm_margin_q16(HP_THR_COINC_VOL_Q16 - f.height_fl_q16, q16_from_int(25)));
            if ((eff_health & HP_FLG_CH2_FAULT) != 0u) {
                cls = (uint8_t)HP_CLS_RBC;
                conf = conf_from_margin(mv >> 1);
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_FAULT);
                st->rbc_count++;
                record_histogram_rbc(st, f.height_fl_q16);
                push_flag = 1;
            } else if (f.scatter_ratio_q16 >= HP_THR_RBC_MIN_SRATIO_Q16) {
                q16_16_t ms = norm_margin_q16(f.scatter_ratio_q16 - HP_THR_RBC_MIN_SRATIO_Q16, 16384 /* 0.25 */);
                cls = (uint8_t)HP_CLS_RBC;
                conf = conf_from_margin(q16_min(mv, ms));
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO);
                st->rbc_count++;
                record_histogram_rbc(st, f.height_fl_q16);
            } else {
                q16_16_t ms = norm_margin_q16(HP_THR_RBC_MIN_SRATIO_Q16 - f.scatter_ratio_q16, 16384);
                cls = (uint8_t)HP_CLS_UNKNOWN;
                conf = conf_from_margin(ms >> 2);
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO | HP_FEAT_MARGIN_LOW);
                st->unknown_count++;
                push_flag = 1;
            }
        }
        /* Gate 6: Overlap zone (16-36 fL) -> quantized 4-feature linear model + abstention. */
        else {
            if ((eff_health & HP_FLG_CH2_FAULT) != 0u) {
                cls = (uint8_t)HP_CLS_UNKNOWN;
                conf = HP_CONF_LUT[0];
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_FAULT | HP_FEAT_MARGIN_LOW);
                st->unknown_count++;
                push_flag = 1;
            } else {
                q16_16_t score = HP_OVL_BIAS_Q16;
                q16_16_t abs_s;
                score = q16_add_sat(score, q16_mul_sat(HP_OVL_W_VOL_Q16, f.height_fl_q16));
                score = q16_add_sat(score, q16_mul_sat(HP_OVL_W_SRATIO_Q16, f.scatter_ratio_q16));
                score = q16_add_sat(score, q16_mul_sat(HP_OVL_W_WEFF_Q16, f.weff_us_q16));
                score = q16_add_sat(score, q16_mul_sat(HP_OVL_W_FF_Q16, f.form_factor_q16));
                abs_s = q16_abs(score);
                conf = conf_from_margin(abs_s);
                fmask = (uint16_t)(HP_FEAT_VOL | HP_FEAT_SRATIO | HP_FEAT_WEFF | HP_FEAT_FF);
                if (abs_s < HP_OVL_ABSTAIN_MARGIN_Q16) {
                    cls = (uint8_t)HP_CLS_UNKNOWN;
                    fmask |= HP_FEAT_MARGIN_LOW;
                    st->unknown_count++;
                    push_flag = 1;
                } else if (score >= 0) {
                    cls = (uint8_t)HP_CLS_RBC;
                    st->rbc_count++;
                    record_histogram_rbc(st, f.height_fl_q16);
                } else {
                    cls = (uint8_t)HP_CLS_PLT;
                    st->plt_count++;
                    record_histogram_plt(st, f.height_fl_q16);
                }
            }
        }
    }

done:
    out_res->class_id = cls;
    out_res->confidence_q8 = conf;
    out_res->feature_mask = fmask;
    out_res->feat = f;
    if (push_flag != 0 && flagged_ring != (FlaggedEventRing *)0) {
        push_flagged(st, flagged_ring, ev, out_res);
    }
}

static void compute_rbc_indices(const Layer2State *st, q16_16_t *mcv_q16, q16_16_t *rdw_q16) {
    uint64_t sum_v = 0u;
    uint32_t total = 0u;
    uint32_t i;
    q16_16_t mean_q16;
    uint64_t sum_sq_q8 = 0u;

    for (i = 0u; i < HP_RBC_HIST_BINS; ++i) {
        uint32_t c = st->rbc_hist[i];
        if (c != 0u) {
            sum_v += (uint64_t)(2u * i + 1u) * (uint64_t)c;
            total += c;
        }
    }
    if (total == 0u) {
        *mcv_q16 = 0;
        *rdw_q16 = 0;
        return;
    }
    mean_q16 = (q16_16_t)hp_udiv64_u32(sum_v << Q16_SHIFT, total);
    *mcv_q16 = mean_q16;

    for (i = 0u; i < HP_RBC_HIST_BINS; ++i) {
        uint32_t c = st->rbc_hist[i];
        if (c != 0u) {
            int32_t diff_q4 = (int32_t)((2u * i + 1u) << 4) - (mean_q16 >> 12);
            int64_t sq_q8 = (int64_t)diff_q4 * (int64_t)diff_q4;
            sum_sq_q8 += (uint64_t)sq_q8 * (uint64_t)c;
        }
    }
    {
        uint64_t var_q8 = hp_udiv64_u32(sum_sq_q8, total);
        uint32_t sd_q4 = hp_isqrt_u64(var_q8);
        q16_16_t sd_q16 = (q16_16_t)(sd_q4 << 12);
        if (mean_q16 > 0) {
            *rdw_q16 = q16_mul_sat(q16_div_sat(sd_q16, mean_q16), q16_from_int(100));
        } else {
            *rdw_q16 = 0;
        }
    }
}

static q16_16_t compute_plt_mpv(const Layer2State *st) {
    uint64_t sum_v_half = 0u;
    uint32_t total = 0u;
    uint32_t i;
    for (i = 0u; i < HP_PLT_HIST_BINS; ++i) {
        uint32_t c = st->plt_hist[i];
        if (c != 0u) {
            sum_v_half += (uint64_t)(2u * i + 1u) * (uint64_t)c;
            total += c;
        }
    }
    if (total == 0u) {
        return 0;
    }
    return (q16_16_t)hp_udiv64_u32(sum_v_half << 14, total);
}

void layer2_finalize_snapshot(Layer2State *st,
                              uint32_t l1_health_flags,
                              uint32_t total_samples,
                              uint32_t l1_drop_cnt,
                              uint32_t l1_overrun_cnt) {
    q16_16_t mcv_q16 = 0;
    q16_16_t rdw_q16 = 0;
    q16_16_t mpv_q16 = 0;
    q16_16_t loss_pct_q16 = 0;
    q16_16_t obs_loss_pct_q16 = 0;
    uint32_t rbc_corr = st->rbc_count;
    uint32_t plt_corr = st->plt_count;
    uint32_t flags = st->active_flags | l1_health_flags;
    /* Note: st->rbc_count already includes st->off_axis_count (excluded only from rbc_hist). */
    uint32_t obs_single = st->rbc_count + st->plt_count;
    uint32_t obs_events = obs_single + st->coincident_count;

    if (st->ch2_fault_latched != 0u ||
        st->ch2_consec_zero >= 12u ||
        (st->rbc_like_seen >= 16u && st->ch2_zero_seen * 2u >= st->rbc_like_seen)) {
        st->ch2_fault_latched = 1u;
        flags |= HP_FLG_CH2_FAULT;
    }

    if ((flags & HP_FLG_CH1_FAULT) == 0u) {
        uint32_t obs_rate_hz = 0u;
        int sat_corrupted_conc = 0;

        compute_rbc_indices(st, &mcv_q16, &rdw_q16);
        mpv_q16 = compute_plt_mpv(st);

        if (st->rbc_count >= HP_MIN_RBC_FOR_INDICES) {
            if (mcv_q16 < HP_THR_MICROCYTIC_MCV_Q16) flags |= HP_FLG_MICROCYTIC;
            if (mcv_q16 > HP_THR_MACROCYTIC_MCV_Q16) flags |= HP_FLG_MACROCYTIC;
            if (rdw_q16 > HP_THR_ANISO_RDW_Q16)      flags |= HP_FLG_HIGH_ANISOCYTOSIS;
        }

        if (total_samples > 0u) {
            obs_rate_hz = (uint32_t)hp_udiv64_u32((uint64_t)st->total_events * 5000000ull, total_samples);
        }

        if (st->weff_ema_samples >= 8u && total_samples > 0u) {
            uint32_t w0 = st->win_cnt_0;
            uint32_t wl = st->win_cnt_last;
            uint8_t hw0 = st->has_win_0;
            uint8_t hwl = st->has_win_last;
            int rate_drop_rel = 0;
            int rate_dropped;
            if (hw0 != 0u && st->cur_win_idx >= 1u &&
                total_samples >= st->cur_win_idx * HP_CLOG_WIN_SAMPLES + 45000u) {
                wl = st->cur_win_events;
                hwl = 1u;
            }
            if (hw0 != 0u && hwl != 0u && w0 >= 12u && (wl * 4u <= w0 * 3u)) {
                rate_drop_rel = 1;
            }
            rate_dropped = (rate_drop_rel != 0) ||
                           (obs_rate_hz < 4500u && st->weff_ema_us_q16 >= HP_THR_CLOG_WEFF_US_Q16);
            if ((st->weff_ema_us_q16 >= HP_THR_CLOG_WEFF_US_Q16 && rate_dropped) ||
                (st->weff_ema_us_q16 >= HP_THR_CLOG_WEFF_HARD_Q16)) {
                flags |= HP_FLG_PARTIAL_CLOG;
            }
        }

        sat_corrupted_conc = (((flags & (HP_FLG_ADC_SAT_CH1 | HP_FLG_ADC_SAT_CH2)) != 0u) &&
                              (st->sat_count * 4u >= st->total_events) &&
                              (obs_rate_hz < HP_SAT_CONC_RATE_CEIL_HZ));

        if (sat_corrupted_conc ||
            (((flags & (HP_FLG_ADC_SAT_CH1 | HP_FLG_ADC_SAT_CH2)) != 0u) &&
             st->total_events > 0u &&
             ((uint64_t)st->sat_count * 20ull >= (uint64_t)st->total_events * 3ull))) {
            flags |= HP_FLG_AUTO_GAIN_REDUCE;
        }

        if (!sat_corrupted_conc) {
            uint32_t n_poisson = obs_events;
            /* Paralyzable Poisson coincidence loss via Flash LUT (tau = 10 us). */
            if (total_samples > 0u && obs_events > 0u) {
                uint64_t x_num = (uint64_t)obs_events * 50ull;
                q16_16_t x_q16 = (q16_16_t)hp_udiv64_u32(x_num << Q16_SHIFT, total_samples);
                q16_16_t u_q16 = layer2_poisson_lut_q16(x_q16);
                if (u_q16 > x_q16 && u_q16 > 0 && x_q16 > 0) {
                    loss_pct_q16 = q16_mul_sat(q16_div_sat(u_q16 - x_q16, u_q16), q16_from_int(100));
                    n_poisson = (uint32_t)hp_udiv64_u32(
                        (uint64_t)obs_events * (uint64_t)(uint32_t)u_q16,
                        (uint32_t)x_q16);
                }
                if (x_q16 >= HP_THR_POISSON_FOLD_Q16) {
                    flags |= (HP_FLG_HIGH_CONC | HP_FLG_AUTO_DILUTION);
                }
            }
            /* Direct coincidence fraction also triggers high-conc / auto-dilution cleanly. */
            if (obs_events > 0u && st->coincident_count > 0u) {
                obs_loss_pct_q16 = q16_mul_sat(q16_ratio_u32(st->coincident_count, obs_events),
                                               q16_from_int(100));
                if (obs_loss_pct_q16 > loss_pct_q16) {
                    loss_pct_q16 = obs_loss_pct_q16;
                }
            }
            if (loss_pct_q16 >= HP_THR_AUTO_DILUTE_PCT_Q16) {
                flags |= (HP_FLG_HIGH_CONC | HP_FLG_AUTO_DILUTION);
            }

            /* Combined doublet + Poisson unresolved-coincidence recovery (pure integer, zero div64):
             *   1. Doublet floor: each detected coincident cluster holds >= 1 RBC + 2nd cell
             *      split proportionally across observed single-cell species.
             *   2. Poisson geometric renewal estimate for unresolved 3+-cell clusters:
             *      n_geom = obs_events^2 / obs_single (exact E[K]=1/p=N_obs/N_1 for any tau!),
             *      bounded against 4x obs_events and combined with Flash Lambert-W0 n_poisson.
             *   3. Any surplus cells beyond the doublet floor are distributed proportionally
             *      across RBC and PLT species (half-up rounded). */
            if (st->coincident_count > 0u || n_poisson > obs_events) {
                uint32_t coinc = st->coincident_count;
                uint32_t c_rbc2 = coinc;
                uint32_t c_plt2 = 0u;
                uint32_t n_doublet = obs_single + 2u * coinc;
                uint32_t n_target = n_doublet;
                if (obs_single > 0u && coinc > 0u) {
                    c_rbc2 = (uint32_t)hp_udiv64_u32(
                        (uint64_t)coinc * (uint64_t)st->rbc_count + (uint64_t)(obs_single >> 1),
                        obs_single);
                    c_plt2 = coinc - c_rbc2;
                }
                rbc_corr = st->rbc_count + coinc + c_rbc2;
                plt_corr = st->plt_count + c_plt2;

                if (obs_single > 0u && coinc > 0u) {
                    uint32_t n_geom = (uint32_t)hp_udiv64_u32(
                        (uint64_t)obs_events * (uint64_t)obs_events + (uint64_t)(obs_single >> 1),
                        obs_single);
                    uint32_t cap = obs_events * 4u;
                    if (n_geom > cap) n_geom = cap;
                    if (n_geom > n_target) n_target = n_geom;
                }
                if (n_poisson > n_target && coinc > 0u) {
                    uint32_t cap = obs_events * 4u;
                    n_target = (n_poisson > cap) ? cap : n_poisson;
                }
                if (n_target > n_doublet) {
                    uint32_t surplus = n_target - n_doublet;
                    uint32_t add_rbc = surplus;
                    uint32_t add_plt = 0u;
                    if (obs_single > 0u) {
                        add_rbc = (uint32_t)hp_udiv64_u32(
                            (uint64_t)surplus * (uint64_t)st->rbc_count + (uint64_t)(obs_single >> 1),
                            obs_single);
                        add_plt = surplus - add_rbc;
                    }
                    rbc_corr += add_rbc;
                    plt_corr += add_plt;
                }
            }
        }
    } else {
        uint32_t i;
        rbc_corr = 0u;
        plt_corr = 0u;
        for (i = 0u; i < HP_RBC_HIST_BINS; ++i) st->rbc_hist[i] = 0u;
        for (i = 0u; i < HP_PLT_HIST_BINS; ++i) st->plt_hist[i] = 0u;
        mcv_q16 = 0;
        rdw_q16 = 0;
        mpv_q16 = 0;
        loss_pct_q16 = 0;
    }

    if (st->bubble_count > 0u) {
        flags |= HP_FLG_BUBBLE;
    }
    if (l1_overrun_cnt > 0u) {
        flags |= HP_FLG_L1_OVERRUN;
    }
    if (l1_drop_cnt > 0u) {
        flags |= HP_FLG_L2_DROP;
    }
    if (st->l2_telem_drop_cnt > 0u) {
        flags |= HP_FLG_L3_DROP;
    }

    st->active_flags = flags;

    {
        uint32_t next_seq = st->snap_seq + 1u;
        uint32_t idx = ((next_seq + 1u) >> 1) & 1u;
        StatsSnapshot *s = &st->snap_buf[idx];
        __atomic_store_n(&st->snap_seq, next_seq, __ATOMIC_RELEASE);

        s->rbc_count = ((flags & HP_FLG_CH1_FAULT) != 0u) ? 0u : st->rbc_count;
        s->plt_count = ((flags & HP_FLG_CH1_FAULT) != 0u) ? 0u : st->plt_count;
        s->rbc_count_corrected = rbc_corr;
        s->plt_count_corrected = plt_corr;
        s->coincident_count = st->coincident_count;
        s->off_axis_count = st->off_axis_count;
        s->unknown_count = st->unknown_count;
        s->noise_count = st->noise_count;
        s->sat_count = st->sat_count;
        s->bubble_count = st->bubble_count;
        s->total_events = st->total_events;
        s->active_flags = flags;
        s->mcv_fl_q16 = mcv_q16;
        s->rdw_pct_q16 = rdw_q16;
        s->mpv_fl_q16 = mpv_q16;
        s->coinc_loss_pct_q16 = loss_pct_q16;
        s->weff_ema_us_q16 = st->weff_ema_us_q16;
        s->l1_drop_cnt = l1_drop_cnt;
        s->l1_overrun_cnt = l1_overrun_cnt;
        s->l2_telem_drop_cnt = st->l2_telem_drop_cnt;
        s->samples_processed = total_samples;
        s->max_classify_cycles = st->max_classify_cycles;
        s->sum_classify_cycles = st->sum_classify_cycles;
        s->classify_calls = st->classify_calls;
        s->inv_gain_fl_per_cnt_q16 = st->inv_gain_fl_per_cnt_q16;
        s->log_digest = st->log_digest;

        __atomic_store_n(&st->snap_seq, next_seq + 1u, __ATOMIC_RELEASE);
    }
}

int layer2_read_snapshot(const Layer2State *st, StatsSnapshot *out) {
    uint32_t s1;
    uint32_t s2;
    uint32_t tries = 0u;
    do {
        s1 = __atomic_load_n(&st->snap_seq, __ATOMIC_ACQUIRE);
        if ((s1 & 1u) != 0u) {
            tries++;
            continue;
        }
        *out = st->snap_buf[(s1 >> 1) & 1u];
        s2 = __atomic_load_n(&st->snap_seq, __ATOMIC_ACQUIRE);
        if (s1 == s2) {
            return 1;
        }
        tries++;
    } while (tries < 4u);
    return 0;
}
