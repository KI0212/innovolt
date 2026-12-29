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

    st->bl1_q4 = (int32_t)HP_NOMINAL_BASELINE_CNT << 4;
    st->bl2_q4 = (int32_t)HP_NOMINAL_BASELINE_CNT << 4;
    st->mad1_q4 = 32; /* ~2.0 counts initial MAD */
    st->idle_samples = 0u;
    st->total_samples = 0u;

    st->state = L1_STATE_IDLE;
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
    st->sticky_health_flags = 0u;
    st->l1_drop_cnt = 0u;
    st->l1_overrun_cnt = 0u;
    st->pulses_emitted = 0u;
    st->max_ring_depth = 0u;
}

void layer1_process_half(Layer1State *st, const AdcSamplePair *samples,
                         uint32_t n, PulseEventRing *out_ring) {
    uint32_t i;
    uint16_t min1 = 0xFFFFu;
    uint16_t max1 = 0u;
    uint16_t min2 = 0xFFFFu;
    uint16_t max2 = 0u;
    uint32_t sat1_half = 0u;
    uint32_t sat2_half = 0u;
    uint8_t  taps = st->cfg.maf_taps;
    uint8_t  shift = st->maf_shift;
    uint8_t  mask = (uint8_t)(taps - 1u);

    for (i = 0u; i < n; ++i) {
        uint16_t r1 = samples[i].ch1;
        uint16_t r2 = samples[i].ch2;
        uint16_t y1;
        uint16_t y2;
        int32_t  bl1;
        int32_t  bl2;
        int32_t  d1;
        int32_t  d2;
        uint16_t rel1;
        uint16_t rel2;

        if (r1 < min1) min1 = r1;
        if (r1 > max1) max1 = r1;
        if (r2 < min2) min2 = r2;
        if (r2 > max2) max2 = r2;
        if (r1 >= st->cfg.sat_level) sat1_half++;
        if (r2 >= st->cfg.sat_level) sat2_half++;

        /* Shift-only moving-average filter (zero multiplies). */
        if (taps == 1u) {
            y1 = r1;
            y2 = r2;
        } else {
            uint8_t idx = st->maf_idx;
            st->maf_sum1 += (uint32_t)r1 - (uint32_t)st->maf_buf1[idx];
            st->maf_sum2 += (uint32_t)r2 - (uint32_t)st->maf_buf2[idx];
            st->maf_buf1[idx] = r1;
            st->maf_buf2[idx] = r2;
            st->maf_idx = (uint8_t)((idx + 1u) & mask);
            if (st->maf_filled < taps) {
                st->maf_filled++;
                y1 = r1;
                y2 = r2;
            } else {
                y1 = (uint16_t)(st->maf_sum1 >> shift);
                y2 = (uint16_t)(st->maf_sum2 >> shift);
            }
        }

        /* On very first sample, seed baseline directly to avoid startup transient. */
        if (st->total_samples == 0u) {
            st->bl1_q4 = (int32_t)r1 << 4;
            st->bl2_q4 = (int32_t)r2 << 4;
        }

        bl1 = st->bl1_q4 >> 4;
        bl2 = st->bl2_q4 >> 4;
        d1 = (int32_t)y1 - bl1;
        d2 = (int32_t)y2 - bl2;
        rel1 = (d1 > 0) ? (uint16_t)d1 : 0u;
        rel2 = (d2 > 0) ? (uint16_t)d2 : 0u;

        if (st->state == L1_STATE_IDLE) {
            /* Fast idle baseline adaptation during warmup; gated IIR thereafter. */
            if (st->idle_samples < 128u) {
                st->bl1_q4 += (((int32_t)y1 << 4) - st->bl1_q4) >> 3;
                st->bl2_q4 += (((int32_t)y2 << 4) - st->bl2_q4) >> 3;
                int32_t ad = (d1 < 0) ? -d1 : d1;
                st->mad1_q4 += ((ad << 4) - st->mad1_q4) >> 4;
                st->idle_samples++;
                st->total_samples++;
                continue;
            }

            if (rel1 >= st->thr_hi_cur) {
                /* Rising edge crossed high hysteresis threshold: begin pulse capture. */
                st->state = L1_STATE_IN_PULSE;
                st->end_hold_cnt = 0u;
                st->ev_ts_start = st->total_samples;
                st->ev_auc1 = (uint32_t)rel1;
                st->ev_auc2 = (uint32_t)rel2;
                st->ev_width = 1u;
                st->ev_peak1_max = rel1;
                st->ev_peak2_max = rel2;
                st->ev_t_peak1 = 0u;
                st->ev_bl1_snap = (uint16_t)((bl1 < 0) ? 0 : bl1);
                st->ev_bl2_snap = (uint16_t)((bl2 < 0) ? 0 : bl2);
                st->ev_flags = 0u;
                if (r1 >= st->cfg.sat_level) st->ev_flags |= HP_EVF_SAT_CH1;
                if (r2 >= st->cfg.sat_level) st->ev_flags |= HP_EVF_SAT_CH2;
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
                /* Idle-only baseline & noise tracking (prevents bursts dragging baseline). */
                st->bl1_q4 += (((int32_t)y1 << 4) - st->bl1_q4) >> 8;
                st->bl2_q4 += (((int32_t)y2 << 4) - st->bl2_q4) >> 8;
                if ((st->idle_samples & 7u) == 0u) {
                    int32_t ad = (d1 < 0) ? -d1 : d1;
                    int32_t est_hi;
                    st->mad1_q4 += ((ad << 4) - st->mad1_q4) >> 6;
                    /* ~4.8 * sigma (sigma ~ 1.25 * MAD -> 6 * MAD) */
                    est_hi = (6 * st->mad1_q4) >> 4;
                    if (est_hi < (int32_t)st->cfg.thr_hi_min) {
                        est_hi = (int32_t)st->cfg.thr_hi_min;
                    }
                    if (est_hi > 160) {
                        est_hi = 160;
                    }
                    st->thr_hi_cur = (uint16_t)est_hi;
                    st->thr_lo_cur = (uint16_t)(est_hi >> 1);
                }
                st->idle_samples++;
            }
        } else {
            /* IN_PULSE or END_HOLD: accumulate generic waveform envelope. */
            uint16_t pk_hyst = (uint16_t)(st->thr_hi_cur << 1);
            if (pk_hyst < 20u) {
                pk_hyst = 20u;
            }
            st->ev_auc1 += (uint32_t)rel1;
            st->ev_auc2 += (uint32_t)rel2;
            if (rel1 > st->ev_peak1_max) {
                st->ev_peak1_max = rel1;
                st->ev_t_peak1 = st->ev_width;
            }
            if (rel2 > st->ev_peak2_max) {
                st->ev_peak2_max = rel2;
            }
            if (r1 >= st->cfg.sat_level) st->ev_flags |= HP_EVF_SAT_CH1;
            if (r2 >= st->cfg.sat_level) st->ev_flags |= HP_EVF_SAT_CH2;
            st->ev_width++;

            /* Generic monotonic local-extrema tracking (zero class logic). */
            if (st->pk_state == PK_RISE1) {
                if (rel1 > st->local_max) {
                    st->local_max = rel1;
                    st->ev_first_pk = rel1;
                } else if ((uint32_t)rel1 + pk_hyst <= (uint32_t)st->local_max) {
                    st->ev_first_pk = st->local_max;
                    st->local_min = rel1;
                    st->pk_state = PK_FALL1;
                }
            } else if (st->pk_state == PK_FALL1) {
                if (rel1 < st->local_min) {
                    st->local_min = rel1;
                } else if (rel1 >= (uint16_t)(st->local_min + pk_hyst)) {
                    st->ev_valley = st->local_min;
                    st->local_max = rel1;
                    st->ev_second_pk = rel1;
                    if (st->subpeak_cnt < 3u) st->subpeak_cnt++;
                    st->pk_state = PK_RISE2;
                }
            } else if (st->pk_state == PK_RISE2) {
                if (rel1 > st->local_max) {
                    st->local_max = rel1;
                    st->ev_second_pk = rel1;
                } else if ((uint32_t)rel1 + pk_hyst <= (uint32_t)st->local_max) {
                    st->ev_second_pk = st->local_max;
                    st->local_min = rel1;
                    st->pk_state = PK_FALL2;
                }
            } else { /* PK_FALL2 */
                if (rel1 < st->local_min) {
                    st->local_min = rel1;
                } else if (rel1 >= (uint16_t)(st->local_min + pk_hyst)) {
                    if (st->subpeak_cnt < 3u) st->subpeak_cnt++;
                    st->local_max = rel1;
                    st->pk_state = PK_RISE2;
                }
            }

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

        st->total_samples++;
    }

    /* Per-half-buffer hardware/analog health diagnostics. */
    st->ch1_sat_samples += sat1_half;
    st->ch2_sat_samples += sat2_half;

    if (n >= 64u) {
        if ((max1 == min1) || (min1 >= st->cfg.sat_level) || (max1 == 0u)) {
            st->sticky_health_flags |= HP_FLG_CH1_FAULT;
        }
        if ((max2 == min2) || (min2 >= st->cfg.sat_level) || (max2 == 0u)) {
            st->sticky_health_flags |= HP_FLG_CH2_FAULT;
        }
        {
            int32_t bl1_cur = st->bl1_q4 >> 4;
            int32_t bl2_cur = st->bl2_q4 >> 4;
            if (bl1_cur < 128 || bl1_cur > 512) {
                st->sticky_health_flags |= HP_FLG_BASELINE_DRIFT_CH1;
            }
            if (bl2_cur < 128 || bl2_cur > 512) {
                st->sticky_health_flags |= HP_FLG_BASELINE_DRIFT_CH2;
            }
        }
        /* Ignore rail-stuck faults when reporting saturation vs open/rail fault */
        if (sat1_half >= 4u && (st->sticky_health_flags & HP_FLG_CH1_FAULT) == 0u) {
            st->sticky_health_flags |= HP_FLG_ADC_SAT_CH1;
        }
        if (sat2_half >= 4u && (st->sticky_health_flags & HP_FLG_CH2_FAULT) == 0u) {
            st->sticky_health_flags |= HP_FLG_ADC_SAT_CH2;
        }
    }
}

void layer1_flush(Layer1State *st, PulseEventRing *out_ring) {
    if (st->state != L1_STATE_IDLE) {
        st->ev_flags |= HP_EVF_TRUNC_END;
        emit_event(st, out_ring);
    }
}
