#ifndef HEMOPULSE_LAYER2_CLASSIFY_H
#define HEMOPULSE_LAYER2_CLASSIFY_H

#include <stdint.h>
#include "protocol.h"
#include "q16.h"
#include "spsc_ring.h"

HP_DEFINE_SPSC_RING(FlaggedEventRing, FlaggedEvent, HP_FLAGGED_RING_CAP)

typedef struct {
    q16_16_t height_fl_q16;
    q16_16_t width_us_q16;
    q16_16_t weff_us_q16;
    q16_16_t auc_norm_q16;
    q16_16_t form_factor_q16;
    q16_16_t scatter_ratio_q16;
    q16_16_t dip_depth_q16;
    q16_16_t peak_sym_q16;
} PulseFeatures;

typedef struct {
    uint8_t  class_id;
    uint8_t  confidence_q8;
    uint16_t feature_mask;
    PulseFeatures feat;
} ClassifyResult;

typedef struct {
    uint8_t  baseline_mode; /* 0 = hybrid Q16.16 classifier, 1 = simple volume-threshold baseline */
    uint8_t  calibrated;
    uint8_t  ch2_fault_latched;
    uint8_t  reserved;

    q16_16_t inv_gain_fl_per_cnt_q16;
    uint32_t log_digest;

    /* Histograms (uint32_t -> zero overflow even over long runs). */
    uint32_t rbc_hist[HP_RBC_HIST_BINS];
    uint32_t plt_hist[HP_PLT_HIST_BINS];

    /* Counters. */
    uint32_t rbc_count;
    uint32_t plt_count;
    uint32_t coincident_count;
    uint32_t off_axis_count;
    uint32_t unknown_count;
    uint32_t noise_count;
    uint32_t sat_count;
    uint32_t bubble_count;
    uint32_t total_events;

    /* Running Q16.16 effective width EMA & 10 ms (50,000-sample) rate windows for clog detection. */
    q16_16_t weff_ema_us_q16;
    uint32_t weff_ema_samples;
    uint32_t rbc_like_seen;
    uint32_t ch2_zero_seen;
    uint32_t cur_win_idx;
    uint32_t cur_win_events;
    uint32_t win_cnt_0;
    uint32_t win_cnt_last;
    uint8_t  has_win_0;
    uint8_t  has_win_last;
    uint16_t ch2_consec_zero;

    /* Diagnostics & telemetry drop counter. */
    uint32_t active_flags;
    uint32_t l2_telem_drop_cnt;
    uint32_t max_classify_cycles;
    uint32_t sum_classify_cycles;
    uint32_t classify_calls;

    /* Double-buffered seqlock snapshot for Layer 3 (never blocks Layer 2). */
    StatsSnapshot snap_buf[2];
    volatile uint32_t snap_seq;
} Layer2State;

void layer2_init(Layer2State *st, uint8_t baseline_mode);

/* Calibrate ADC -> fL gain from a clean unimodal reference bead pulse.
 * Returns 1 if accepted, 0 if rejected (null, low peak, truncated, saturated, or non-positive vol). */
int layer2_calibrate_from_bead(Layer2State *st, const PulseEvent *bead_ev,
                               q16_16_t known_vol_fl_q16);

/* Record rolling FNV-1a telemetry digest for inclusion in StatsSnapshot. */
void layer2_set_log_digest(Layer2State *st, uint32_t digest);

/* Clear latched channel faults (incl. ch2_fault_latched) without resetting counts. */
void layer2_clear_faults(Layer2State *st);

/* Reset Layer 2 counts, histograms, windows, and flags for a new run while
 * preserving active calibration gain (inv_gain_fl_per_cnt_q16) and baseline_mode. */
void layer2_reset_run(Layer2State *st);

/* Classify one isolated PulseEvent in pure Q16.16 fixed point (zero float). */
void layer2_classify_event(Layer2State *st, const PulseEvent *ev,
                           uint32_t l1_health_flags,
                           FlaggedEventRing *flagged_ring,
                           ClassifyResult *out_res);

/* Recompute histogram-based indices (MCV, RDW, MPV), Poisson coincidence LUT,
 * and compound-safe active anomaly bitmask; publish seqlock snapshot. */
void layer2_finalize_snapshot(Layer2State *st,
                              uint32_t l1_health_flags,
                              uint32_t total_samples,
                              uint32_t l1_drop_cnt,
                              uint32_t l1_overrun_cnt);

/* Non-blocking seqlock read safe for Layer 3. Returns 1 if coherent snapshot read. */
int layer2_read_snapshot(const Layer2State *st, StatsSnapshot *out);

/* Lookup paralyzable Poisson inverse (-W0(-x)) in Q16.16 using Flash LUT. */
q16_16_t layer2_poisson_lut_q16(q16_16_t x_q16);

#endif /* HEMOPULSE_LAYER2_CLASSIFY_H */
