#ifndef HEMOPULSE_LAYER1_CAPTURE_H
#define HEMOPULSE_LAYER1_CAPTURE_H

#include <stdint.h>
#include "protocol.h"
#include "spsc_ring.h"

HP_DEFINE_SPSC_RING(PulseEventRing, PulseEvent, HP_EVENT_RING_CAP)

/* Dual-channel interleaved ADC sample pair (12-bit values in uint16_t). */
typedef struct {
    uint16_t ch1;
    uint16_t ch2;
} AdcSamplePair;

_Static_assert(sizeof(AdcSamplePair) == 4u, "AdcSamplePair must be 4 bytes");

/* Layer 1 configuration parameters (pure DSP capture, zero classifier thresholds). */
typedef struct {
    uint8_t  maf_taps;           /* 1, 2, 4, or 8 (shift-only moving average) */
    uint16_t min_pulse_samples;  /* reject single-sample glitches */
    uint16_t max_pulse_samples;  /* cap width & mark TRUNC_END */
    uint16_t end_debounce;       /* consecutive samples below thr_lo to close */
    uint16_t thr_hi_min;         /* floor on hysteresis high threshold */
    uint16_t sat_level;          /* ADC clipping threshold (e.g. 4080) */
} Layer1Config;

typedef struct {
    Layer1Config cfg;

    /* Shift-only MAF ring history (max 8 taps). */
    uint16_t maf_buf1[8];
    uint16_t maf_buf2[8];
    uint32_t maf_sum1;
    uint32_t maf_sum2;
    uint8_t  maf_idx;
    uint8_t  maf_shift;
    uint8_t  maf_filled;

    /* Adaptive baseline & MAD noise estimate in Q16.16 (consistent Q16.16 data path). */
    int32_t  bl1_q16;
    int32_t  bl2_q16;
    int32_t  mad1_q16;
    uint32_t idle_samples;
    uint32_t total_samples;

    /* Hysteresis pulse isolator state (0=IDLE, 1=IN_PULSE, 2=END_HOLD). */
    uint8_t  state;
    uint8_t  rearm_active;   /* 1 after peak-relative tail cutoff until falling tail clears or rises */
    uint16_t rearm_min;      /* local tail minimum tracked while rearm_active != 0 */
    uint16_t end_hold_cnt;
    uint16_t thr_hi_cur;
    uint16_t thr_lo_cur;

    /* Generic waveform envelope accumulators (no semantic classification). */
    uint32_t ev_ts_start;
    uint32_t ev_auc1;
    uint32_t ev_auc2;
    uint16_t ev_width;
    uint16_t ev_peak1_max;
    uint16_t ev_peak2_max;
    uint16_t ev_t_peak1;
    uint16_t ev_bl1_snap;
    uint16_t ev_bl2_snap;
    uint16_t ev_flags;

    /* Monotonic local-extrema tracker for bimodal envelope geometry. */
    uint8_t  pk_state;       /* 0=RISE1, 1=FALL1, 2=RISE2, 3=FALL2 */
    uint8_t  subpeak_cnt;
    uint16_t local_max;
    uint16_t local_min;
    uint16_t ev_first_pk;
    uint16_t ev_valley;
    uint16_t ev_second_pk;

    /* Sticky channel-health diagnostics across DMA half-buffers. */
    uint32_t ch1_sat_samples;
    uint32_t ch2_sat_samples;
    uint32_t sticky_health_flags;  /* HP_FLG_CH*_FAULT, HP_FLG_BASELINE_DRIFT_*, HP_FLG_ADC_SAT_* */
    uint32_t l1_drop_cnt;
    uint32_t l1_overrun_cnt;
    uint32_t pulses_emitted;
    uint16_t max_ring_depth;
    uint8_t  ch1_flat_streak;
    uint8_t  ch2_flat_streak;
} Layer1State;

void layer1_init(Layer1State *st, const Layer1Config *cfg);

/* Process one DMA half-buffer (n pairs). Never calls Layer 2 or Layer 3.
 * Uses a fast stride-2 idle threshold-crossing scan and runs full MAF +
 * hysteresis + envelope capture only across active pulse windows. */
void layer1_process_half(Layer1State *st, const AdcSamplePair *samples,
                         uint32_t n, PulseEventRing *out_ring);

/* STM32L4 ADC_AWD1-assisted half-buffer capture:
 * When awd_triggered == 0 (no sample crossed hardware AWD1 window at 5 MSPS,
 * 0 CPU cycles) and Layer 1 is IDLE, performs O(1) decimated health/baseline
 * upkeep instead of scanning all n pairs.
 * When awd_triggered != 0 or a pulse is in progress, delegates to layer1_process_half().
 */
void layer1_process_half_awd(Layer1State *st, const AdcSamplePair *samples,
                             uint32_t n, uint8_t awd_triggered,
                             PulseEventRing *out_ring);

/* Clear latched Layer 1 channel health and saturation fault flags without
 * discarding in-progress baseline calibration. */
void layer1_clear_faults(Layer1State *st);

/* Reset Layer 1 counters, health flags, and baseline state for a fresh run. */
void layer1_reset_run(Layer1State *st);

/* Flush an in-progress pulse at end of finite stream. */
void layer1_flush(Layer1State *st, PulseEventRing *out_ring);

#endif /* HEMOPULSE_LAYER1_CAPTURE_H */
