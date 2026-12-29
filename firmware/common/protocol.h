#ifndef HEMOPULSE_PROTOCOL_H
#define HEMOPULSE_PROTOCOL_H

#include <stdint.h>
#include "q16.h"

#define HP_FRAME_SYNC0        0xA5u
#define HP_FRAME_SYNC1        0x5Au
#define HP_PROTO_VERSION      0x01u

#define HP_MSG_SUMMARY        0x01u
#define HP_MSG_FLAGGED        0x02u
#define HP_MSG_HISTOGRAM      0x03u

#define HP_DMA_HALF_SAMPLES   512u
#define HP_EVENT_RING_CAP     256u
#define HP_FLAGGED_RING_CAP   64u
#define HP_RBC_HIST_BINS      128u   /* 0..254 fL, 2 fL/bin */
#define HP_PLT_HIST_BINS      64u    /* 0..31.5 fL, 0.5 fL/bin */

/* Layer 1 raw pulse-isolation flags (pure waveform/hardware status). */
#define HP_EVF_SAT_CH1        (1u << 0)
#define HP_EVF_SAT_CH2        (1u << 1)
#define HP_EVF_TRUNC_START    (1u << 2)
#define HP_EVF_TRUNC_END      (1u << 3)
#define HP_EVF_CH1_FAULT      (1u << 4)
#define HP_EVF_CH2_FAULT      (1u << 5)
#define HP_EVF_DRIFT_CH1      (1u << 6)
#define HP_EVF_DRIFT_CH2      (1u << 7)
#define HP_EVF_SUBPEAK_SHIFT  8u
#define HP_EVF_SUBPEAK_MASK   (0x03u << HP_EVF_SUBPEAK_SHIFT)

/* Layer 2 classification IDs. */
typedef enum {
    HP_CLS_RBC            = 0,
    HP_CLS_PLT            = 1,
    HP_CLS_COINCIDENT     = 2,
    HP_CLS_OFF_AXIS       = 3,
    HP_CLS_UNKNOWN        = 4,
    HP_CLS_ARTIFACT_NOISE = 5,
    HP_CLS_ARTIFACT_SAT   = 6,
    HP_CLS_BUBBLE         = 7
} hp_class_t;

/* Contributing-feature bitmask reported on every flagged event. */
#define HP_FEAT_VOL           (1u << 0)
#define HP_FEAT_WEFF          (1u << 1)
#define HP_FEAT_FF            (1u << 2)
#define HP_FEAT_SRATIO        (1u << 3)
#define HP_FEAT_DIP           (1u << 4)
#define HP_FEAT_SUBPEAK       (1u << 5)
#define HP_FEAT_SAT           (1u << 6)
#define HP_FEAT_FAULT         (1u << 7)
#define HP_FEAT_MARGIN_LOW    (1u << 8)

/* Sample-level & instrument-level anomaly bitmask (independent bits -> compound safe). */
#define HP_FLG_MICROCYTIC         (1u << 0)
#define HP_FLG_MACROCYTIC         (1u << 1)
#define HP_FLG_HIGH_ANISOCYTOSIS  (1u << 2)
#define HP_FLG_PARTIAL_CLOG       (1u << 3)
#define HP_FLG_BUBBLE             (1u << 4)
#define HP_FLG_BASELINE_DRIFT_CH1 (1u << 5)
#define HP_FLG_BASELINE_DRIFT_CH2 (1u << 6)
#define HP_FLG_ADC_SAT_CH1        (1u << 7)
#define HP_FLG_ADC_SAT_CH2        (1u << 8)
#define HP_FLG_CH1_FAULT          (1u << 9)
#define HP_FLG_CH2_FAULT          (1u << 10)
#define HP_FLG_HIGH_CONC          (1u << 11)
#define HP_FLG_AUTO_DILUTION      (1u << 12)
#define HP_FLG_L1_OVERRUN         (1u << 13)
#define HP_FLG_L2_DROP            (1u << 14)
#define HP_FLG_L3_DROP            (1u << 15)

/* Exact 32-byte raw waveform envelope passed Layer 1 -> Layer 2. */
typedef struct {
    uint32_t ts_start;
    uint32_t auc_ch1;
    uint32_t auc_ch2;
    uint16_t width_samples;
    uint16_t peak_ch1;
    uint16_t peak_ch2;
    uint16_t t_peak_ch1;
    uint16_t peak1_ch1;
    uint16_t valley_ch1;
    uint16_t peak2_ch1;
    uint16_t flags;
    uint16_t baseline_ch1;
    uint16_t baseline_ch2;
} PulseEvent;

_Static_assert(sizeof(PulseEvent) == 32u, "PulseEvent must be exactly 32 bytes");

/* Exact 24-byte flagged event record passed Layer 2 -> Layer 3. */
typedef struct {
    uint32_t seq_ts;
    q16_16_t height_fl_q16;
    q16_16_t auc_norm_q16;
    q16_16_t width_us_q16;
    uint16_t scatter_ratio_q8;
    uint16_t feature_mask;
    uint8_t  class_id;
    uint8_t  confidence_q8;
    uint8_t  dip_depth_q8;
    uint8_t  form_factor_q8;
} FlaggedEvent;

_Static_assert(sizeof(FlaggedEvent) == 24u, "FlaggedEvent must be exactly 24 bytes");

/* Summary snapshot published Layer 2 -> Layer 3 via seqlock. */
typedef struct {
    uint32_t rbc_count;
    uint32_t plt_count;
    uint32_t rbc_count_corrected;
    uint32_t plt_count_corrected;
    uint32_t coincident_count;
    uint32_t off_axis_count;
    uint32_t unknown_count;
    uint32_t noise_count;
    uint32_t sat_count;
    uint32_t bubble_count;
    uint32_t total_events;
    uint32_t active_flags;
    q16_16_t mcv_fl_q16;
    q16_16_t rdw_pct_q16;
    q16_16_t mpv_fl_q16;
    q16_16_t coinc_loss_pct_q16;
    q16_16_t weff_ema_us_q16;
    uint32_t l1_drop_cnt;
    uint32_t l1_overrun_cnt;
    uint32_t l2_telem_drop_cnt;
    uint32_t samples_processed;
    uint32_t max_classify_cycles;
    uint32_t sum_classify_cycles;
    uint32_t classify_calls;
} StatsSnapshot;

/* CRC-16/CCITT-FALSE (poly 0x1021, init 0xFFFF). */
uint16_t hp_crc16_ccitt(const uint8_t *data, uint32_t len);

/* Build a framed UART packet into out_buf. Returns total bytes written, or 0 if too small. */
uint32_t hp_pack_frame(uint8_t *out_buf, uint32_t out_cap,
                       uint8_t msg_type, uint16_t seq_no,
                       const uint8_t *payload, uint16_t payload_len);

#endif /* HEMOPULSE_PROTOCOL_H */
