#ifndef HEMOPULSE_LAYER3_TELEMETRY_H
#define HEMOPULSE_LAYER3_TELEMETRY_H

#include <stdint.h>
#include "layer2_classify.h"
#include "protocol.h"

/* Non-blocking UART byte-sink callback (returns bytes accepted without blocking). */
typedef uint32_t (*hp_uart_write_fn)(const uint8_t *data, uint32_t len, void *ctx);

typedef struct {
    uint16_t seq_no;
    uint16_t tx_len;
    uint16_t tx_off;
    uint8_t  hist_next_chunk; /* 0..3 = RBC (32 bins/chunk), 4..5 = PLT, 6 = done */
    uint8_t  pending_kind;    /* 0=none, 1=flagged, 2=summary, 3=log_digest, 4=histogram */
    uint32_t frames_sent;
    uint32_t flagged_sent;
    uint32_t log_hash;        /* FNV-1a 32-bit over all flushed wire frames before LOG_DIGEST */
    uint32_t tx_partial_retries;
    uint8_t  tx_buf[512];
} Layer3State;

void layer3_init(Layer3State *st);

/* Reset Layer 3 sequence counter, pending TX buffer, and FNV-1a digest for a new run. */
void layer3_reset_run(Layer3State *st);

/* Resume flushing any partially transmitted frame in tx_buf.
 * Returns 1 when tx_buf is fully flushed (or empty), 0 if UART accepted 0 bytes (retry later). */
int layer3_flush_pending(Layer3State *st, hp_uart_write_fn write_fn, void *ctx);

/* Drain pending flagged events and emit CRC-protected frames (non-blocking, partial-write resumable). */
uint32_t layer3_drain_flagged(Layer3State *st, FlaggedEventRing *ring,
                              uint32_t max_items, hp_uart_write_fn write_fn, void *ctx);

/* Emit chunked RBC (4x32 bins) and PLT (2x32 bins) histograms via HP_MSG_HISTOGRAM.
 * Resumable across partial UART writes; returns 1 when all 6 chunks are flushed, 0 otherwise. */
int layer3_publish_histograms(Layer3State *st, const Layer2State *l2,
                              hp_uart_write_fn write_fn, void *ctx);

/* Read seqlock summary snapshot and emit a CRC-protected SUMMARY frame. */
int layer3_publish_summary(Layer3State *st, const Layer2State *l2,
                           hp_uart_write_fn write_fn, void *ctx);

/* Emit HP_MSG_LOG_DIGEST carrying {frames_sent, log_hash, last_seq_no} of all prior flushed frames.
 * After flushing, log_hash and frames_sent advance to include the LOG_DIGEST frame itself. */
int layer3_publish_log_digest(Layer3State *st, hp_uart_write_fn write_fn, void *ctx);

#endif /* HEMOPULSE_LAYER3_TELEMETRY_H */
