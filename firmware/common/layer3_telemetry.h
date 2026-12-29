#ifndef HEMOPULSE_LAYER3_TELEMETRY_H
#define HEMOPULSE_LAYER3_TELEMETRY_H

#include <stdint.h>
#include "layer2_classify.h"
#include "protocol.h"

/* Non-blocking UART byte-sink callback (returns bytes accepted without blocking). */
typedef uint32_t (*hp_uart_write_fn)(const uint8_t *data, uint32_t len, void *ctx);

typedef struct {
    uint16_t seq_no;
    uint32_t frames_sent;
    uint32_t flagged_sent;
    uint8_t  tx_buf[512];
} Layer3State;

void layer3_init(Layer3State *st);

/* Drain pending flagged events and emit CRC-protected frames (non-blocking). */
uint32_t layer3_drain_flagged(Layer3State *st, FlaggedEventRing *ring,
                              uint32_t max_items, hp_uart_write_fn write_fn, void *ctx);

/* Read seqlock summary snapshot and emit a CRC-protected SUMMARY frame. */
int layer3_publish_summary(Layer3State *st, const Layer2State *l2,
                           hp_uart_write_fn write_fn, void *ctx);

#endif /* HEMOPULSE_LAYER3_TELEMETRY_H */
