#include "layer3_telemetry.h"

void layer3_init(Layer3State *st) {
    uint32_t i;
    st->seq_no = 0u;
    st->frames_sent = 0u;
    st->flagged_sent = 0u;
    for (i = 0u; i < sizeof(st->tx_buf); ++i) {
        st->tx_buf[i] = 0u;
    }
}

uint32_t layer3_drain_flagged(Layer3State *st, FlaggedEventRing *ring,
                              uint32_t max_items, hp_uart_write_fn write_fn, void *ctx) {
    uint32_t sent = 0u;
    FlaggedEvent fe;
    while (sent < max_items && FlaggedEventRing_pop(ring, &fe)) {
        uint32_t n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                                   HP_MSG_FLAGGED, st->seq_no++,
                                   (const uint8_t *)&fe, (uint16_t)sizeof(FlaggedEvent));
        if (n > 0u && write_fn != (hp_uart_write_fn)0) {
            (void)write_fn(st->tx_buf, n, ctx);
        }
        st->frames_sent++;
        st->flagged_sent++;
        sent++;
    }
    return sent;
}

int layer3_publish_summary(Layer3State *st, const Layer2State *l2,
                           hp_uart_write_fn write_fn, void *ctx) {
    StatsSnapshot snap;
    uint32_t n;
    if (!layer2_read_snapshot(l2, &snap)) {
        return 0;
    }
    n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                      HP_MSG_SUMMARY, st->seq_no++,
                      (const uint8_t *)&snap, (uint16_t)sizeof(StatsSnapshot));
    if (n > 0u && write_fn != (hp_uart_write_fn)0) {
        (void)write_fn(st->tx_buf, n, ctx);
    }
    st->frames_sent++;
    return 1;
}
