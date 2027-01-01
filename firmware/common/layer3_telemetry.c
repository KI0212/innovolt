#include "layer3_telemetry.h"

#define L3_PENDING_NONE     0u
#define L3_PENDING_FLAGGED  1u
#define L3_PENDING_SUMMARY  2u
#define L3_PENDING_DIGEST   3u
#define L3_PENDING_HIST     4u

void layer3_init(Layer3State *st) {
    uint32_t i;
    st->seq_no = 0u;
    st->tx_len = 0u;
    st->tx_off = 0u;
    st->hist_next_chunk = 0u;
    st->pending_kind = L3_PENDING_NONE;
    st->frames_sent = 0u;
    st->flagged_sent = 0u;
    st->log_hash = HP_FNV1A_INIT;
    st->tx_partial_retries = 0u;
    for (i = 0u; i < sizeof(st->tx_buf); ++i) {
        st->tx_buf[i] = 0u;
    }
}

void layer3_reset_run(Layer3State *st) {
    layer3_init(st);
}

int layer3_flush_pending(Layer3State *st, hp_uart_write_fn write_fn, void *ctx) {
    if (st->tx_len == 0u) {
        return 1;
    }
    if (write_fn == (hp_uart_write_fn)0) {
        st->tx_off = st->tx_len;
    }
    while (st->tx_off < st->tx_len) {
        uint32_t rem = (uint32_t)(st->tx_len - st->tx_off);
        uint32_t w = write_fn(&st->tx_buf[st->tx_off], rem, ctx);
        if (w == 0u) {
            st->tx_partial_retries++;
            return 0;
        }
        if (w > rem) {
            w = rem;
        }
        st->tx_off = (uint16_t)(st->tx_off + (uint16_t)w);
    }
    st->log_hash = hp_fnv1a_update(st->log_hash, st->tx_buf, (uint32_t)st->tx_len);
    st->frames_sent++;
    if (st->pending_kind == L3_PENDING_FLAGGED) {
        st->flagged_sent++;
    }
    st->pending_kind = L3_PENDING_NONE;
    st->tx_len = 0u;
    st->tx_off = 0u;
    return 1;
}

uint32_t layer3_drain_flagged(Layer3State *st, FlaggedEventRing *ring,
                              uint32_t max_items, hp_uart_write_fn write_fn, void *ctx) {
    uint32_t sent = 0u;
    FlaggedEvent fe;
    if (!layer3_flush_pending(st, write_fn, ctx)) {
        return 0u;
    }
    while (sent < max_items && FlaggedEventRing_pop(ring, &fe)) {
        uint32_t n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                                   HP_MSG_FLAGGED, st->seq_no++,
                                   (const uint8_t *)&fe, (uint16_t)sizeof(FlaggedEvent));
        if (n == 0u) {
            break;
        }
        st->tx_len = (uint16_t)n;
        st->tx_off = 0u;
        st->pending_kind = L3_PENDING_FLAGGED;
        if (!layer3_flush_pending(st, write_fn, ctx)) {
            return sent;
        }
        sent++;
    }
    return sent;
}

int layer3_publish_histograms(Layer3State *st, const Layer2State *l2,
                              hp_uart_write_fn write_fn, void *ctx) {
    if (!layer3_flush_pending(st, write_fn, ctx)) {
        return 0;
    }
    while (st->hist_next_chunk < 6u) {
        HistogramChunk hc;
        uint32_t i;
        uint32_t n;
        if (st->hist_next_chunk < 4u) {
            uint32_t off = (uint32_t)st->hist_next_chunk * HP_HIST_CHUNK_BINS;
            hc.kind = HP_HIST_KIND_RBC;
            hc.bin_offset = (uint8_t)off;
            hc.bin_count = (uint8_t)HP_HIST_CHUNK_BINS;
            hc.total_bins = (uint8_t)HP_RBC_HIST_BINS;
            for (i = 0u; i < HP_HIST_CHUNK_BINS; ++i) {
                hc.bins[i] = l2->rbc_hist[off + i];
            }
        } else {
            uint32_t off = (uint32_t)(st->hist_next_chunk - 4u) * HP_HIST_CHUNK_BINS;
            hc.kind = HP_HIST_KIND_PLT;
            hc.bin_offset = (uint8_t)off;
            hc.bin_count = (uint8_t)HP_HIST_CHUNK_BINS;
            hc.total_bins = (uint8_t)HP_PLT_HIST_BINS;
            for (i = 0u; i < HP_HIST_CHUNK_BINS; ++i) {
                hc.bins[i] = l2->plt_hist[off + i];
            }
        }
        n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                          HP_MSG_HISTOGRAM, st->seq_no++,
                          (const uint8_t *)&hc, (uint16_t)sizeof(HistogramChunk));
        if (n == 0u) {
            return 0;
        }
        st->tx_len = (uint16_t)n;
        st->tx_off = 0u;
        st->pending_kind = L3_PENDING_HIST;
        st->hist_next_chunk++;
        if (!layer3_flush_pending(st, write_fn, ctx)) {
            return 0;
        }
    }
    st->hist_next_chunk = 0u;
    return 1;
}

int layer3_publish_summary(Layer3State *st, const Layer2State *l2,
                           hp_uart_write_fn write_fn, void *ctx) {
    StatsSnapshot snap;
    uint32_t n;
    if (st->tx_len > 0u) {
        int was_same = (st->pending_kind == L3_PENDING_SUMMARY);
        if (!layer3_flush_pending(st, write_fn, ctx)) {
            return 0;
        }
        if (was_same) {
            return 1;
        }
    }
    if (!layer2_read_snapshot(l2, &snap)) {
        return 0;
    }
    n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                      HP_MSG_SUMMARY, st->seq_no++,
                      (const uint8_t *)&snap, (uint16_t)sizeof(StatsSnapshot));
    if (n == 0u) {
        return 0;
    }
    st->tx_len = (uint16_t)n;
    st->tx_off = 0u;
    st->pending_kind = L3_PENDING_SUMMARY;
    return layer3_flush_pending(st, write_fn, ctx);
}

int layer3_publish_log_digest(Layer3State *st, hp_uart_write_fn write_fn, void *ctx) {
    LogDigestPayload dp;
    uint32_t n;
    if (st->tx_len > 0u) {
        int was_same = (st->pending_kind == L3_PENDING_DIGEST);
        if (!layer3_flush_pending(st, write_fn, ctx)) {
            return 0;
        }
        if (was_same) {
            return 1;
        }
    }
    /* Chain covers every complete frame flushed strictly before HP_MSG_LOG_DIGEST. */
    dp.frame_count = st->frames_sent;
    dp.rolling_fnv1a = st->log_hash;
    dp.last_seq_no = (uint16_t)(st->seq_no - 1u);
    dp.reserved = 0u;
    n = hp_pack_frame(st->tx_buf, (uint32_t)sizeof(st->tx_buf),
                      HP_MSG_LOG_DIGEST, st->seq_no++,
                      (const uint8_t *)&dp, (uint16_t)sizeof(LogDigestPayload));
    if (n == 0u) {
        return 0;
    }
    st->tx_len = (uint16_t)n;
    st->tx_off = 0u;
    st->pending_kind = L3_PENDING_DIGEST;
    return layer3_flush_pending(st, write_fn, ctx);
}
