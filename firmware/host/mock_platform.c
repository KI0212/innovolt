#include "mock_platform.h"

void mock_uart_init(MockUartSink *u, uint8_t *backing, uint32_t cap) {
    u->buf = backing;
    u->cap = cap;
    u->len = 0u;
    u->dropped_bytes = 0u;
}

uint32_t mock_uart_write(const uint8_t *data, uint32_t len, void *ctx) {
    MockUartSink *u = (MockUartSink *)ctx;
    uint32_t i;
    uint32_t written = 0u;
    for (i = 0u; i < len; ++i) {
        if (u->len < u->cap) {
            u->buf[u->len++] = data[i];
            written++;
        } else {
            u->dropped_bytes++;
        }
    }
    return written;
}

void mock_dma_init(MockDma *dma) {
    uint32_t i;
    uint32_t b;
    for (b = 0u; b < 2u; ++b) {
        for (i = 0u; i < HP_DMA_HALF_SAMPLES; ++i) {
            dma->buf[b][i].ch1 = 0u;
            dma->buf[b][i].ch2 = 0u;
        }
    }
    dma->active_idx = 0u;
    dma->half_transfers = 0u;
}

const AdcSamplePair *mock_dma_fill_half(MockDma *dma, const AdcSamplePair *src,
                                        uint32_t count, uint8_t *out_idx) {
    uint8_t idx = dma->active_idx;
    uint32_t i;
    for (i = 0u; i < count; ++i) {
        dma->buf[idx][i] = src[i];
    }
    dma->active_idx = (uint8_t)(idx ^ 1u);
    dma->half_transfers++;
    *out_idx = idx;
    return dma->buf[idx];
}
