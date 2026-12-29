#ifndef HEMOPULSE_MOCK_PLATFORM_H
#define HEMOPULSE_MOCK_PLATFORM_H

#include <stdint.h>
#include "layer1_capture.h"

/* Mock UART ring sink for host simulation (non-blocking, records framed bytes). */
typedef struct {
    uint8_t *buf;
    uint32_t cap;
    uint32_t len;
    uint32_t dropped_bytes;
} MockUartSink;

void mock_uart_init(MockUartSink *u, uint8_t *backing, uint32_t cap);
uint32_t mock_uart_write(const uint8_t *data, uint32_t len, void *ctx);

/* Simulated DMA double buffer (ping-pong) mirroring hardware half/full interrupts. */
typedef struct {
    AdcSamplePair buf[2][HP_DMA_HALF_SAMPLES];
    volatile uint8_t active_idx;
    uint32_t half_transfers;
} MockDma;

void mock_dma_init(MockDma *dma);
const AdcSamplePair *mock_dma_fill_half(MockDma *dma, const AdcSamplePair *src,
                                        uint32_t count, uint8_t *out_idx);

#endif /* HEMOPULSE_MOCK_PLATFORM_H */
