#ifndef HEMOPULSE_UART_CMSDK_H
#define HEMOPULSE_UART_CMSDK_H

#include <stdint.h>

void uart0_init(void);
void uart0_putc(char c);
void uart0_puts(const char *s);
void uart0_put_u32(uint32_t v);
void uart0_put_i32(int32_t v);
void uart0_put_hex8(uint8_t v);
uint32_t uart0_write_nonblock(const uint8_t *data, uint32_t len, void *ctx);

#endif /* HEMOPULSE_UART_CMSDK_H */
