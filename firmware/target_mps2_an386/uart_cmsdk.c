#include "uart_cmsdk.h"

/* QEMU MPS2-AN386 CMSDK APB UART0 registers. */
#define UART0_BASE      0x40004000u
#define UART0_DATA      (*(volatile uint32_t *)(UART0_BASE + 0x00u))
#define UART0_STATE     (*(volatile uint32_t *)(UART0_BASE + 0x04u))
#define UART0_CTRL      (*(volatile uint32_t *)(UART0_BASE + 0x08u))
#define UART0_BAUDDIV   (*(volatile uint32_t *)(UART0_BASE + 0x10u))

void uart0_init(void) {
    UART0_CTRL = 0u;
    UART0_BAUDDIV = 217u; /* ~115200 baud @ 25 MHz */
    UART0_CTRL = 1u;      /* TX enable */
}

void uart0_putc(char c) {
    while ((UART0_STATE & 1u) != 0u) {
    }
    UART0_DATA = (uint32_t)(uint8_t)c;
}

void uart0_puts(const char *s) {
    while (*s != '\0') {
        uart0_putc(*s++);
    }
}

void uart0_put_u32(uint32_t v) {
    char buf[11];
    uint32_t idx = 0u;
    if (v == 0u) {
        uart0_putc('0');
        return;
    }
    while (v > 0u) {
        buf[idx++] = (char)('0' + (v % 10u));
        v /= 10u;
    }
    while (idx > 0u) {
        uart0_putc(buf[--idx]);
    }
}

void uart0_put_i32(int32_t v) {
    uint32_t mag;
    if (v < 0) {
        uart0_putc('-');
        mag = (uint32_t)(-(v + 1)) + 1u;
    } else {
        mag = (uint32_t)v;
    }
    uart0_put_u32(mag);
}

void uart0_put_hex8(uint8_t v) {
    static const char HEX[] = "0123456789ABCDEF";
    uart0_putc(HEX[(v >> 4) & 0xFu]);
    uart0_putc(HEX[v & 0xFu]);
}

uint32_t uart0_write_nonblock(const uint8_t *data, uint32_t len, void *ctx) {
    uint32_t i;
    (void)ctx;
    for (i = 0u; i < len; ++i) {
        if ((UART0_STATE & 1u) != 0u) {
            return i; /* Non-blocking: return bytes accepted immediately. */
        }
        UART0_DATA = (uint32_t)data[i];
    }
    return len;
}
