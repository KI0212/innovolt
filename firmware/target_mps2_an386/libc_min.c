#include <stddef.h>
#include <stdint.h>

/* Minimal freestanding memory routines (avoids pulling in libc / soft-float). */
void *memset(void *dst, int val, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    while (n-- > 0u) {
        *p++ = (uint8_t)val;
    }
    return dst;
}

void *memcpy(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    while (n-- > 0u) {
        *d++ = *s++;
    }
    return dst;
}

void *memmove(void *dst, const void *src, size_t n) {
    uint8_t *d = (uint8_t *)dst;
    const uint8_t *s = (const uint8_t *)src;
    if (d < s) {
        while (n-- > 0u) {
            *d++ = *s++;
        }
    } else if (d > s) {
        d += n;
        s += n;
        while (n-- > 0u) {
            *--d = *--s;
        }
    }
    return dst;
}

int memcmp(const void *a, const void *b, size_t n) {
    const uint8_t *pa = (const uint8_t *)a;
    const uint8_t *pb = (const uint8_t *)b;
    while (n-- > 0u) {
        if (*pa != *pb) {
            return (int)(*pa) - (int)(*pb);
        }
        pa++;
        pb++;
    }
    return 0;
}
