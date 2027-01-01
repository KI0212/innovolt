#ifndef HEMOPULSE_Q16_H
#define HEMOPULSE_Q16_H

#include <stdint.h>

/* Signed Q16.16 fixed-point representation: [-32768.0, +32767.99998474]. */
typedef int32_t q16_16_t;

#define Q16_SHIFT     16
#define Q16_ONE       ((q16_16_t)65536)
#define Q16_HALF      ((q16_16_t)32768)
#define Q16_MAX       ((q16_16_t)2147483647)
#define Q16_MIN       ((q16_16_t)(-2147483647 - 1))

static inline q16_16_t q16_from_int(int32_t x) {
    if (x > 32767) {
        return Q16_MAX;
    }
    if (x < -32768) {
        return Q16_MIN;
    }
    return (q16_16_t)((uint32_t)x << Q16_SHIFT);
}

static inline int32_t q16_to_int_trunc(q16_16_t x) {
    return x / Q16_ONE;
}

static inline q16_16_t q16_abs(q16_16_t x) {
    if (x == Q16_MIN) {
        return Q16_MAX;
    }
    return (x < 0) ? (q16_16_t)(-x) : x;
}

static inline q16_16_t q16_sat_i64(int64_t x) {
    if (x > (int64_t)Q16_MAX) {
        return Q16_MAX;
    }
    if (x < (int64_t)Q16_MIN) {
        return Q16_MIN;
    }
    return (q16_16_t)x;
}

static inline q16_16_t q16_add_sat(q16_16_t a, q16_16_t b) {
    return q16_sat_i64((int64_t)a + (int64_t)b);
}

static inline q16_16_t q16_sub_sat(q16_16_t a, q16_16_t b) {
    return q16_sat_i64((int64_t)a - (int64_t)b);
}

/* Uses 32x32->64 integer multiply (single-cycle SMULL on Cortex-M4); zero float. */
static inline q16_16_t q16_mul_sat(q16_16_t a, q16_16_t b) {
    int64_t prod = (int64_t)a * (int64_t)b;
    return q16_sat_i64(prod >> Q16_SHIFT);
}

/* Saturating Q16.16 division: (a / b) in Q16.16. */
q16_16_t q16_div_sat(q16_16_t a, q16_16_t b);

/* Ratio of two unsigned 32-bit integers returned directly in Q16.16. */
q16_16_t q16_ratio_u32(uint32_t num, uint32_t den);

/* Exact unsigned 64-by-32 integer division (zero __aeabi_uldivmod dependency).
 * Used strictly on cold snapshot/index paths (1x per ~100 ms). */
uint64_t hp_udiv64_u32(uint64_t num, uint32_t den);

/* Exact integer floor square root for uint64_t (zero float, deterministic). */
uint32_t hp_isqrt_u64(uint64_t n);

#endif /* HEMOPULSE_Q16_H */
