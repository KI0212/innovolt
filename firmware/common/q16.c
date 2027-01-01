#include "q16.h"

/* Pure 32-bit unsigned Q16.16 ratio (emits hardware UDIV on Cortex-M4, zero __aeabi_uldivmod).
 * Assumes den != 0. Returns magnitude in uint32_t; saturates to Q16_MAX if sat_max != 0. */
static uint32_t udiv_q16_u32(uint32_t num, uint32_t den) {
    uint32_t q_int;
    uint32_t rem;
    uint32_t hi;
    uint32_t r2;
    uint32_t lo;
    uint32_t frac;

    if (num <= 0xFFFFu) {
        return (num << Q16_SHIFT) / den;
    }

    q_int = num / den;
    if (q_int > 32767u) {
        return 0x80000000u; /* caller clamps to Q16_MAX or Q16_MIN */
    }

    rem = num - q_int * den;
    if (rem == 0u) {
        return (q_int << Q16_SHIFT);
    }

    /* Scale down only when den > 0x00FFFFFFu so (rem << 8) never overflows uint32_t. */
    while (den > 0x00FFFFFFu) {
        rem >>= 1;
        den >>= 1;
    }
    if (rem >= den) {
        frac = 0xFFFFu;
    } else {
        hi = (rem << 8) / den;
        r2 = (rem << 8) - hi * den;
        lo = (r2 << 8) / den;
        frac = (hi << 8) | lo;
    }
    return (q_int << Q16_SHIFT) | frac;
}

q16_16_t q16_div_sat(q16_16_t a, q16_16_t b) {
    int neg;
    uint32_t ua;
    uint32_t ub;
    uint32_t q;

    if (b == 0) {
        return (a >= 0) ? Q16_MAX : Q16_MIN;
    }
    neg = ((a < 0) ^ (b < 0));
    ua = (a < 0) ? (uint32_t)(-(int64_t)a) : (uint32_t)a;
    ub = (b < 0) ? (uint32_t)(-(int64_t)b) : (uint32_t)b;
    q = udiv_q16_u32(ua, ub);
    if (neg) {
        if (q >= (uint32_t)Q16_MAX + 1u) {
            return Q16_MIN;
        }
        return (q16_16_t)(-(int32_t)q);
    }
    if (q > (uint32_t)Q16_MAX) {
        return Q16_MAX;
    }
    return (q16_16_t)q;
}

q16_16_t q16_ratio_u32(uint32_t num, uint32_t den) {
    uint32_t q;
    if (den == 0u) {
        return Q16_MAX;
    }
    q = udiv_q16_u32(num, den);
    if (q > (uint32_t)Q16_MAX) {
        return Q16_MAX;
    }
    return (q16_16_t)q;
}

uint64_t hp_udiv64_u32(uint64_t num, uint32_t den) {
    uint64_t q = 0u;
    uint64_t r = 0u;
    int bit;
    if (den == 0u) {
        return 0xFFFFFFFFFFFFFFFFull;
    }
    if ((num >> 32) == 0u) {
        return (uint64_t)((uint32_t)num / den);
    }
    for (bit = 63; bit >= 0; --bit) {
        r = (r << 1) | ((num >> bit) & 1ull);
        if (r >= (uint64_t)den) {
            r -= (uint64_t)den;
            q |= (1ull << bit);
        }
    }
    return q;
}

uint32_t hp_isqrt_u64(uint64_t n) {
    uint64_t op = n;
    uint64_t res = 0u;
    uint64_t one = 1ull << 62;
    while (one > op) {
        one >>= 2;
    }
    while (one != 0u) {
        if (op >= res + one) {
            op -= res + one;
            res = (res >> 1) + one;
        } else {
            res >>= 1;
        }
        one >>= 2;
    }
    return (uint32_t)res;
}
