#include "q16.h"

static uint64_t udiv64_by_u64(uint64_t num, uint64_t den) {
    if (den == 0u) {
        return 0xFFFFFFFFFFFFFFFFull;
    }
    return num / den;
}

q16_16_t q16_div_sat(q16_16_t a, q16_16_t b) {
    if (b == 0) {
        return (a >= 0) ? Q16_MAX : Q16_MIN;
    }
    int neg = ((a < 0) ^ (b < 0));
    uint64_t ua = (a < 0) ? (uint64_t)(-(int64_t)a) : (uint64_t)a;
    uint64_t ub = (b < 0) ? (uint64_t)(-(int64_t)b) : (uint64_t)b;
    uint64_t shifted = ua << Q16_SHIFT;
    uint64_t q = udiv64_by_u64(shifted, ub);
    if (neg) {
        if (q >= (uint64_t)Q16_MAX + 1ull) {
            return Q16_MIN;
        }
        return (q16_16_t)(-(int64_t)q);
    }
    if (q > (uint64_t)Q16_MAX) {
        return Q16_MAX;
    }
    return (q16_16_t)q;
}

q16_16_t q16_ratio_u32(uint32_t num, uint32_t den) {
    if (den == 0u) {
        return Q16_MAX;
    }
    uint64_t q = ((uint64_t)num << Q16_SHIFT) / (uint64_t)den;
    if (q > (uint64_t)Q16_MAX) {
        return Q16_MAX;
    }
    return (q16_16_t)q;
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
