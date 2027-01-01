#ifndef HEMOPULSE_SPSC_RING_H
#define HEMOPULSE_SPSC_RING_H

#include <stdint.h>

/* Lock-free Single-Producer / Single-Consumer ring buffer descriptor.
 * Capacity must be a power of two. Safe across preemptive RTOS priorities
 * with no shared mutexes (zero priority inversion).
 */
#define HP_DEFINE_SPSC_RING(NAME, ELEM_T, CAP)                                 \
    typedef struct {                                                           \
        ELEM_T buf[CAP];                                                       \
        volatile uint32_t head;                                                \
        volatile uint32_t tail;                                                \
    } NAME;                                                                    \
    static inline void NAME##_init(NAME *r) {                                  \
        __atomic_store_n(&r->head, 0u, __ATOMIC_RELAXED);                      \
        __atomic_store_n(&r->tail, 0u, __ATOMIC_RELAXED);                      \
    }                                                                          \
    static inline void NAME##_drain(NAME *r) {                                 \
        uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);              \
        __atomic_store_n(&r->tail, h, __ATOMIC_RELEASE);                       \
    }                                                                          \
    static inline uint32_t NAME##_count(const NAME *r) {                       \
        uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);              \
        uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);              \
        return (h - t);                                                        \
    }                                                                          \
    static inline int NAME##_push(NAME *r, const ELEM_T *item) {               \
        uint32_t h = __atomic_load_n(&r->head, __ATOMIC_RELAXED);              \
        uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_ACQUIRE);              \
        if ((h - t) >= (uint32_t)(CAP)) {                                      \
            return 0;                                                          \
        }                                                                      \
        r->buf[h & ((uint32_t)(CAP) - 1u)] = *item;                            \
        __atomic_store_n(&r->head, h + 1u, __ATOMIC_RELEASE);                  \
        return 1;                                                              \
    }                                                                          \
    static inline int NAME##_pop(NAME *r, ELEM_T *out) {                       \
        uint32_t t = __atomic_load_n(&r->tail, __ATOMIC_RELAXED);              \
        uint32_t h = __atomic_load_n(&r->head, __ATOMIC_ACQUIRE);              \
        if (h == t) {                                                          \
            return 0;                                                          \
        }                                                                      \
        *out = r->buf[t & ((uint32_t)(CAP) - 1u)];                             \
        __atomic_store_n(&r->tail, t + 1u, __ATOMIC_RELEASE);                  \
        return 1;                                                              \
    }

#endif /* HEMOPULSE_SPSC_RING_H */
