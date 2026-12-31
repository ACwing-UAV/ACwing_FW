/**
 * @file  latest.h
 * @brief The latest value of one writer, for readers of any priority.
 *
 * Two copies: the writer fills the one that nobody is told about, then points to it. A reader that interrupts the writer
 * finds the previous value, whole. With a single copy and a counter it found "being written" and nothing to read, and could
 * not wait either, because the writer runs only after it: the flight core took that for a radio that had gone.
 * A reader that is interrupted by the writer copies again.
 */
#ifndef LATEST_H
#define LATEST_H

#include "spsc.h"

typedef struct {
    volatile uint32_t n;         /**< values written so far; the last one is in copy n & 1 */
    uint32_t          size;
    uint8_t          *buf;
} latest_t;

#define LATEST_DEFINE(name, type)                                           \
    static _Alignas(8) uint8_t name##_buf[2u * sizeof(type)];               \
    static latest_t name = { 0u, sizeof(type), name##_buf }

/** Back to "never written". Only while nobody reads. */
static inline void latest_reset(latest_t *l) { l->n = 0u; memset(l->buf, 0, 2u * l->size); }

static inline void latest_put(latest_t *l, const void *v)
{
    const uint32_t n = l->n + 1u;
    memcpy(&l->buf[(n & 1u) * l->size], v, l->size);
    SPSC_BARRIER();
    l->n = n;
    SPSC_BARRIER();
}

/** @return 0 = nothing written yet, and *v is all zero. */
static inline uint32_t latest_get(const latest_t *l, void *v)
{
    uint32_t n;
    do {
        n = l->n;
        SPSC_BARRIER();
        memcpy(v, &l->buf[(n & 1u) * l->size], l->size);
        SPSC_BARRIER();
    } while (l->n != n);
    return n;
}

#endif /* LATEST_H */
