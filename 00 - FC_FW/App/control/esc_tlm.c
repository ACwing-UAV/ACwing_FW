/**
 * @file  esc_tlm.c
 * @brief Telemetry of a 4-in-1 ESC on its separate wire (see esc_tlm.h).
 */
#include "esc_tlm.h"
#include <string.h>

/* ------------------------------------------------------------ one answer */
static uint8_t crc8(const uint8_t *b, unsigned n)
{
    uint8_t c = 0u;
    while (n--) {
        c ^= *b++;
        for (int k = 0; k < 8; ++k) c = (uint8_t)((c & 0x80u) ? ((unsigned)c << 1) ^ 0x07u : (unsigned)c << 1);
    }
    return c;
}

static uint16_t be16(const uint8_t *b) { return (uint16_t)(((unsigned)b[0] << 8) | b[1]); }

uint8_t etl_decode(const uint8_t b[ETL_BYTES], esc_tlm_t *v)
{
    static const uint8_t zero[ETL_BYTES];
    if (crc8(b, ETL_BYTES - 1u) != b[ETL_BYTES - 1u] || !memcmp(b, zero, sizeof zero)) return 0u;
    v->temp_c = (int8_t)b[0];
    v->volts = 0.01f * be16(&b[1]);
    v->amps = 0.01f * be16(&b[3]);
    v->mah = be16(&b[5]);
    v->erpm = 100u * be16(&b[7]);
    return 1u;
}

/* ------------------------------------------------------------ the wire */
void etl_init(etl_t *l, uint8_t used)
{
    memset(l, 0, sizeof *l);
    l->used = used & (uint8_t)((1u << ETL_MOTORS) - 1u);
}

/* the question is over; t: the next one waits a slot from here */
static void close_slot(etl_t *l, uint32_t t)
{
    l->asked = 0u;
    l->n = 0u;
    l->t_ms = t;
}

static void answer(etl_t *l, uint32_t now)
{
    esc_tlm_t v;
    if (!etl_decode(l->b, &v)) {
        l->bad++;
        close_slot(l, now);
        return;
    }
    v.ms = now;
    v.wire = 0u;
    l->v[l->asked - 1u] = v;
    l->seen |= (uint8_t)(1u << (l->asked - 1u));
    l->good++;
    close_slot(l, l->t_ms);
}

void etl_feed(etl_t *l, const uint8_t *b, uint32_t n, uint32_t now)
{
    for (; n && l->asked; --n) {
        l->b[l->n++] = *b++;
        if (l->n == ETL_BYTES) answer(l, now);
    }
}

uint8_t etl_ask(etl_t *l, uint32_t now)
{
    if (!l->used) return 0u;
    if (l->asked) {
        if (now - l->t_ms < ETL_WAIT_MS) return 0u;
        l->missed++;
        close_slot(l, now);
        return 0u;
    }
    if (now - l->t_ms < ETL_SLOT_MS) return 0u;
    while (!(l->used & (1u << l->next))) l->next = (uint8_t)((l->next + 1u) % ETL_MOTORS);
    const uint8_t mask = (uint8_t)(1u << l->next);
    l->asked = (uint8_t)(l->next + 1u);
    l->next = (uint8_t)((l->next + 1u) % ETL_MOTORS);
    l->n = 0u;
    l->t_ms = now;
    return mask;
}

/* ------------------------------------------------------------ readers */
uint8_t etl_read(const etl_t *l, uint8_t ch, uint32_t now, esc_tlm_t *v)
{
    if (ch >= ETL_MOTORS || !(l->seen & (1u << ch))) return 0u;
    uint32_t before;
    do {                                        /* the writer came in between: again */
        before = l->good;
        __atomic_signal_fence(__ATOMIC_SEQ_CST);
        *v = l->v[ch];
        __atomic_signal_fence(__ATOMIC_SEQ_CST);
    } while (l->good != before);
    return (uint8_t)((int32_t)(now - v->ms) <= (int32_t)ETL_OLD_MS);
}

uint32_t etl_rpm(uint32_t erpm, uint32_t poles) { return poles >= 2u ? erpm / (poles / 2u) : erpm; }
