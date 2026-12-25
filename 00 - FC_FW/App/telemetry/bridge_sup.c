/**
 * @file  bridge_sup.c
 * @brief Supervision of the BLE bridge (see bridge_sup.h).
 */
#include "bridge_sup.h"
#include <string.h>

/* ------------------------------------------------------------ flight MCU */
static void pulse(bsup_t *s, uint32_t now)
{
    s->pulse_ms = now;
    s->in_reset = 1u;
    s->seen = 0u;
}

void bsup_init(bsup_t *s, uint32_t now)
{
    memset(s, 0, sizeof *s);
    pulse(s, now);
}

uint8_t bsup_healthy(const bsup_t *s, uint32_t now)
{
    return (uint8_t)(!s->in_reset && s->seen && (now - s->seen_ms) <= BSUP_LOST_MS);
}

uint8_t bsup_step(bsup_t *s, uint32_t status_seq, uint32_t now)
{
    if (s->in_reset) {
        s->seen_seq = status_seq;                       /* a STATUS from before the reset does not count */
        if ((now - s->pulse_ms) >= BSUP_PULSE_MS) s->in_reset = 0u;
        return s->in_reset;
    }
    if (status_seq != s->seen_seq) {
        s->seen_seq = status_seq;
        s->seen_ms = now;
        s->seen = 1u;
    }
    if (!bsup_healthy(s, now) && (now - s->pulse_ms) >= BSUP_PERIOD_MS) {
        if (s->resets < 0xFFFFu) s->resets++;
        pulse(s, now);
    }
    return s->in_reset;
}

/* ------------------------------------------------------------ bridge */
void blive_init(blive_t *l) { memset(l, 0, sizeof *l); }
void blive_ble(blive_t *l, uint32_t now)  { l->ble_ms = now;  l->ble_ever = 1u; }
void blive_cpu2(blive_t *l, uint32_t now) { l->cpu2_ms = now; l->cpu2_ever = 1u; }

static uint8_t recent(uint32_t t, uint32_t now)
{
    const uint32_t a = now - t;
    return (uint8_t)(a <= BLIVE_MS || a > 0x80000000u);     /* stamped just after 'now' was read: recent */
}

uint8_t blive_ok(const blive_t *l, uint32_t now)
{
    return (uint8_t)(l->ble_ever && l->cpu2_ever && recent(l->ble_ms, now) && recent(l->cpu2_ms, now));
}
