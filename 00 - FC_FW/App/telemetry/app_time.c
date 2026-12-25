/**
 * @file  app_time.c
 * @brief How late a frame of the app is (see app_time.h).
 */
#include "app_time.h"
#include <string.h>

void apt_reset(apt_t *a) { memset(a, 0, sizeof *a); }

/* time between the arrivals; the clock of the caller never goes back, a step back counts as 0 */
static uint32_t since(uint32_t now, uint32_t then)
{
    const uint32_t d = now - then;
    return (d > 0x80000000u) ? 0u : d;
}

/* time between the making of the two frames, modulo APT_WRAP_MS */
static uint32_t made_after(uint8_t code, uint8_t before)
{
    return ((uint32_t)code + APT_STEPS - before) % APT_STEPS * APT_STEP_MS;
}

/* the reference follows the drift of the clocks: 'late' shrinks slowly */
static uint32_t less_drift(apt_t *a, uint32_t late, uint32_t dt)
{
    a->drift += dt;
    const uint32_t ms = a->drift / APT_DRIFT_DIV;
    a->drift %= APT_DRIFT_DIV;
    return (late > ms) ? late - ms : 0u;
}

/* new delay = old one + time between the arrivals - time between the frames */
static uint32_t next_late(uint32_t late, uint32_t dt, uint32_t made)
{
    if (late + dt <= made) return 0u;             /* the fastest so far: the new reference */
    const uint32_t l = (late + dt - made) % APT_WRAP_MS;
    return (l > APT_WRAP_MS - APT_EDGE_MS) ? 0u : l;
}

static uint32_t relearn(apt_t *a, uint32_t late, uint32_t now, uint8_t allowed)
{
    const uint8_t old = (uint8_t)(late > APT_OLD_MS);
    if (old && !a->old) a->old_ms = now;
    a->old = old;
    if (!old || !allowed || since(now, a->old_ms) < APT_RELEARN_MS) return late;
    a->old = 0u;
    return 0u;
}

uint32_t apt_late(apt_t *a, uint8_t code, uint32_t now_ms, uint8_t may_relearn)
{
    if (code == 0u) return 0u;
    uint32_t late = 0u;
    if (a->have) {
        const uint32_t dt = since(now_ms, a->at_ms);
        late = less_drift(a, next_late(a->late_ms, dt, made_after(code, a->code)), dt);
        late = relearn(a, late, now_ms, may_relearn);
    }
    a->have = 1u;
    a->code = code;
    a->at_ms = now_ms;
    a->late_ms = late;
    return late;
}
