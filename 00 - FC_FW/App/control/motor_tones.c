/**
 * @file  motor_tones.c
 * @brief Which tone the motors play on the ground (see motor_tones.h).
 */
#include "motor_tones.h"

enum { WHY_NONE = 0, WHY_FIND, WHY_LOST, WHY_REFUSED, WHY_MOTOR, WHY_BATT };

static uint8_t reason(const mtn_in_t *in)
{
    if (in->find)    return WHY_FIND;
    if (in->lost)    return WHY_LOST;
    if (in->refused) return WHY_REFUSED;
    if (in->motors)  return WHY_MOTOR;
    return in->batt ? WHY_BATT : WHY_NONE;
}

static uint8_t due(const mtn_t *m, uint8_t why, uint32_t now)
{
    if (!m->why || why == WHY_REFUSED) return 1u;
    const uint32_t age = now - m->ms;
    if (why != m->why) return (uint8_t)(why == WHY_FIND || age >= MTN_GAP_MS);
    return (uint8_t)(age >= ((why == WHY_FIND || why == WHY_LOST) ? MTN_SIREN_MS : MTN_WARN_MS));
}

/* the faulty motor after the last one, 1..8 */
static uint8_t next_motor(uint8_t mask, uint8_t last)
{
    for (uint8_t k = 0u; k < 8u; ++k) {
        const uint8_t i = (uint8_t)((last + k) % 8u);
        if (mask & (1u << i)) return (uint8_t)(i + 1u);
    }
    return 0u;
}

mtn_out_t mtn_step(const mtn_t *m, const mtn_in_t *in, uint32_t now)
{
    const uint8_t why = reason(in);
    mtn_out_t o = { MTN_NONE, 0u, why };
    if (!why || !due(m, why, now)) return o;
    o.tone = (why == WHY_FIND || why == WHY_LOST) ? MTN_SIREN : MTN_FALL;
    if (why == WHY_MOTOR) o.motor = next_motor(in->motors, m->motor);
    return o;
}

void mtn_played(mtn_t *m, const mtn_out_t *o, uint32_t now)
{
    m->why = o->why;
    m->ms = now;
    if (o->motor) m->motor = o->motor;
}
