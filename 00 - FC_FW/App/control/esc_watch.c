/**
 * @file  esc_watch.c
 * @brief One of the two ESCs has stopped in flight (see esc_watch.h).
 */
#include "esc_watch.h"
#include <math.h>
#include <string.h>

void ew_reset(ew_t *w) { memset(w, 0, sizeof *w); }

static void low_pass(float *y, float x, float tau, uint32_t dt_ms)
{
    const float dt = 1e-3f * (float)dt_ms;
    *y += (x - *y) * dt / (tau + dt);
}

/* one sample of the two currents; a NAN fails every comparison */
static void current(ew_t *w, const float amps[2])
{
    for (unsigned e = 0; e < 2u; ++e) {
        const float other = amps[1u - e];
        const uint8_t gone = (uint8_t)(other >= EW_MIN_A && amps[e] < EW_GONE * other);
        w->low[e] = gone ? (uint8_t)(w->low[e] < 255u ? w->low[e] + 1u : 255u) : 0u;
        if (other >= EW_MIN_A && amps[e] >= EW_SHARE * other) w->seen_ms[e] = EW_SEEN_MS;
    }
}

static void current_age(ew_t *w, uint8_t fresh, uint32_t dt)
{
    w->old_ms = fresh ? 0u : w->old_ms + dt;
    for (unsigned e = 0; e < 2u; ++e) {
        w->seen_ms[e] = w->seen_ms[e] > dt ? w->seen_ms[e] - dt : 0u;
        if (w->old_ms > EW_OLD_MS) w->low[e] = 0u;
    }
}

/* the thrust that is there against the one commanded, both in g */
static void thrust(ew_t *w, const ew_in_t *in, uint32_t dt)
{
    if (!w->running) { w->thr_lp = in->thrust; w->f_lp = in->f_g; w->running = 1u; }
    low_pass(&w->thr_lp, in->thrust, EW_MOTOR_TAU, dt);
    low_pass(&w->f_lp, in->f_g, EW_FORCE_TAU, dt);
    const uint8_t weak = (uint8_t)(w->thr_lp > EW_MIN_THR_K * in->hover && w->f_lp * in->hover < EW_WEAK_K * w->thr_lp);
    w->weak_ms = weak ? w->weak_ms + dt : 0u;
}

int8_t ew_step(ew_t *w, const ew_in_t *in, uint32_t dt)
{
    if (!in->judge) { ew_reset(w); return -1; }
    current_age(w, in->fresh, dt);
    if (in->fresh) current(w, in->amps);
    thrust(w, in, dt);
    if (w->weak_ms < EW_WEAK_MS) return -1;
    for (int8_t e = 0; e < 2; ++e) if (w->low[e] >= EW_LOW_N && w->seen_ms[e]) return e;
    return -1;
}
