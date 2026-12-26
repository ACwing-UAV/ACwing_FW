/**
 * @file  spin_watch.c
 * @brief A motor that does not turn, an ESC that is too hot (see spin_watch.h).
 */
#include "spin_watch.h"
#include <string.h>

void spw_reset(spw_t *w) { memset(w, 0, sizeof *w); }

/* the fastest of the other motors that are asked for thrust */
static uint32_t fastest_other(const spw_in_t *in, uint8_t me)
{
    uint32_t top = 0u;
    for (uint8_t i = 0; i < in->n; ++i)
        if (i != me && (in->on & in->known & (1u << i)) && in->v[i].erpm > top) top = in->v[i].erpm;
    return top;
}

static uint8_t slow(const spw_in_t *in, uint8_t i)
{
    const uint32_t e = in->v[i].erpm;
    return (uint8_t)(e == 0u || (float)e < SPW_RATIO * (float)fastest_other(in, i));
}

/* 1 = this motor has just been found stopped */
static uint8_t stopped(spw_t *w, const spw_in_t *in, uint8_t i, uint8_t fresh, uint32_t dt)
{
    if (!(in->on & (1u << i))) { w->on_ms[i] = 0u; w->low[i] = 0u; return 0u; }
    if (w->on_ms[i] < SPW_START_MS) { w->on_ms[i] = (uint16_t)(w->on_ms[i] + (dt < SPW_START_MS ? dt : SPW_START_MS)); return 0u; }
    if (!(in->known & (1u << i))) { w->low[i] = 0u; return 0u; }
    if (!fresh) return 0u;
    if (!slow(in, i)) { w->low[i] = 0u; return 0u; }
    if (w->low[i] < SPW_LOW_N) w->low[i]++;
    if (w->low[i] < SPW_LOW_N || (w->told & (1u << i))) return 0u;
    w->told |= (uint8_t)(1u << i);
    return 1u;
}

/* 1 = this ESC has just become hot */
static uint8_t hot(spw_t *w, int8_t temp_c, uint8_t i)
{
    const uint8_t bit = (uint8_t)(1u << i);
    if (temp_c < SPW_COOL_C) w->hot &= (uint8_t)~bit;
    if (temp_c < SPW_HOT_C || (w->hot & bit)) return 0u;
    w->hot |= bit;
    return 1u;
}

spw_news_t spw_step(spw_t *w, const spw_in_t *in, uint32_t dt)
{
    spw_news_t r = { 0u, 0u };
    for (uint8_t i = 0; i < in->n && i < SPW_MOTORS; ++i) {
        const uint8_t known = (uint8_t)((in->known >> i) & 1u);
        const uint8_t fresh = (uint8_t)(known && in->v[i].ms != w->ms[i]);
        if (fresh) w->ms[i] = in->v[i].ms;
        if (stopped(w, in, i, fresh, dt)) r.stopped |= (uint8_t)(1u << i);
        if (fresh && hot(w, in->v[i].temp_c, i)) r.hot |= (uint8_t)(1u << i);
    }
    return r;
}
