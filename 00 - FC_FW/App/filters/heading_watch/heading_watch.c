/**
 * @file  heading_watch.c
 */
#include "heading_watch.h"
#include <math.h>
#include <string.h>

void hw_reset(heading_watch_t *w) { memset(w, 0, sizeof *w); }

static uint8_t enough(const heading_watch_t *w)
{
    return (uint8_t)(w->uu > HW_ENOUGH && w->zz > HW_ENOUGH &&
                     w->c * w->c + w->s * w->s > HW_ALIKE * HW_ALIKE * w->uu * w->zz);
}

float hw_error(const heading_watch_t *w) { return enough(w) ? atan2f(w->s, w->c) : 0.0f; }

uint8_t hw_step(heading_watch_t *w, const float z[2], const float u[2])
{
    if (w->n == HW_STEPS) {
        const float dz[2] = { z[0] - w->z[w->at][0], z[1] - w->z[w->at][1] };
        const float du[2] = { u[0] - w->u[w->at][0], u[1] - w->u[w->at][1] };
        w->c  = HW_FADE * w->c  + dz[0] * du[0] + dz[1] * du[1];
        w->s  = HW_FADE * w->s  + dz[0] * du[1] - dz[1] * du[0];         /* angle from z to u */
        w->zz = HW_FADE * w->zz + dz[0] * dz[0] + dz[1] * dz[1];
        w->uu = HW_FADE * w->uu + du[0] * du[0] + du[1] * du[1];
        if (fabsf(hw_error(w)) > HW_LIMIT) w->bad = 1u;
    } else w->n++;
    memcpy(w->z[w->at], z, sizeof w->z[0]);
    memcpy(w->u[w->at], u, sizeof w->u[0]);
    w->at = (uint8_t)((w->at + 1u) % HW_STEPS);
    return w->bad;
}
