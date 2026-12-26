/**
 * @file  compass_sel.c
 * @brief See compass_sel.h.
 */
#include "compass_sel.h"
#include "so3.h"
#include <math.h>
#include <string.h>

#define R2D 57.29578f

static void compare_restart(csel_t *c)
{
    c->cc = c->ss = c->n[CSEL_FC] = c->n[CSEL_GPS] = 0.0f;
    c->count = 0u;
    c->agree = 0u;
}

void csel_init(csel_t *c, const float *fc_map, const float *gps_map, uint8_t no_fc)
{
    memset(c, 0, sizeof *c);
    c->d[CSEL_FC].map = fc_map;
    c->d[CSEL_GPS].map = gps_map;
    c->optional = no_fc;
    c->src = no_fc ? CSEL_NONE : CSEL_FC;
    c->was = CSEL_NONE;
    c->gain = 1.0f;
}

void csel_set_cal(csel_t *c, unsigned which, const cal_compass_t *cal, uint8_t calibrated)
{
    c->d[which].cal = *cal;
    c->d[which].calibrated = calibrated;
    compare_restart(c);
}

/* ================================================================ samples */
void csel_sample(csel_t *c, unsigned which, const float s[3], uint32_t now)
{
    csel_dev_t *const d = &c->d[which];
    const float *const M = d->map;
    if (!(vec3_norm(s) >= CSEL_DEAD_UT)) return;
    for (int i = 0; i < 3; ++i) {
        const float k = (d->cal.scale[i] > 0.0f) ? d->cal.scale[i] : 1.0f;
        d->raw[i] = M[3*i] * s[0] + M[3*i + 1] * s[1] + M[3*i + 2] * s[2];
        d->m[i] = k * (d->raw[i] - d->cal.hi[i]);
    }
    if (!csel_measures(c, which, now)) d->since = now;
    d->last = now;
    d->seen = d->fresh = 1u;
}

uint8_t csel_measures(const csel_t *c, unsigned which, uint32_t now)
{
    return (uint8_t)(which < CSEL_N && c->d[which].seen && now - c->d[which].last < CSEL_LOST_MS);
}

/* ================================================================ comparison */
static float ratio(const csel_t *c)                  /* field of the GPS compass / field of the FC compass */
{
    return c->n[CSEL_FC] > 1e-3f ? c->n[CSEL_GPS] / c->n[CSEL_FC] : 0.0f;
}

static float angle(const csel_t *c) { return atan2f(c->ss, c->cc); }

static void judge(csel_t *c)
{
    const float a = fabsf(angle(c)) * R2D, g = ratio(c);
    if (a > CSEL_DIFFER_DEG || g > CSEL_GAIN_MAX || g * CSEL_GAIN_MAX < 1.0f) c->agree = 0u;
    else if (a < CSEL_AGREE_DEG) c->agree = 1u;
}

void csel_compare(csel_t *c, float spin, uint32_t now)
{
    const csel_dev_t *const f = &c->d[CSEL_FC], *const g = &c->d[CSEL_GPS];
    if (!f->seen || now - f->last > CSEL_PAIR_MS || spin > CSEL_SPIN_RADS) return;
    const float *const a = f->m, *const b = g->m;            /* the plane of the board: x, y */
    const float h2 = CSEL_HORIZ_MIN * CSEL_HORIZ_MIN;
    if (a[0]*a[0] + a[1]*a[1] < h2 || b[0]*b[0] + b[1]*b[1] < h2) return;
    if (c->count < 0xFFFFu) c->count++;
    const float first = 1.0f / (float)c->count, k = first > CSEL_CMP_GAIN ? first : CSEL_CMP_GAIN;
    c->cc += k * (a[0]*b[0] + a[1]*b[1] - c->cc);
    c->ss += k * (a[0]*b[1] - a[1]*b[0] - c->ss);
    c->n[CSEL_FC] += k * (vec3_norm(a) - c->n[CSEL_FC]);
    c->n[CSEL_GPS] += k * (vec3_norm(b) - c->n[CSEL_GPS]);
    judge(c);
}

static uint8_t compared(const csel_t *c) { return (uint8_t)(c->count >= CSEL_CMP_MIN); }

uint8_t csel_diff_deg(const csel_t *c, float *deg)
{
    *deg = compared(c) ? angle(c) * R2D : 0.0f;
    return compared(c);
}

uint8_t csel_differ(const csel_t *c) { return (uint8_t)(compared(c) && !c->agree); }

/* ================================================================ choice */
static uint8_t may_choose(const csel_t *c, unsigned k, uint32_t now)
{
    return (uint8_t)(csel_measures(c, k, now) && (k == c->src || now - c->d[k].since >= CSEL_STEADY_MS));
}

static uint8_t choose(const csel_t *c, uint8_t gps_first, uint32_t now)
{
    const uint8_t order[2] = { gps_first ? CSEL_GPS : CSEL_FC, gps_first ? CSEL_FC : CSEL_GPS };
    for (int i = 0; i < 2; ++i) if (c->d[order[i]].calibrated && may_choose(c, order[i], now)) return order[i];
    for (int i = 0; i < 2; ++i) if (may_choose(c, order[i], now)) return order[i];
    return CSEL_NONE;
}

static csel_act_t on_the_ground(csel_t *c, uint8_t gps_first, uint32_t now)
{
    const uint8_t want = choose(c, gps_first, now);
    if (want == CSEL_NONE && !c->optional) return CSEL_KEEP;      /* it waits for the one it had */
    if (want == c->src && !c->aligned) return CSEL_KEEP;
    c->src = want;
    c->was = CSEL_NONE;
    c->aligned = 0u;
    return CSEL_RESTART;
}

static csel_act_t in_flight(csel_t *c, uint32_t now)
{
    if (c->src == CSEL_NONE) {
        if (c->was == CSEL_NONE || !csel_measures(c, c->was, now) || now - c->d[c->was].since < CSEL_STEADY_MS) return CSEL_KEEP;
        c->src = c->was;
        c->was = CSEL_NONE;
        return CSEL_BACK;
    }
    if (csel_measures(c, c->src, now)) return CSEL_KEEP;
    const uint8_t other = (uint8_t)(CSEL_GPS - c->src);
    if (!c->aligned && compared(c) && c->agree && c->d[other].calibrated && csel_measures(c, other, now)) {
        const uint8_t to_fc = (uint8_t)(other == CSEL_FC);
        c->yaw  = to_fc ? angle(c) : -angle(c);
        c->gain = to_fc ? ratio(c) : 1.0f / ratio(c);
        c->src = other;
        c->aligned = 1u;
        return CSEL_FALLBACK;
    }
    c->was = c->src;
    c->src = CSEL_NONE;
    return CSEL_LOST;
}

csel_act_t csel_step(csel_t *c, uint8_t gps_first, uint8_t armed, uint32_t now)
{
    return armed ? in_flight(c, now) : on_the_ground(c, gps_first, now);
}
