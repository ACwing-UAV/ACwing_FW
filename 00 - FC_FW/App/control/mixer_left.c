/**
 * @file  mixer_left.c
 * @brief Mixer for the motors left after a fault (see mixer_left.h).
 */
#include "mixer_left.h"
#include <math.h>

typedef struct {
    unsigned     n;
    const float *c;                    /* part of the collective                  */
    float        lo[MIXER_MOTORS];     /* lowest thrust: idle, or 0 if it is stopped */
    float        top;
    float        t[MIXER_MOTORS];      /* so far, without the collective          */
} span_t;

static float at_most(float k, float slope, float room)      /* largest k with k * slope <= room */
{
    if (slope <= 1e-9f || k * slope <= room) return k;
    return room > 0.0f ? room / slope : 0.0f;
}

/* largest k in 0..1 for which t + k d still has a collective that keeps every motor in its limits */
static float fits(const span_t *s, const float *d)
{
    float k = 1.0f;
    for (unsigned i = 0; i < s->n; ++i) {
        if (s->c[i] <= 0.0f) {                                             /* no collective moves this one */
            k = at_most(k, -d[i], s->t[i] - s->lo[i]);
            k = at_most(k, d[i], s->top - s->t[i]);
            continue;
        }
        for (unsigned j = 0; j < s->n; ++j)                                /* i at its lowest, j at its highest */
            if (s->c[j] > 0.0f)
                k = at_most(k, s->c[i] * d[j] - s->c[j] * d[i], s->c[i] * (s->top - s->t[j]) - s->c[j] * (s->lo[i] - s->t[i]));
    }
    return k;
}

static uint8_t add(span_t *s, const float *d)
{
    const float k = fits(s, d);
    for (unsigned i = 0; i < s->n; ++i) s->t[i] += k * d[i];
    return (uint8_t)(k < 1.0f);
}

static float collective_in_range(const span_t *s, float T)
{
    float lo = 0.0f, hi = 1e9f;
    for (unsigned i = 0; i < s->n; ++i) {
        if (s->c[i] <= 0.0f) continue;
        lo = fmaxf(lo, (s->lo[i] - s->t[i]) / s->c[i]);
        hi = fminf(hi, (s->top - s->t[i]) / s->c[i]);
    }
    return fminf(fmaxf(T, lo), hi);
}

void mixer_run_left(float collective, const float torque[3], float v_cell, const mixer_cfg_t *cfg, const ml_left_t *left, mixer_out_t *o)
{
    const ml_layout_t *l = &left->layout;
    const float idle = fminf(fmaxf(cfg->idle, 0.0f), 0.3f);
    span_t s = { .n = l->n, .c = left->c, .top = mixer_ceiling(cfg, v_cell) };
    float rp[MIXER_MOTORS] = { 0.0f }, yw[MIXER_MOTORS] = { 0.0f }, t[MIXER_MOTORS];
    for (unsigned i = 0; i < s.n; ++i) {
        s.lo[i] = s.c[i] > 0.0f ? fminf(idle, s.top) : 0.0f;
        s.t[i] = 0.0f;
        rp[i] = torque[0] * l->r[i] + torque[1] * l->p[i];
        yw[i] = torque[2] * l->y[i];
    }
    const uint8_t cut_rp = add(&s, rp), cut_yaw = add(&s, yw);
    const float T = collective_in_range(&s, collective);
    for (unsigned i = 0; i < s.n; ++i) t[i] = T * s.c[i] + s.t[i];
    mixer_cfg_t c = *cfg;
    c.layout = l;
    mixer_direct(t, v_cell, &c, o);                                        /* thrust curve and battery */
    o->collective = T;
    o->sat_rp = cut_rp; o->sat_yaw = cut_yaw; o->sat_col = (uint8_t)(T != collective);
}
