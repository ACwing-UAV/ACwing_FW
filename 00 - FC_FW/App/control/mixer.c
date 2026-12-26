/**
 * @file  mixer.c
 * @brief Mixer (see mixer.h).
 */
#include "mixer.h"
#include <math.h>
#include <string.h>

static const ml_layout_t *layout_of(const mixer_cfg_t *cfg) { return cfg->layout ? cfg->layout : ml_get(ML_QUAD_X); }

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

static float batt_k(float v_cell) { return (v_cell > 2.5f) ? MIXER_VREF / clampf(v_cell, 3.0f, 4.35f) : 1.0f; }

float mixer_ceiling(const mixer_cfg_t *cfg, float v_cell)
{
    const float k = batt_k(v_cell), theta = clampf(cfg->theta, 0.0f, 1.0f);
    const float u = clampf(cfg->max, 0.0f, 1.0f) / (k > 1.0f ? k : 1.0f);
    return theta * u * u + (1.0f - theta) * u;
}

void mixer_direct(const float *thrust, float v_cell, const mixer_cfg_t *cfg, mixer_out_t *o)
{
    const unsigned n = layout_of(cfg)->n;
    memset(o, 0, sizeof *o);
    o->batt_k = batt_k(v_cell);
    const float top = mixer_ceiling(cfg, v_cell);
    float sum = 0.0f;
    for (unsigned i = 0; i < n; ++i) {
        const float t = clampf(thrust[i], 0.0f, top);
        o->t[i] = t; sum += t;
        o->duty[i] = clampf(mixer_curve_inv(t, cfg->theta) * o->batt_k, 0.0f, 1.0f);
    }
    o->collective = sum / (float)n;
}

float mixer_curve_inv(float t, float theta)
{
    t = clampf(t, 0.0f, 1.0f);
    theta = clampf(theta, 0.0f, 1.0f);
    if (theta < 1e-4f) return t;
    const float b = 1.0f - theta;
    return (-b + sqrtf(b * b + 4.0f * theta * t)) / (2.0f * theta);
}

void mixer_run(float collective, const float torque[3], float v_cell, const mixer_cfg_t *cfg, mixer_out_t *o)
{
    const ml_layout_t *l = layout_of(cfg);
    const unsigned n = l->n;
    memset(o, 0, sizeof *o);
    const float idle = clampf(cfg->idle, 0.0f, 0.3f);
    const float top = mixer_ceiling(cfg, v_cell);
    const float room = (top > idle) ? top - idle : 0.0f;   /* the span every motor can use */
    float rp[MIXER_MOTORS], yw[MIXER_MOTORS];
    float rmin = 0.0f, rmax = 0.0f, ymin = 0.0f, ymax = 0.0f;
    for (unsigned i = 0; i < n; ++i) {
        rp[i] = torque[0] * l->r[i] + torque[1] * l->p[i];
        yw[i] = torque[2] * l->y[i];
        if (l->y[i] < ymin) ymin = l->y[i];
        if (l->y[i] > ymax) ymax = l->y[i];
        if (rp[i] < rmin) rmin = rp[i];
        if (rp[i] > rmax) rmax = rp[i];
    }
    /* 1. roll / pitch alone must fit in the span */
    float span = rmax - rmin;
    if (span > room) {
        const float k = room / span;
        for (unsigned i = 0; i < n; ++i) rp[i] *= k;
        rmin *= k; rmax *= k;
        span = room;
        o->sat_rp = 1u;
    }
    /* 2. yaw gets the room left: a k <= 1 with the span of rp + k*yw within room */
    float mmin = 1e9f, mmax = -1e9f, k = 1.0f;
    for (int it = 0; it < 2; ++it) {
        mmin = 1e9f; mmax = -1e9f;
        for (unsigned i = 0; i < n; ++i) {
            const float m = rp[i] + k * yw[i];
            if (m < mmin) mmin = m;
            if (m > mmax) mmax = m;
        }
        if (mmax - mmin <= room + 1e-6f) break;
        /* the span of a sum is at most the sum of the spans: safe for every layout */
        const float ys = fabsf(torque[2]) * (ymax - ymin);
        k = (ys > 1e-9f) ? clampf((room - span) / ys, 0.0f, 1.0f) : 0.0f;
        o->sat_yaw = 1u;
    }
    /* 3. collective: every motor in [idle, top] */
    float T = collective;
    const float lo = idle - mmin, hi = top - mmax;
    if (T < lo) { T = lo; o->sat_col = 1u; }
    if (T > hi) { T = hi; o->sat_col = 1u; }
    o->collective = T;
    /* 4. thrust curve and battery */
    const float bk = batt_k(v_cell);
    o->batt_k = bk;
    for (unsigned i = 0; i < n; ++i) {
        const float t = clampf(T + rp[i] + k * yw[i], 0.0f, top);
        o->t[i] = t;
        o->duty[i] = clampf(mixer_curve_inv(t, cfg->theta) * bk, 0.0f, 1.0f);
    }
}
