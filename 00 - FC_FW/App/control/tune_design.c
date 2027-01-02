/**
 * @file  tune_design.c
 * @brief see tune_design.h
 */
#include "tune_design.h"
#include <math.h>

#define PI_F      3.14159265f
#define W_LOW     1.5f
#define W_HIGH    700.0f
#define W_NOISE   200.0f                     /* above it only noise comes back */
#define N_D       8                          /* ratios D / P that are tried    */
#define N_HALVE   16
#define ATT_P_MAX 12.0f
#define ATT_HOLD  0.0021f                    /* s: half a period of the tilt loop, 240 Hz */

static const float k_rate_p_min = 0.002f;    /* the ranges of the parameters */
static const float k_att_p_min  = 1.0f;

static float mag(tune_c_t a) { return sqrtf(a.re * a.re + a.im * a.im); }
static tune_c_t unit(float ph) { return (tune_c_t){ cosf(ph), sinf(ph) }; }
static tune_c_t over(tune_c_t a, tune_c_t b)
{
    const float n = b.re * b.re + b.im * b.im;
    return (tune_c_t){ (a.re * b.re + a.im * b.im) / n, (a.im * b.re - a.re * b.im) / n };
}

static tune_c_t biquad_at(const biquad_t *f, tune_c_t z1)
{
    const tune_c_t z2 = tune_mul(z1, z1);
    return over((tune_c_t){ f->b0 + f->b1 * z1.re + f->b2 * z2.re, f->b1 * z1.im + f->b2 * z2.im },
                (tune_c_t){ 1.0f + f->a1 * z1.re + f->a2 * z2.re, f->a1 * z1.im + f->a2 * z2.im });
}

/* gyro filters, and derivative with its filter, as att_ctrl_rate() has them */
static void filters(const att_gains_t *g, tune_work_t *k)
{
    biquad_t lpf, notch, dlpf;
    biquad_lowpass(&lpf, g->gyro_lpf_hz, g->rate_hz);
    biquad_notch(&notch, g->notch_hz, g->notch_q, g->rate_hz);
    biquad_lowpass(&dlpf, g->dterm_lpf_hz, g->rate_hz);
    for (uint32_t i = 0; i < TUNE_NW; ++i) {
        k->w[i] = W_LOW * powf(W_HIGH / W_LOW, (float)i / (TUNE_NW - 1u));
        const tune_c_t z1 = unit(-k->w[i] / g->rate_hz);
        k->filt[i] = tune_mul(biquad_at(&lpf, z1), biquad_at(&notch, z1));
        const tune_c_t d = { (1.0f - z1.re) * g->rate_hz, -z1.im * g->rate_hz };
        k->diff[i] = tune_mul(d, biquad_at(&dlpf, z1));
    }
}

/* P + I / jw + D jw */
static tune_c_t pid_at(float p, float i, float d, float w, tune_c_t diff) { return (tune_c_t){ p + d * diff.re, d * diff.im - i / w }; }

/* largest amplification from gyro to torque among the high frequencies */
static float noise_gain(const tune_work_t *k, float p, float d)
{
    float top = 0.0f;
    for (uint32_t i = 0; i < TUNE_NW; ++i)
        if (k->w[i] > W_NOISE) top = fmaxf(top, mag(k->filt[i]) * mag(pid_at(p, 0.0f, d, k->w[i], k->diff[i])));
    return top;
}

typedef struct { float prev, ph; uint8_t on; } phase_t;
/* phase of the open loop without jumps, from about -180 degrees on */
static float follow(phase_t *s, tune_c_t l)
{
    const float a = atan2f(l.im, l.re);
    if (!s->on) { s->ph = a > 0.0f ? a - 2.0f * PI_F : a; s->on = 1u; }
    else {
        float d = a - s->prev;
        if (d > PI_F) d -= 2.0f * PI_F; else if (d < -PI_F) d += 2.0f * PI_F;
        s->ph += d;
    }
    s->prev = a;
    return s->ph;
}

/* open loop l at one frequency: far enough from -1, and not past it while its gain is above 1 */
static uint8_t point_ok(phase_t *s, tune_c_t l, float ms)
{
    const float ph = follow(s, l);
    return mag((tune_c_t){ 1.0f + l.re, l.im }) >= 1.0f / ms && !(mag(l) > 1.0f && ph < -PI_F);
}

typedef struct { float p, i, d; } pid_gains_t;

static uint8_t rate_ok(const tune_work_t *k, uint8_t n, const pid_gains_t *c)
{
    for (uint8_t j = 0; j < n; ++j) {
        phase_t s = { 0 };
        for (uint32_t i = 0; i < TUNE_NW; ++i) {
            const tune_c_t l = tune_mul(tune_mul(k->plant[j][i], k->filt[i]), pid_at(c->p, c->i, c->d, k->w[i], k->diff[i]));
            if (!point_ok(&s, l, TUNE_MS_RATE)) return 0u;
        }
    }
    return 1u;
}

/* frequency where P alone brings the slower plant to 1 */
static float crossover(const tune_work_t *k, uint8_t n, float p)
{
    float w = W_HIGH;
    for (uint8_t j = 0; j < n; ++j) {
        uint32_t i = 0;
        while (i + 1u < TUNE_NW && mag(k->plant[j][i + 1u]) * p > 1.0f) ++i;
        w = fminf(w, k->w[i]);
    }
    return w;
}

static uint8_t design_rate(const tune_work_t *k, uint8_t n, float lag, uint8_t use_d, float noise_max, pid_gains_t *out)
{
    out->p = 0.0f;
    for (int id = 0; id < (use_d ? N_D : 1); ++id) {
        const float rd = lag * id / (N_D - 1);
        const float top = noise_max / noise_gain(k, 1.0f, rd);
        float lo = 0.0f, hi = top;
        pid_gains_t good = { 0.0f, 0.0f, 0.0f };
        for (int it = 0; it < N_HALVE; ++it) {
            const float p = it == 0 ? top : 0.5f * (lo + hi);
            const pid_gains_t c = { p, p * crossover(k, n, p) / 5.0f, p * rd };
            if (rate_ok(k, n, &c)) { good = c; lo = p; if (it == 0) break; }
            else hi = p;
        }
        if (good.p > out->p * 1.02f) *out = good;      /* more D only if it is worth it */
    }
    return out->p >= k_rate_p_min;
}

/* rate setpoint -> rate, P and I on the error and D on the measurement; then the tilt as its integral */
static uint8_t tilt_ok(const tune_work_t *k, const pid_gains_t *c, float att_p)
{
    for (uint8_t j = 0; j < 2u; ++j) {
        phase_t s = { 0 };
        for (uint32_t i = 0; i < TUNE_NW; ++i) {
            const float w = k->w[i];
            const tune_c_t l = tune_mul(tune_mul(k->plant[j][i], k->filt[i]), pid_at(c->p, c->i, c->d, w, k->diff[i]));
            const tune_c_t t = over(tune_mul(k->plant[j][i], pid_at(c->p, c->i, 0.0f, w, k->diff[i])), (tune_c_t){ 1.0f + l.re, l.im });
            const tune_c_t e = unit(-0.5f * PI_F - w * ATT_HOLD);
            if (!point_ok(&s, tune_mul(t, (tune_c_t){ e.re * att_p / w, e.im * att_p / w }), TUNE_MS_TILT)) return 0u;
        }
    }
    return 1u;
}

static void worse_plant(tune_work_t *k, uint8_t j, const tune_model_t *m, float rate_hz)
{
    const tune_model_t bad = { m->gain * 1.1f, m->lag, m->delay + 0.0005f };
    for (uint32_t i = 0; i < TUNE_NW; ++i) k->plant[j][i] = tune_model_at(&bad, k->w[i], rate_hz);
}

uint8_t tune_design(const tune_model_t m[3], att_gains_t *g, tune_work_t *k)
{
    att_gains_t f;
    att_gains_default(&f);
    filters(&f, k);
    const float noise_tilt = noise_gain(k, f.rate_p[0], f.rate_d[0]), noise_yaw = 2.0f * noise_gain(k, f.rate_p[2], f.rate_d[2]);

    filters(g, k);
    pid_gains_t yaw, tilt;
    worse_plant(k, 0u, &m[2], g->rate_hz);
    if (!design_rate(k, 1u, 0.0f, 0u, noise_yaw, &yaw)) return 0u;
    worse_plant(k, 0u, &m[0], g->rate_hz);
    worse_plant(k, 1u, &m[1], g->rate_hz);
    if (!design_rate(k, 2u, fminf(m[0].lag, m[1].lag), 1u, noise_tilt, &tilt)) return 0u;
    float att_p = ATT_P_MAX;
    while (att_p >= k_att_p_min && !tilt_ok(k, &tilt, att_p)) att_p *= 0.95f;
    if (att_p < k_att_p_min) return 0u;

    for (int a = 0; a < 2; ++a) { g->rate_p[a] = tilt.p; g->rate_i[a] = tilt.i; g->rate_d[a] = tilt.d; }
    g->rate_p[2] = yaw.p; g->rate_i[2] = yaw.i; g->rate_d[2] = 0.0f;
    g->att_p = att_p;
    return 1u;
}
