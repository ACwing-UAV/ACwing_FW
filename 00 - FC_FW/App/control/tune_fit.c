/**
 * @file  tune_fit.c
 * @brief see tune_fit.h
 */
#include "tune_fit.h"
#include <math.h>

#define TWO_PI 6.28318531f
#define N_LAG   61                           /* 1 ms    */
#define N_DELAY 45                           /* 0.25 ms */

tune_c_t tune_mul(tune_c_t a, tune_c_t b) { return (tune_c_t){ a.re * b.re - a.im * b.im, a.re * b.im + a.im * b.re }; }
static float sq(tune_c_t a) { return a.re * a.re + a.im * a.im; }

tune_c_t tune_model_at(const tune_model_t *m, float w, float rate_hz)
{
    const float ph = w * (m->delay + 0.5f / rate_hz);
    const float k = m->gain / (w * (1.0f + w * w * m->lag * m->lag));
    /* 1 / (jw (1 + jw lag)) = (-w lag - j) / (w (1 + (w lag)^2)) */
    return tune_mul((tune_c_t){ cosf(ph), -sinf(ph) }, (tune_c_t){ -k * w * m->lag, -k });
}

typedef struct { float w[TUNE_NF], weight[TUNE_NF], sum; tune_c_t inv[TUNE_NF]; } points_t;

/* 1 / response at each frequency, weighted with how well the periods agree */
static uint8_t measure(const tune_sig_t *s, uint8_t axis, float rate_hz, points_t *p)
{
    p->sum = 0.0f;
    for (uint8_t k = 0; k < TUNE_NF; ++k) {
        tune_c_t u = { 0.0f, 0.0f }, w = { 0.0f, 0.0f };
        for (uint8_t i = 0; i < s->periods; ++i) {
            u.re += s->u[axis][k][i].re; u.im += s->u[axis][k][i].im;
            w.re += s->w[axis][k][i].re; w.im += s->w[axis][k][i].im;
        }
        const float uu = sq(u), ww = sq(w);
        if (!(uu > 0.0f) || !(ww > 0.0f) || !isfinite(uu) || !isfinite(ww)) return 0u;
        const tune_c_t g = { (w.re * u.re + w.im * u.im) / uu, (w.im * u.re - w.re * u.im) / uu };
        float spread = 0.0f;
        for (uint8_t i = 0; i < s->periods; ++i) {
            const tune_c_t m = tune_mul(g, s->u[axis][k][i]);
            spread += sq((tune_c_t){ s->w[axis][k][i].re - m.re, s->w[axis][k][i].im - m.im });
        }
        const float n = s->periods;
        const float var = n > 1.0f ? spread * n / (n - 1.0f) / ww : 0.0f;     /* relative, of the mean */
        p->weight[k] = 1.0f / (var + 1e-3f);
        p->sum += p->weight[k];
        p->inv[k] = (tune_c_t){ g.re / sq(g), -g.im / sq(g) };
        p->w[k] = TWO_PI * tune_sig_cycles(axis, k) * rate_hz / TUNE_PERIOD;
    }
    return 1u;
}

uint8_t tune_fit(const tune_sig_t *s, uint8_t axis, float rate_hz, tune_model_t *m, float *err)
{
    points_t p;
    *err = INFINITY;
    if (s->periods == 0u || !(rate_hz > 0.0f) || !measure(s, axis, rate_hz, &p)) return 0u;
    int best_i = -1, best_j = -1;
    for (int i = 0; i < N_LAG; ++i)
        for (int j = 0; j < N_DELAY; ++j) {
            const tune_model_t c = { 1.0f, TUNE_LAG_MIN + i * (TUNE_LAG_MAX - TUNE_LAG_MIN) / (N_LAG - 1),
                                     TUNE_DELAY_MIN + j * (TUNE_DELAY_MAX - TUNE_DELAY_MIN) / (N_DELAY - 1) };
            float num = 0.0f, den = 0.0f;
            /* x: model over measurement. The gain that brings it nearest to 1, and the error that is left */
            for (uint8_t k = 0; k < TUNE_NF; ++k) {
                const tune_c_t x = tune_mul(tune_model_at(&c, p.w[k], rate_hz), p.inv[k]);
                num += p.weight[k] * x.re; den += p.weight[k] * sq(x);
            }
            const float e = 1.0f - num * num / (den * p.sum);
            if (num > 0.0f && e < *err) { *err = e; *m = c; m->gain = num / den; best_i = i; best_j = j; }
        }
    *err = sqrtf(*err > 0.0f ? *err : 0.0f);
    return best_i > 0 && best_i < N_LAG - 1 && best_j > 0 && best_j < N_DELAY - 1;
}
