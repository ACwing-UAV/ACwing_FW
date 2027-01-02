/**
 * @file  tune_signal.c
 * @brief see tune_signal.h
 */
#include "tune_signal.h"
#include <math.h>
#include <string.h>

#define PI_F 3.14159265f
#define CREST 3.92f                          /* largest peak of the three sums, with the phases below */

/* no frequency is used by two axes. The yaw, the slowest loop, has the low ones */
static const uint8_t k_cycles[3][TUNE_NF] = {
    { 4, 7, 10, 13, 17, 21, 25, 29, 33 },
    { 6, 9, 12, 15, 19, 22, 26, 30, 34 },
    { 1, 2,  3,  5,  8, 11, 14, 18, 23 },
};

/* rad: found by a search for the lowest peak (the formula of Schroeder is for evenly spaced frequencies and gives about twice this one) */
static const float k_phase[3][TUNE_NF] = {
    { 2.45f, 0.47f, 2.20f, 3.12f, 2.73f, 5.29f, 1.42f, 2.13f, 0.63f },
    { 5.39f, 2.35f, 3.11f, 4.08f, 0.57f, 5.54f, 6.16f, 5.67f, 2.77f },
    { 1.88f, 1.06f, 5.08f, 3.27f, 2.33f, 2.65f, 0.35f, 6.21f, 6.20f },
};

uint8_t tune_sig_cycles(uint8_t axis, uint8_t k) { return k_cycles[axis][k]; }

static void rewind_rotors(tune_sig_t *s)
{
    for (uint8_t a = 0; a < 3u; ++a)
        for (uint8_t k = 0; k < TUNE_NF; ++k) s->rot[a][k] = (tune_c_t){ 1.0f, 0.0f };
}

void tune_sig_start(tune_sig_t *s, const float amp[3], uint8_t periods)
{
    memset(s, 0, sizeof *s);
    memcpy(s->amp, amp, sizeof s->amp);
    s->periods = periods > TUNE_MAX_PER ? TUNE_MAX_PER : periods;
    for (uint8_t a = 0; a < 3u; ++a)
        for (uint8_t k = 0; k < TUNE_NF; ++k) {
            const float d = 2.0f * PI_F * k_cycles[a][k] / TUNE_PERIOD;
            s->step[a][k] = (tune_c_t){ cosf(d), -sinf(d) };
            s->phase[a][k] = (tune_c_t){ cosf(k_phase[a][k]), sinf(k_phase[a][k]) };
        }
    rewind_rotors(s);
}

void tune_sig_next(const tune_sig_t *s, float add[3])
{
    const float rise = s->period == 0u ? (float)s->n / TUNE_PERIOD : 1.0f;
    for (uint8_t a = 0; a < 3u; ++a) {
        float sum = 0.0f;
        if (!s->done && s->amp[a] > 0.0f)
            for (uint8_t k = 0; k < TUNE_NF; ++k) sum += -s->rot[a][k].im * s->phase[a][k].re - s->rot[a][k].re * s->phase[a][k].im;
        add[a] = s->amp[a] * rise * sum / CREST;
    }
}

uint8_t tune_sig_take(tune_sig_t *s, const float torque[3], const float gyro[3])
{
    if (s->done) return 1u;
    for (uint8_t a = 0; a < 3u; ++a) {
        if (!(s->amp[a] > 0.0f)) continue;
        for (uint8_t k = 0; k < TUNE_NF; ++k) {
            const tune_c_t r = s->rot[a][k], d = s->step[a][k];
            if (s->period > 0u) {
                tune_c_t *u = &s->u[a][k][s->period - 1u], *w = &s->w[a][k][s->period - 1u];
                u->re += torque[a] * r.re; u->im += torque[a] * r.im;
                w->re += gyro[a] * r.re;   w->im += gyro[a] * r.im;
            }
            s->rot[a][k] = (tune_c_t){ r.re * d.re - r.im * d.im, r.re * d.im + r.im * d.re };
        }
    }
    if (++s->n < TUNE_PERIOD) return 0u;
    s->n = 0u;
    rewind_rotors(s);                        /* no error of the recursion goes from one period to the next */
    if (++s->period > s->periods) s->done = 1u;
    return s->done;
}
