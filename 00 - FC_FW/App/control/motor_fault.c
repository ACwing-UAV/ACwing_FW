/**
 * @file  motor_fault.c
 * @brief A motor lost in flight, confirmed by the torque (see motor_fault.h).
 */
#include "motor_fault.h"
#include <string.h>

void mft_reset(mft_t *m) { memset(m, 0, sizeof *m); }

static void average(float *y, float x, float dt, float tau) { *y += (x - *y) * dt / (tau + dt); }

static uint16_t more(uint16_t t, uint32_t dt, uint16_t top) { return (uint16_t)(t + dt < top ? t + dt : top); }

float mft_missing(const mft_t *m, int k) { return m->now[k] - m->ref[k]; }

float mft_share(const mft_t *m, const ml_layout_t *l, uint8_t i)
{
    return 0.5f * (float)l->n * (mft_missing(m, 0) * l->r[i] + mft_missing(m, 1) * l->p[i]);
}

/* the suspicions that are still young */
static uint8_t recent(mft_t *m, const mft_in_t *in, uint32_t dt)
{
    uint8_t s = 0u;
    for (uint8_t i = 0; i < in->layout->n; ++i) {
        m->age[i] = (in->suspect & (1u << i)) ? more(m->age[i], dt, MFT_WINDOW_MS) : 0u;
        if (m->age[i] && m->age[i] < MFT_WINDOW_MS) s |= (uint8_t)(1u << i);
    }
    return s;
}

/* torque and acceleration through the same filter, so that they can be compared */
static void filters(mft_t *m, const mft_in_t *in, int k, float dt)
{
    average(&m->motor[k], in->torque[k], dt, MFT_TAU_MOTOR);
    average(&m->torque[k], m->motor[k], dt, MFT_TAU);
    const float before = m->w[k];
    average(&m->w[k], in->w[k], dt, MFT_TAU);
    m->acc[k] = (m->w[k] - before) / dt;
}

static void learn(mft_t *m, int k, float dt)
{
    average(&m->mean[k], m->torque[k], dt, MFT_TAU_REF);
    const float x = m->torque[k] - m->mean[k], keep = 1.0f - dt / MFT_TAU_GAIN;
    m->xx[k] = keep * m->xx[k] + x * x * dt;
    m->xy[k] = keep * m->xy[k] + x * m->acc[k] * dt;
}

static float missing(const mft_t *m, int k)
{
    const uint8_t known = (uint8_t)(m->xx[k] > MFT_LEARNED && m->xy[k] > 0.0f);
    return m->torque[k] - (known ? m->acc[k] * m->xx[k] / m->xy[k] : 0.0f);
}

static void first(mft_t *m, const mft_in_t *in)
{
    for (int k = 0; k < 2; ++k) {
        m->motor[k] = m->torque[k] = m->mean[k] = in->torque[k];
        m->w[k] = in->w[k];
        m->ref[k] = in->torque[k] / in->collective;
    }
    m->have = 1u;
}

uint8_t mft_step(mft_t *m, const mft_in_t *in, uint32_t dt_ms)
{
    uint8_t gone = 0u;
    if (!dt_ms) return 0u;
    if (in->collective < MFT_MIN_COL) { memset(m->ms, 0, sizeof m->ms); m->have = 0u; return 0u; }
    if (!m->have) first(m, in);
    const float dt = 1e-3f * (float)dt_ms;
    const uint8_t suspect = recent(m, in, dt_ms);
    for (int k = 0; k < 2; ++k) {
        filters(m, in, k, dt);
        if (!suspect) learn(m, k, dt);
        m->now[k] = missing(m, k) / in->collective;
        if (!suspect) average(&m->ref[k], m->now[k], dt, MFT_TAU_REF);
    }
    for (uint8_t i = 0; i < in->layout->n; ++i) {
        if (!(suspect & (1u << i)) || mft_share(m, in->layout, i) < MFT_SHARE) { m->ms[i] = 0u; continue; }
        m->ms[i] = more(m->ms[i], dt_ms, MFT_MS);
        if (m->ms[i] >= MFT_MS) gone |= (uint8_t)(1u << i);
    }
    return gone;
}
