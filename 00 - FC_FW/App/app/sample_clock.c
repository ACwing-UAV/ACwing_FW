/**
 * @file  sample_clock.c
 * @brief See sample_clock.h.
 */
#include "sample_clock.h"
#include <math.h>
#include <string.h>

#define WINDOW_S 2u

void sclk_init(sample_clock_t *c, float odr_hz, uint32_t cycles_hz, uint32_t edge_samples)
{
    memset(c, 0, sizeof *c);
    c->period_nom = 1.0f / odr_hz;
    c->period = c->period_nom;
    c->odr_hz = odr_hz;
    c->s_per_cyc = 1.0f / (float)cycles_hz;
    c->edge_samples = (float)edge_samples;
    c->window = WINDOW_S * cycles_hz;
}

void sclk_restart(sample_clock_t *c)
{
    c->have_ref = 0u; c->measured = 0u;
    c->period = c->period_nom;
}

/* INT1 period jitter (SYSTEM.jitter): edges one watermark apart */
static void jitter(sample_clock_t *c, uint32_t cyc)
{
    const float expP = c->period * c->edge_samples;
    const float per  = (float)(uint32_t)(cyc - c->prev_edge) * c->s_per_cyc;
    if (c->prev_edge && per < 1.5f * expP)
        c->jitter_us += 0.05f * (fabsf(per - expP) * 1e6f - c->jitter_us);
    c->prev_edge = cyc;
}

static void window(sample_clock_t *c, uint32_t cyc)
{
    if (!c->have_ref) {
        c->have_ref = 1u; c->ref_cyc = cyc; c->n = 0u;
    } else if ((uint32_t)(cyc - c->ref_cyc) >= c->window && c->n > 0u) {
        const float meas = (float)(uint32_t)(cyc - c->ref_cyc) * c->s_per_cyc / (float)c->n;
        if (meas > 0.8f * c->period_nom && meas < 1.25f * c->period_nom) {
            c->period = c->measured ? c->period + 0.2f * (meas - c->period) : meas;
            c->measured = 1u;
            c->odr_hz = 1.0f / c->period;
        }
        c->ref_cyc = cyc; c->n = 0u;
    }
}

void sclk_skip(sample_clock_t *c, uint32_t edge_cyc) { c->last_cyc = edge_cyc; }

void sclk_read(sample_clock_t *c, uint32_t edge_cyc, uint32_t gyro)
{
    const uint8_t fresh = (uint8_t)(edge_cyc != c->last_cyc);     /* a new INT1 edge since the last read */
    c->last_cyc = edge_cyc;
    if (c->have_ref) c->n += gyro;                                /* gyro samples read after the reference */
    if (!fresh) return;
    jitter(c, edge_cyc);
    window(c, edge_cyc);
}
