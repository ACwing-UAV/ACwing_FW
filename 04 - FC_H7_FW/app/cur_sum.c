/**
 * @file  cur_sum.c
 */
#include "cur_sum.h"
#include <math.h>
#include <string.h>

void cur_init(cur_sum_t *c, uint8_t used, float hidden_v)
{
    memset(c, 0, sizeof *c);
    c->used = used;
    c->hidden_v = hidden_v;
    c->esc[0] = c->esc[1] = NAN;
}

static void learn(cur_sum_t *c, const float v[2], uint32_t dt_ms)
{
    const float k = c->known ? (float)dt_ms / (CUR_ZERO_TAU_MS + (float)dt_ms) : 1.0f;
    for (unsigned i = 0; i < 2u; ++i) c->zero[i] += k * (v[i] - c->zero[i]);
    c->known = 1u;
}

static float one(const cur_sum_t *c, const float v[2], unsigned i)
{
    const uint8_t good = (uint8_t)(c->known && (c->used & (1u << i)) && c->zero[i] <= CUR_ZERO_MAX_V && v[i] < CUR_FULL_V);
    if (!good) return NAN;
    const uint8_t hidden = (uint8_t)(c->zero[i] < CUR_ZERO_HID_V && v[i] > CUR_ZERO_HID_V);
    return v[i] - c->zero[i] + (hidden ? c->hidden_v : 0.0f);
}

float cur_step(cur_sum_t *c, const float v[2], uint8_t still, uint32_t dt_ms)
{
    if (!still) c->still_ms = 0u;
    else if (c->still_ms < CUR_STILL_MS) c->still_ms += dt_ms;
    else learn(c, v, dt_ms);
    float sum = 0.0f;
    for (unsigned i = 0; i < 2u; ++i) {
        c->esc[i] = one(c, v, i);
        if (c->used & (1u << i)) sum += c->esc[i];           /* one unknown: no total */
    }
    return sum;
}
