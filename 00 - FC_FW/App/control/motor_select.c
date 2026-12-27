/**
 * @file  motor_select.c
 * @brief Motor layout in use (see motor_select.h).
 */
#include "motor_select.h"
#include "params.h"
#include <stddef.h>
#include <string.h>

static ml_now_t s_now = { NULL, { 1u, 2u, 3u, 4u }, 1u };
static uint8_t  s_id, s_user[ML_MOTORS_MAX];              /* the parameters at boot */
static ml_left_t s_left;                                  /* valid when something is lost */
static uint8_t   s_can[2];                                /* can fly without ESC A, without ESC B */
static uint8_t   s_esc, s_motors;                         /* one ESC lost; motors lost one by one */

static uint8_t from_params(uint8_t user[ML_MOTORS_MAX])
{
    for (int i = 0; i < (int)ML_MOTORS_MAX; ++i) user[i] = (uint8_t)(PARAM(P_MOTOR_OUT1 + i) + 0.5f);
    return (uint8_t)(PARAM(P_MOTOR_LAYOUT) + 0.5f);
}

const ml_now_t *ml_boot(uint8_t outputs)
{
    s_id = from_params(s_user);
    const ml_layout_t *l = ml_get(s_id);
    s_now.layout = l ? l : ml_get(ML_QUAD_X);
    s_now.ok = (uint8_t)(l && ml_map(l, s_user, outputs, s_now.out));
    for (uint8_t e = 0u; e < 2u; ++e) s_can[e] = (uint8_t)(s_now.ok && ml_without_esc(s_now.layout, s_now.out, e, &s_left));
    s_esc = s_motors = 0u;
    return &s_now;
}

const ml_now_t *ml_now(void)
{
    if (!s_now.layout) s_now.layout = ml_get(ML_QUAD_X);
    return &s_now;
}

int8_t ml_state(void)
{
    uint8_t user[ML_MOTORS_MAX];
    if (s_esc) return ML_ESC_LOST;
    if (s_motors) return ML_MOTOR_LOST;
    if (from_params(user) != s_id || memcmp(user, s_user, sizeof user) != 0) return ML_RESTART;
    return s_now.ok ? ML_OK : ML_BAD;
}

/* the motors already lost must be on that ESC: the other one has to be whole */
uint8_t ml_can_lose(uint8_t esc)
{
    return (uint8_t)(esc < 2u && s_can[esc] && !s_esc && !(s_motors & (uint8_t)~ml_on_esc(s_now.layout, s_now.out, esc)));
}

void ml_lose(uint8_t esc) { if (ml_can_lose(esc)) s_esc = ml_without_esc(s_now.layout, s_now.out, esc, &s_left); }

uint8_t ml_lose_motor(uint8_t motor)
{
    const ml_now_t *const m = ml_now();
    ml_left_t left;
    if (!m->ok || s_esc || motor < 1u || motor > m->layout->n) return 0u;
    const uint8_t lost = (uint8_t)(s_motors | (1u << (motor - 1u)));
    if (!ml_without(m->layout, m->out, lost, &left)) return 0u;
    s_left = left;
    s_motors = lost;
    return 1u;
}

const ml_left_t *ml_left(void) { return (s_esc || s_motors) ? &s_left : NULL; }

uint8_t ml_lost_motors(void) { return s_motors; }

uint8_t ml_yaw(void) { return (uint8_t)(!ml_left() || s_left.yaw); }

float ml_share(void) { return ml_left() ? 1.0f / s_left.gain : 1.0f; }

uint8_t ml_output(const ml_now_t *m, uint8_t motor)
{
    return (m->ok && motor >= 1u && motor <= m->layout->n) ? m->out[motor - 1u] : 0u;
}

void ml_route(const ml_now_t *m, const float *duty, float *by_output, uint8_t outputs)
{
    for (unsigned i = 0; i < outputs; ++i) by_output[i] = 0.0f;
    for (uint8_t k = 1u; k <= m->layout->n; ++k) {
        const uint8_t o = ml_output(m, k);
        if (o && o <= outputs) by_output[o - 1u] = duty[k - 1u];
    }
}
