/**
 * @file  motor_out.c
 * @brief Motor outputs over DShot (see motor_out.h).
 */
#include "motor_out.h"
#include "proto_v2.h"
#include <string.h>

_Static_assert(MOTORS_N == DSO_MOTORS_MAX, "two 4-in-1 ESCs: build with MOTORS_N=8");

#define WAIT_US 150u                            /* a frame and its pause take 110 */

static mout_port_t s_p;
static dso_t       s_o;
static uint8_t     s_up;
static float       s_duty[MOTORS_N];
static uint8_t     s_have;                      /* s_duty is of this turn */
static uint8_t     s_test;                      /* output under test, 0 = none */
static float       s_test_duty;
static uint32_t    s_frames, s_stuck, s_refused;

void mout_init(const mout_port_t *p, dso_mem_t *mem, uint8_t hw_ok, uint32_t timer_hz)
{
    s_p = *p;
    s_have = s_test = 0u;
    s_frames = s_stuck = s_refused = 0u;
    s_up = (uint8_t)(dso_init(&s_o, mem, MOTORS_N, timer_hz, DSHOT_RATE_DEFAULT) == 0 && hw_ok);
}

/* ------------------------------------------------------------ motors.h: what the flight core and the law want */
void motors_init(void) { }                      /* mout_init() */

void motors_arm(uint8_t armed)
{
    s_have = 0u;
    s_test = 0u;
    if (!dso_arm(&s_o, armed)) s_refused++;
}

void motors_set(const float duty[MOTORS_N])
{
    memcpy(s_duty, duty, sizeof s_duty);
    s_have = 1u;
}

void motors_test(uint8_t motor, float duty)
{
    s_test = (motor <= MOTORS_N) ? motor : 0u;
    s_test_duty = duty;
}

void motors_cut(void) { if (s_up) s_p.cut(); }

/* ------------------------------------------------------------ one frame */
static uint8_t wait_ready(void)
{
    const uint32_t t0 = s_p.cycles();
    while (!s_p.ready()) if (s_p.cycles() - t0 > WAIT_US * s_p.cycles_us) return 0u;
    return 1u;
}

/* 1 = there is a frame to send */
static uint8_t build(uint32_t now)
{
    const uint8_t kill = s_p.kill_pending();
    const uint8_t have = s_have;
    s_have = 0u;
    if (kill) s_test = 0u;
    if (s_o.armed) {
        if (!have && !kill) return 0u;
        dso_throttle(&s_o, have ? s_duty : NULL, kill, now);
    } else if (s_test) {
        dso_test(&s_o, s_test, s_test_duty, 0u, now);
    } else {
        dso_idle(&s_o, now);
    }
    return 1u;
}

void mout_step(uint32_t now)
{
    if (!s_up) return;
    if (!wait_ready()) {
        s_stuck++;
        s_p.abort();
        dso_lost(&s_o);
        return;                                 /* the next turn tries again */
    }
    if (!build(now)) return;
    const uint32_t *const a = dso_take(&s_o, 0u), *const b = dso_take(&s_o, 1u);
    if (!a || !b) return;
    s_p.start(a, b);
    s_frames++;
}

/* ------------------------------------------------------------ readers */
uint8_t mout_refusal(uint8_t op)
{
    if (!s_up) return PV2_R_MOTORS_DISABLED;
    if (!s_p.bridge_ok()) return PV2_R_NO_BRIDGE;
    if (s_o.armed) return PV2_R_NONE;
    if (!s_o.esc_ready) return PV2_R_CHECKS_FAILING;
    if ((op == PV2_OP_ARM || op == PV2_OP_LAUNCH) && !dso_ready(&s_o)) return PV2_R_CHECKS_FAILING;
    return PV2_R_NONE;
}

void mout_info(mout_info_t *i)
{
    i->up = s_up;
    i->ready = dso_ready(&s_o);
    i->armed = s_o.armed;
    i->frames = s_frames;
    i->stuck = s_stuck;
    i->gaps = s_o.gaps;
    i->refused = s_refused;
}
