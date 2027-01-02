/**
 * @file  motor_out.c
 * @brief Motor outputs over DShot (see motor_out.h).
 */
#include "motor_out.h"
#include "motor_tones.h"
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
static etl_t       s_tlm[DSO_TIMERS];           /* one wire for each ESC */
static uint32_t    s_frames, s_stuck, s_refused;

void mout_init(const mout_port_t *p, dso_mem_t *mem, uint8_t hw_ok, uint32_t timer_hz)
{
    s_p = *p;
    s_have = s_test = 0u;
    for (unsigned k = 0; k < DSO_TIMERS; ++k) etl_init(&s_tlm[k], p->tlm_read ? (uint8_t)(p->tlm_outputs >> (4u * k)) : 0u);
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

uint8_t motors_tone(uint8_t motor, uint8_t tone)
{
    if (!s_up || s_test) return 0u;
    return dso_command(&s_o, motor, tone == MTN_SIREN ? DSHOT_CMD_BEEP3 : DSHOT_CMD_BEEP2);
}

void motors_cut(void) { if (s_up) s_p.cut(); }

/* ------------------------------------------------------------ one frame */
static uint8_t wait_ready(void)
{
    const uint32_t t0 = s_p.cycles();
    while (!s_p.ready()) if (s_p.cycles() - t0 > WAIT_US * s_p.cycles_us) return 0u;
    return 1u;
}

/* what the ESCs have said, then whom to ask with the next frame. The bytes are taken away also when nobody asked */
static void telemetry(uint32_t now)
{
    uint8_t b[2u * ETL_BYTES], ask = 0u;
    if (!s_p.tlm_read) return;
    for (uint8_t k = 0; k < DSO_TIMERS; ++k) {
        for (uint32_t n; (n = s_p.tlm_read(k, b, sizeof b)) != 0u;) etl_feed(&s_tlm[k], b, n, now);
        ask |= (uint8_t)(etl_ask(&s_tlm[k], now) << (4u * k));
    }
    (void)dso_request(&s_o, ask);               /* refused: no answer will come, and the question ends by itself */
}

/* 1 = there is a frame to send */
static uint8_t build(uint32_t now)
{
    const uint8_t kill = s_p.kill_pending();
    const uint8_t have = s_have;
    s_have = 0u;
    if (kill) s_test = 0u;
    if (kill && !s_o.armed) (void)dso_arm(&s_o, 0u);     /* no tone goes on */
    if (s_o.armed && !have && !kill) return 0u;
    telemetry(now);                             /* only with a frame that leaves */
    if (s_o.armed) {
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
    if ((op == PV2_OP_ARM || op == PV2_OP_LAUNCH || op == PV2_OP_STAND) && !dso_ready(&s_o)) return PV2_R_CHECKS_FAILING;
    return PV2_R_NONE;
}

uint8_t mout_tlm(uint8_t output, uint32_t now, esc_tlm_t *t)
{
    if (!s_up || output == 0u || output > MOTORS_N) return 0u;
    const uint8_t wire = (uint8_t)((output - 1u) / ETL_MOTORS), ok = etl_read(&s_tlm[wire], (uint8_t)((output - 1u) % ETL_MOTORS), now, t);
    t->wire = wire;
    return ok;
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
    i->tlm_good = s_tlm[0].good + s_tlm[1].good;
    i->tlm_missed = s_tlm[0].missed + s_tlm[1].missed;
    i->tlm_bad = s_tlm[0].bad + s_tlm[1].bad;
}
