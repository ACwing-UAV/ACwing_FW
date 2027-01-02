/**
 * @file  ctrl_loop.c
 * @brief The actuator layer of the control (ADR 0013) and the strong definitions of the control_hooks.h hooks.
 *
 *   est_pipeline, 240 Hz  ctrl_attitude_step(): attitude and cell voltage to the law (ctl_io), its attitude step;
 *                         mixer parameters (5 Hz)
 *   est_pipeline, 960 Hz  ctrl_rate_step(): gyro to the law, its rate step, then its command -> allocation (quad-X
 *                         mixer, or the law's own per-motor thrust) -> thrust curve, battery -> motors_set()
 *
 * The control law itself (which loops, which gains) is behind ctl_api.h and can be replaced (ctl_register,
 * parameter ctlLaw). What stays here applies to every law and cannot be bypassed by one:
 *   - the motors are written only while armed. Disarmed, motors_arm(0) (fc_core) has already stopped them and a
 *     motor test (MOTOR_TEST, disarmed only) owns the outputs: this file must not overwrite them;
 *   - motors_off (armed in the hand, hand launch) and a rate step without a command: duty 0;
 *   - a number that is not one: motors off, disarm after CTRL_BAD_STEPS;
 *   - after the loss of a motor or of an ESC (motor_select.h ml_left()) the command goes to the motors left (mixer_left.h), the
 *     others get a stop;
 *   - the stall watchdog (ctrl_service): no rate step for CTRL_STALL_MS while armed -> motors off.
 * Everything runs in the ImuTask, the task that also runs fc_service() and feeds the watchdog: no lock.
 */
#include "control_hooks.h"
#include "fc_core.h"
#include "ctl_io.h"
#include "mixer.h"
#include "mixer_left.h"
#include "params.h"
#include "motors.h"
#include "motor_select.h"
#include "battery.h"
#include "tune_run.h"
#include <math.h>
#include <string.h>

#define DEG2RAD 0.017453292519943295f
#define CTRL_BAD_STEPS 20u                         /* 21 ms at 960 Hz */

static mixer_cfg_t    s_mix;
static ctl_ref_t      s_r;                         /* reference seen at the last attitude step */
static float          s_vcell;                     /* V per cell under load, 0 = unknown */
static uint8_t        s_was_armed;
static uint8_t        s_q_bad, s_bad;               /* attitude not a number; bad rate steps in a row */
static uint32_t       s_n_att;
static volatile uint8_t s_pct[MIXER_MOTORS];
static uint32_t       s_rate_steps, s_seen_steps, s_seen_ms;
static uint8_t        s_have_seen, s_stalled;

static uint8_t all_finite(const float *v, unsigned n)
{
    for (unsigned i = 0; i < n; ++i) if (!isfinite(v[i])) return 0u;
    return 1u;
}

static void mixer_from_params(void)
{
    s_mix.idle = PARAM(P_MOTOR_IDLE);
    s_mix.theta = PARAM(P_THR_CURVE);
    s_mix.max = PARAM(P_MOTOR_MAX);
    s_mix.layout = ml_now()->layout;
}

void ctrl_init(void)
{
    mixer_from_params();
    memset(&s_r, 0, sizeof s_r);
    s_vcell = 0.0f; s_was_armed = 0u; s_n_att = 0u; s_q_bad = s_bad = 0u;
    s_rate_steps = s_seen_steps = s_seen_ms = 0u; s_have_seen = 0u; s_stalled = 0u;
    for (unsigned i = 0; i < MIXER_MOTORS; ++i) s_pct[i] = 0u;
}

void ctrl_set_level_trim(float roll_deg, float pitch_deg)
{
    ctl_io_set_level_trim(roll_deg * DEG2RAD, pitch_deg * DEG2RAD);
}

uint8_t ctrl_motor_pct(uint8_t m) { return (m < MIXER_MOTORS) ? s_pct[m] : 0u; }

void ctrl_attitude_step(const ctrl_att_in_t *in)
{
    /* parameters and battery at 5 Hz: the AppTask writes the parameters with atomic stores */
    if ((s_n_att++ % 48u) == 0u) mixer_from_params();
    {
        batt_state_t b;
        batt_read(&b);
        s_vcell = (b.present && b.cells) ? b.cell_v : 0.0f;          /* sagged, filtered 0.5 s (battery.c) */
    }
    ctl_io_feed_cell_voltage(s_vcell);
    ctl_io_feed_attitude(in->q);
    s_q_bad = (uint8_t)!all_finite(in->q, 4u);
    ctl_io_attitude(in->dt);
    ctl_get_ref(&s_r);
}

static void outputs_zero(void)
{
    static const float zero[MOTORS_N];
    motors_set(zero);
    for (unsigned i = 0; i < MIXER_MOTORS; ++i) s_pct[i] = 0u;
}

/* a number that is not one, in the sensors, the estimate or the law, reaches every motor through the mixer, or a limit
 * turns it into full torque. Motors off at once; if it lasts it is in an integrator and does not go away: disarm */
static uint8_t bad_step(uint8_t bad)
{
    if (!bad) { s_bad = 0u; return 0u; }
    outputs_zero();
    if (++s_bad >= CTRL_BAD_STEPS) { s_bad = 0u; fc_control_bad(); }
    return 1u;
}

/* the motors that are there: all, or those left */
static void outputs(const ml_left_t *left, const float *duty)
{
    float out[MOTORS_N];
    ml_now_t now = *ml_now();
    if (left) { now.layout = &left->layout; memcpy(now.out, left->out, sizeof now.out); }
    ml_route(&now, duty, out, MOTORS_N);
    motors_set(out);
    for (unsigned i = 0; left && i < MIXER_MOTORS; ++i) s_pct[i] = 0u;
    for (unsigned i = 0; i < now.layout->n; ++i)
        s_pct[left ? left->motor[i] - 1u : i] = (uint8_t)(duty[i] * 100.0f + 0.5f);
}

void ctrl_rate_step(const ctrl_rate_in_t *in)
{
    s_rate_steps++;
    ctl_io_feed_rates(in->gyro);
    ctl_io_rate(in->dt);                           /* the law runs disarmed too (its filters stay settled) */
    ctl_cmd_t c;
    ctl_io_take_cmd(&c);
    if (!s_r.armed) {
        if (s_was_armed) for (unsigned i = 0; i < MIXER_MOTORS; ++i) s_pct[i] = 0u;
        s_was_armed = 0u;
        return;                                    /* never written disarmed */
    }
    s_was_armed = 1u;
    if (s_r.motors_off || c.kind == CTL_CMD_NONE) { outputs_zero(); return; }
    /* a law with its own allocation knows the quad X only: on another layout it drives nothing */
    if (c.kind == CTL_CMD_MOTORS && s_mix.layout->id != ML_QUAD_X) { (void)bad_step(1u); return; }
    const ml_left_t *const left = ml_left();
    mixer_out_t mo;
    if (c.kind == CTL_CMD_MOTORS) mixer_direct(c.motor, s_vcell, &s_mix, &mo);       /* quad X: never without a motor */
    else if (left)                mixer_run_left(c.collective, c.torque, s_vcell, &s_mix, left, &mo);
    else                          mixer_run(c.collective, c.torque, s_vcell, &s_mix, &mo);
    if (bad_step((uint8_t)(!all_finite(mo.duty, MIXER_MOTORS) || !all_finite(in->gyro, 3u) || s_q_bad))) return;
    tune_run_limit((uint8_t)(mo.sat_rp || mo.sat_col || mo.sat_yaw));
    outputs(left, mo.duty);
}

uint8_t ctrl_service(uint32_t now)
{
    if (!s_have_seen || s_rate_steps != s_seen_steps) {
        s_seen_steps = s_rate_steps; s_seen_ms = now; s_have_seen = 1u;
        s_stalled = 0u;
        return 0u;
    }
    if (s_r.armed && (now - s_seen_ms) > CTRL_STALL_MS) {
        if (!s_stalled) outputs_zero();
        s_stalled = 1u;
    }
    return s_stalled;
}
