/**
 * @file  fc_motors.c
 * @brief Flight core: a motor that stops. The telemetry of the ESCs sees it (spin_watch.h), the torque confirms it
 *        (motor_fault.h), and the drone goes on with the motors left, if they can keep it level (motor_layout.h ml_without()).
 *
 *   on the ground    disarm: it does not take off
 *   in the air       EVENT 58, less tilt, no ACRO, no flip. The pilot flies on: the drone does not land by itself, unless the
 *                    motors left have too little thrust, it turns too fast, or a second motor stops
 *   quad             only told (EVENT 57): three motors do not keep it level
 */
#include "control_hooks.h"
#include "fc_int.h"
#include "motor_select.h"
#include <string.h>

static void read_motors(spw_in_t *in)
{
    in->n = g_fc_cfg.n_motors;
    in->on = in->known = 0u;
    memset(in->v, 0, sizeof in->v);
    for (uint8_t i = 0; i < in->n; ++i) {
        if (ctrl_motor_pct(i)) in->on |= (uint8_t)(1u << i);
        if (g_fc_cfg.esc_tlm((uint8_t)(i + 1u), &in->v[i])) in->known |= (uint8_t)(1u << i);
    }
}

uint8_t fc_motors(fc_motors_t *m)
{
    if (!g_fc_cfg.esc_tlm) return 0u;
    spw_in_t in;
    read_motors(&in);
    m->n = in.n; m->known = in.known; m->suspect = fc.suspect; m->lost = ml_lost_motors();
    for (int k = 0; k < 2; ++k) m->missing[k] = mft_missing(&fc.mft, k);
    for (uint8_t i = 0; i < 8u; ++i) { m->pct[i] = ctrl_motor_pct(i); m->v[i] = in.v[i]; }
    return 1u;
}

/* the motors that the telemetry suspects and the torque confirms */
static uint8_t gone(uint8_t suspect, uint32_t dt)
{
    mft_in_t in = { .layout = ml_now()->layout, .suspect = (uint8_t)(suspect & ~ml_lost_motors()), .collective = fc.sp.thrust };
    fci_torque_commanded(in.torque);
    in.w[0] = fc.v.w_b[0]; in.w[1] = fc.v.w_b[1];
    return mft_step(&fc.mft, &in, dt);
}

/* thrust enough to hold the height and to correct */
static uint8_t weak(void) { return (uint8_t)(fc.hover > FC_OUT_MARGIN * fci_thrust_top()); }

static void land_now(void)
{
    if (fc.autom != PV2_AUTO_LAND) fc.touch_ms = 0u;
    fc.autom = PV2_AUTO_LAND;
    fr_cause(&fc.rec, FR_MOTOR);
}

/* the heading is not controlled: with a battery out of the centre the drone can turn faster and faster */
static void spin_check(uint32_t dt)
{
    fc.out_spin_ms = (!ml_yaw() && fabsf(fc.v.w_b[2]) > FC_OUT_SPIN) ? fc.out_spin_ms + dt : 0u;
    if (fc.out_spin_ms < FC_OUT_SPIN_MS || fc.autom == PV2_AUTO_LAND) return;
    land_now();
    fci_event(PV2_EV_CRITICAL, PV2_E_MOTOR_OUT, 256 + 512);
}

static void no_acro(void)
{
    if (fc.mode != PV2_MODE_ACRO) return;
    fc.mode = alt_ok() ? PV2_MODE_ALT_HOLD : PV2_MODE_ANGLE;
    fc.h_sp = fc.v.h;
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
}

static void fly_without(uint8_t motor)
{
    if (!ml_lose_motor(motor)) return;
    mft_reset(&fc.mft);                                    /* the torque starts again from the new mixer */
    if (!fc.motor_out) fc.out_yaw = fc.v.yaw;
    const uint8_t land = (uint8_t)(fc.motor_out || weak());
    fc.motor_out = 1u;
    fc.out_spin_ms = 0u;
    no_acro();
    if (land) land_now();
    fci_event(PV2_EV_CRITICAL, PV2_E_MOTOR_OUT, motor + (ml_yaw() ? 0 : 256) + (land ? 512 : 0));
}

static void in_flight(uint8_t suspect, uint32_t dt)
{
    const uint8_t free_attitude = (uint8_t)(fc.autom == PV2_AUTO_FLIP || fc.autom == PV2_AUTO_LAUNCH);
    if (free_attitude || !fc.have_v || fc.esc_lost) { mft_reset(&fc.mft); return; }
    if (fc.motor_out) spin_check(dt);
    const uint8_t g = gone(suspect, dt);
    for (uint8_t i = 0; i < g_fc_cfg.n_motors; ++i) if (g & (1u << i)) fly_without((uint8_t)(i + 1u));
}

void fci_motor_watch(uint8_t est_running, uint32_t dt)
{
    if (!g_fc_cfg.esc_tlm) return;
    fc.suspect = 0u;
    if (!fc.armed) { spw_reset(&fc.spw); mft_reset(&fc.mft); return; }
    if (fc.motor_out && !fc.in_air) { fci_disarm(PV2_DISARM_LANDED); return; }          /* down: not up again */
    spw_in_t in;
    read_motors(&in);
    const spw_news_t r = spw_step(&fc.spw, &in, dt);
    fc.suspect = r.suspect;
    fc.bad_motors |= r.stopped;
    for (uint8_t i = 0; i < in.n; ++i) {
        if (r.stopped & (1u << i)) fci_event(PV2_EV_CRITICAL, PV2_E_MOTOR_STOPPED, i + 1);
        if (r.hot & (1u << i))     fci_event(PV2_EV_WARN, PV2_E_MOTOR_HOT, i + 1);
    }
    if (fci_off_ground() && est_running) { in_flight(r.suspect, dt); return; }
    mft_reset(&fc.mft);
    if (r.stopped && fc.autom != PV2_AUTO_LAUNCH) fci_disarm(PV2_DISARM_MOTOR);
}

/* the drone turns: forward and right stay the ones of the moment in which the motor stopped */
void fci_sticks_frame(float *fwd, float *right)
{
    if (ml_yaw() || !fc.have_v) return;
    const float a = fc.v.yaw - fc.out_yaw, c = cosf(a), s = sinf(a), f = *fwd, r = *right;
    *fwd = c * f - s * r;
    *right = s * f + c * r;
}
