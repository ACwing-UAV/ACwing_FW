/**
 * @file  fc_manoeuvre.c
 * @brief Flight core: hand launch, flip, crash detection. The modules decide, the core applies.
 */
#include "fc_int.h"
#include "motor_select.h"

/* ================================================================ hand launch */
/* LAUNCH: the altitude source it needs besides arming (ADR 0011 §1); PV2_R_NONE = none missing */
uint8_t fci_launch_refusal(void)
{
    return (uint8_t)((!alt_sensor() || !alt_ok()) ? PV2_R_SENSOR_MISSING : PV2_R_NONE);
}

void fci_launch_start(uint8_t drop)
{
    ln_start(&fc.ln, drop);
    fc.autom = PV2_AUTO_LAUNCH;
    fci_event(PV2_EV_INFO, PV2_E_LAUNCH_READY, drop);
}

/* ---- hand launch (launch.c, ADR 0011): the module decides, the core applies ---- */
static void launch_done(void)
{
    fc.autom = PV2_AUTO_NONE;
    fc.mode = pos_source() ? PV2_MODE_POS_HOLD : PV2_MODE_ALT_HOLD;   /* as after TAKEOFF */
    fc.h_sp = fc.v.h;                                    /* the height reached (the law enters its loop fresh) */
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
}

static void launch_abort(uint8_t reason)
{
    fci_event(PV2_EV_WARN, PV2_E_LAUNCH_ABORTED, reason);
    if (reason == LN_AB_NOT_RECOVERED && fc.in_air) { fc.autom = PV2_AUTO_LAND; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_NOT_RECOVERED); return; }
    fci_disarm(PV2_DISARM_LAUNCH);                         /* in the hand, or no attitude estimate: motors off */
}

void fci_launch_service(uint8_t est_running, uint32_t dt_ms)
{
    if (fc.autom != PV2_AUTO_LAUNCH) {                   /* ended by a command, a failsafe or a disarm */
        if (fc.ln.phase) { ln_cancel(&fc.ln); memset(&fc.lno, 0, sizeof fc.lno); }
        return;
    }
    /* a cable to a PC while the drone waits in the hand, motors stopped (ADR 0011); after the release nothing is cut */
    if (fc.ln.phase == LN_READY && g_fc_cfg.usb_host && g_fc_cfg.usb_host()) { ln_cancel(&fc.ln); launch_abort(LN_AB_USB); return; }
    const ln_in_t in = { fc.v.f_g, { fc.v.a_w[0], fc.v.a_w[1], fc.v.a_w[2] }, fc.v.w, fc.v.cos_tilt, fc.v.gyro_sat,
                         fc.v.vz, (uint8_t)(est_running && fc.have_v), fci_pilot_link_ok(), fc.hover };
    ln_step(&fc.ln, &in, dt_ms, &fc.lno);
    if (fc.lno.released) {
        fci_lift_off();
        fci_event(PV2_EV_INFO, PV2_E_LAUNCH_RELEASED, fc.lno.start_ms);
    }
    if (fc.lno.phase == LN_DONE) { ln_cancel(&fc.ln); launch_done(); }
    else if (fc.lno.phase == LN_ABORT) { const uint8_t r = fc.lno.abort_reason; ln_cancel(&fc.ln); launch_abort(r); }
}

/* ================================================================ flip */
/* FLIP: the entry gate of ADR 0012 §2 (flip.c), from the flight core's state; PV2_R_NONE = may start */
uint8_t fci_flip_refusal(void)
{
    fl_gate_in_t g;
    memset(&g, 0, sizeof g);
    g.armed = fc.armed; g.in_air = fc.in_air;
    g.auto_none = (uint8_t)(fc.autom == PV2_AUTO_NONE);
    g.failsafe = fc.failsafe;
    g.beginner = (uint8_t)(PARAM(P_BEGINNER) > 0.5f);
    g.acro = (uint8_t)(fc.mode == PV2_MODE_ACRO);
    g.alt_valid = alt_ok();
    g.height = (fc.have_v && fc.v.tof_valid) ? fc.v.tof_h : fc.v.h - fc.h_ground;   /* above the floor, else the take-off */
    g.ceiling_room = fci_ceiling_h() - fc.v.h;
    g.tw = ln_tw_available(fc.hover, fc.v.v_cell, fci_thrust_top());
    g.cos_tilt = fc.v.cos_tilt; g.w = fc.v.w; g.vz = fc.v.vz;
    g.v_h = fc.v.flow_usable ? sqrtf(fc.v.vel_b[0] * fc.v.vel_b[0] + fc.v.vel_b[1] * fc.v.vel_b[1]) : 0.0f;
    g.batt_ok = (uint8_t)(fc.batt_level == PV2_BATT_OK && !fc.batt_stale);
    g.link_ok = fci_pilot_link_ok();
    g.gyro_sat = fc.v.gyro_sat;
    g.min_h = PARAM(P_FLIP_MIN_H); g.min_tw = PARAM(P_FLIP_MIN_TW);
    return fl_gate(&g);
}

void fci_flip_start(uint8_t axis)
{
    fc.fl_mode = fc.mode; fc.fl_h0 = fc.fl_hmin = fc.v.h;
    fl_start(&fc.fl, axis, PARAM(P_FLIP_RATE) * DEG2RAD);
    memset(&fc.flo, 0, sizeof fc.flo);
    fc.autom = PV2_AUTO_FLIP;
}

/* ---- autonomous flip (flip.c, ADR 0012): the module decides, the core applies ---- */
void fci_flip_service(uint8_t est_running, uint32_t dt_ms)
{
    if (fc.autom != PV2_AUTO_FLIP) {                     /* ended by a command, a failsafe or a disarm */
        if (fc.fl.phase) { fl_cancel(&fc.fl); memset(&fc.flo, 0, sizeof fc.flo); }
        return;
    }
    fl_in_t in;
    memset(&in, 0, sizeof in);
    memcpy(in.w, fc.v.w_b, sizeof in.w);
    in.cos_tilt = fc.v.cos_tilt; in.vz = fc.v.vz; in.hover = fc.hover;
    if (!fc.rc_stale) in.stick = fmaxf(fabsf(fc.stick[2]), fabsf(fc.stick[3]));
    in.link_ok = fci_pilot_link_ok(); in.gyro_sat = fc.v.gyro_sat;
    in.est_ok = (uint8_t)(est_running && fc.have_v);
    const uint8_t phase = fc.fl.phase;
    fl_step(&fc.fl, &in, dt_ms, &fc.flo);
    if (fc.v.h < fc.fl_hmin) fc.fl_hmin = fc.v.h;
    if (fc.flo.phase == FL_DONE) {
        fc.autom = PV2_AUTO_NONE;
        fc.mode = fc.fl_mode;                            /* the mode of before, at the starting height */
        fc.h_sp = fc.fl_h0;
        if (fc.flo.abort_reason) fci_event(PV2_EV_WARN, PV2_E_FLIP_ABORTED, (int32_t)((FL_ROTATE << 8) | fc.flo.abort_reason));
        else fci_event(PV2_EV_INFO, PV2_E_FLIP_DONE, (int32_t)((fc.fl_h0 - fc.fl_hmin) * 100.0f + 0.5f));
        fl_cancel(&fc.fl);
    } else if (fc.flo.phase == FL_ABORT) {
        fci_event(PV2_EV_WARN, PV2_E_FLIP_ABORTED, (int32_t)((phase << 8) | fc.flo.abort_reason));
        fl_cancel(&fc.fl);
        fc.autom = PV2_AUTO_LAND; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_NOT_RECOVERED);       /* not level in time: land */
    }
}

/* ================================================================ crash */
/* ---- crash and grab detection (crash_detect.c, HANDOVER_INDOOR F5): the module decides, the core stops the motors ---- */
/* roll and pitch torque of the last rate step; from the four motors if the law allocates them itself */
void fci_torque_commanded(float t[2])
{
    ctl_cmd_t c;
    ctl_io_take_cmd(&c);
    const float *m = c.motor;
    t[0] = t[1] = 0.0f;
    if (c.kind == CTL_CMD_THRUST_TORQUE) { t[0] = c.torque[0]; t[1] = c.torque[1]; }
    else if (c.kind == CTL_CMD_MOTORS) {
        t[0] = 0.25f * ((m[2] + m[3]) - (m[0] + m[1]));
        t[1] = 0.25f * ((m[0] + m[2]) - (m[1] + m[3]));
    }
}

#define FC_CRASH_DT_MAX_MS 20u   /* a late step must not count as a long condition */

void fci_crash_service(uint8_t est_running, uint32_t dt_ms)
{
    if (!fc.armed || !est_running) {
        cd_reset(&fc.cd);
        if (!fc.armed) fn_reset(&fc.fn, fc.v.h);      /* armed, in the air: where the floor is must not change */
        return;
    }
    cd_in_t in;
    float trim[2];
    in.indoor = fc.area_indoor;
    in.floor = fn_step(&fc.fn, alt_ok(), fc.v.h, fc.v.tof_valid, fc.v.tof_ground, fc.v.tof_h, dt_ms);
    in.exempt = (uint8_t)(fc.autom == PV2_AUTO_FLIP || fc.autom == PV2_AUTO_LAUNCH || fc.autom == PV2_AUTO_STAND ||
                          (fc.mode == PV2_MODE_ACRO && fc.autom == PV2_AUTO_NONE));
    in.flying = fci_off_ground();
    in.turns = (uint8_t)!ml_yaw();
    ctl_get_attitude(in.q);
    ctl_get_level_trim(trim);
    in.roll = fc.sp.roll - trim[0]; in.pitch = fc.sp.pitch - trim[1];
    fci_torque_commanded(in.torque);
    memset(in.w, 0, sizeof in.w);
    if (fc.have_v) memcpy(in.w, fc.v.w_b, sizeof in.w);
    in.thrust = fc.sp.thrust; in.hover = fc.hover; in.top = fci_thrust_top();
    const uint8_t rule = cd_step(&fc.cd, &in, dt_ms > FC_CRASH_DT_MAX_MS ? FC_CRASH_DT_MAX_MS : dt_ms);
    if (rule == CD_NONE) return;
    fci_event(PV2_EV_CRITICAL, PV2_E_CRASH_STOP, (int32_t)((rule << 8) | cd_value(&fc.cd, rule)));
    fci_disarm(PV2_DISARM_CRASH);
}
