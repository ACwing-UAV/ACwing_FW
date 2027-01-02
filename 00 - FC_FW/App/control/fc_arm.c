/**
 * @file  fc_arm.c
 * @brief Flight core: conditions to arm, arming, disarming, motor test.
 */
#include "fc_int.h"
#include "frame.h"
#include "motor_select.h"
#include "mixer.h"

/* the rules of the room (indoor_rules.h): the present setting on the ground, the one of the arming while armed */
uint8_t fci_area_indoor(void)
{
    return fc.armed ? fc.area_indoor : indr_active(PARAM(P_FLIGHT_AREA), fc.sensors);
}

/* the ToF answers: it measures, or it is below its minimum range (drone on the floor) */
uint8_t fci_tof_ok(void) { return (uint8_t)(has(PV2_S_TOF) && fc.have_v && (fc.v.tof_valid || fc.v.tof_ground)); }

/* the battery monitor says no flight: level CRITICAL or worse, or it stopped */
uint8_t fci_batt_unusable(void)
{
    return (uint8_t)(g_fc_cfg.batt_monitor && (fc.batt_stale || fc.batt_level >= PV2_BATT_CRITICAL));
}

/* highest collective now, in the unit of the hover thrust: less after the loss of an ESC or of a motor */
float fci_thrust_top(void)
{
    const mixer_cfg_t m = { PARAM(P_MOTOR_IDLE), PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL };
    return mixer_ceiling(&m, fc.v.v_cell) * ml_share();
}

/* ---- arming: the checks and the state, shared by ARM and LAUNCH ---- */
uint8_t fci_arm_refusal(uint32_t now, uint8_t est_running)
{
    if (fc.armed)       return PV2_R_ARMED;
    if (fc.calibrating) return PV2_R_CALIBRATING;
    if (fc.flash_busy)  return PV2_R_CHECKS_FAILING;   /* for some 50 ms */
    if (fc.in_air)      return PV2_R_NOT_LANDED;
    if (fc.radio_kill)  return PV2_R_RADIO_KILL;
    if (fc.radio_ctrl && !fc.exec_radio) return PV2_R_RADIO_OVERRIDE;     /* the RC radio flies (input_arb.c) */
    if (fc.rc.have && age_ms(now, fc.rc.t_ms) < FC_ARM_RC_FRESH_MS &&
        fc.rc.thr > (hold_mode() ? 100 : -900)) return PV2_R_THROTTLE_NOT_LOW;
    if (fc.batt_fail || fci_batt_unusable()) return PV2_R_BATTERY_LOW;
    if (!frame_ready(PARAM(P_FRAME), PARAM(P_BATT_CELLS), fc.v.v_cell)) return PV2_R_NO_FRAME;
    if (ml_state() != ML_OK) return PV2_R_MOTOR_LAYOUT;
    const uint8_t room = indr_arm_refusal(fci_area_indoor(), fc.mode, fci_tof_ok());
    if (room) return room;                       /* whatever armRequireChecks says */
    /* never arm without a running attitude estimate, whatever armRequireChecks says */
    if (!est_running || (PARAM(P_ARM_REQUIRE_CHECKS) > 0.5f && !fc.checks_ready)) return PV2_R_CHECKS_FAILING;
    return PV2_R_NONE;
}

void fci_ground_here(void)
{
    fc.h_ref = fc.h_ground = fc.h_sp = fc.v.h;
    tofw_reset(&fc.tofw, fc.v.h);
}

void fci_arm_now(uint32_t now)
{
    fc.area_indoor = fci_area_indoor();               /* before fc.armed: from here until the disarm */
    fc.armed = 1u;
    fc.bad_motors = fc.lost = 0u;
    fc.autom = PV2_AUTO_NONE; fc.failsafe = 0u; fc.fs_long = 0u;
    ll_release(&fc.ll);
    fr_arm(&fc.rec);
    fc.br_arm = fc.br_total;
    fc.took_off = 0u; fc.arm_ms = now; fc.flight_ms = 0u;
    fc.landed = 0u; fc.geofence_ev = 0u;
    fc.land_idle = 0u; fc.air_thr = 0u; fc.air_thr_ms = 0u; fc.land_ol = 0u;
    if (fc.have_v && fc.v.valid) fci_ground_here();
    else tofw_reset(&fc.tofw, fc.v.h);
    rcg_reset(&fc.rcg);
    hover_track_arm(PARAM(P_HOVER_THR));
    fc.hover = hover_track_value();               /* the law resets its loops when it sees the drone armed */
    if (g_fc_cfg.motors_arm) g_fc_cfg.motors_arm(1u);
    fci_event(PV2_EV_INFO, PV2_E_ARMED, 0);
}

void fci_test_stop(void)
{
    if (fc.test_motor && g_fc_cfg.motor_test) g_fc_cfg.motor_test(0u, 0.0f);
    fc.test_motor = 0u;
}

/* motors off, state back to the ground; the event says why (PV2_DISARM_*) */
void fci_disarm(uint8_t cause)
{
    fci_test_stop();
    if (g_fc_cfg.motors_arm) g_fc_cfg.motors_arm(0u);
    const uint8_t was = fc.armed;
    if (was) fci_tones_flight_end(cause);
    fc.armed = 0u;
    fc.autom = PV2_AUTO_NONE;
    fc.failsafe = 0u;
    fc.fs_long = fc.fs_short_hold = 0u;
    ll_release(&fc.ll);
    fc.in_air = 0u;                 /* motors off: not flying any more */
    fc.dbg_forced = 0u;
    fc.geofence = fc.pos_bad = 0u;
    fc.batt_lock = fc.esc_lost = fc.motor_out = 0u;
    ew_reset(&fc.ew);
    fc.land_idle = 0u; fc.air_thr = 0u; fc.air_thr_ms = 0u; fc.land_ol = 0u;
    ln_cancel(&fc.ln); memset(&fc.lno, 0, sizeof fc.lno);
    fl_cancel(&fc.fl); memset(&fc.flo, 0, sizeof fc.flo);
    if (was) hover_track_disarm(fc.flight_ms);
    if (was) fci_event(PV2_EV_INFO, PV2_E_FLIGHT_RECORD, fr_pack(&fc.rec, (uint16_t)(fc.br_total - fc.br_arm)));
    if (was) fci_event(PV2_EV_INFO, PV2_E_DISARMED, cause);
}

void fci_auto_disarm(uint32_t now)
{
    if (!fc.armed || fc.in_air || fc.autom == PV2_AUTO_LAUNCH || fc.autom == PV2_AUTO_STAND) return;       /* they have their own time */
    if (!fc.took_off && (now - fc.arm_ms) > FC_NO_TAKEOFF_MS) fci_disarm(PV2_DISARM_NO_TAKEOFF);
    else if (fc.took_off && (now - fc.landed_ms) > (uint32_t)(PARAM(P_AUTO_DISARM) * 1000.0f)) fci_disarm(PV2_DISARM_LANDED);
}

/* the motor test stops after its time, and when the link is lost */
void fci_test_end(uint32_t now)
{
    if (fc.test_motor && ((int32_t)(now - fc.test_until) >= 0 || fc.silence > FC_FS_SHORT_MS)) fci_test_stop();
}
