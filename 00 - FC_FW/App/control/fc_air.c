/**
 * @file  fc_air.c
 * @brief Flight core: in the air or on the ground, and when the hover thrust can be learned.
 */
#include "fc_int.h"

void fci_lift_off(void)
{
    fc.lift_ms = fc.now;
    fc.in_air = 1u; fc.took_off = 1u; fc.landed = 0u; fc.touch_ms = fc.floor_ms = 0u; fc.land_idle = 0u;
    fc.desc_ms = fc.sink_ms = 0u;
}

static void touch_down(uint32_t now)
{
    fc.in_air = 0u;
    fc.landed = 1u;
    fc.air_thr = 0u; fc.air_thr_ms = 0u; fc.land_ol = 0u;
    /* motors at idle until disarm, or until the pilot puts the stick at the bottom
     * (then a manual take-off is possible again): after an automatic landing the
     * stick may stand at the centre, which would be about hover thrust (§7.3) */
    fc.land_idle = 1u;
    if (fc.autom == PV2_AUTO_LAND) fci_event(PV2_EV_INFO, PV2_E_LANDED, 0);
    else fr_put_down(&fc.rec);
    fc.autom = PV2_AUTO_NONE;
    fc.landed_ms = now;
    fc.touch_ms = fc.floor_ms = 0u;
    fc.desc_ms = fc.sink_ms = 0u;
}

/* no lift-off: back on the ground, motors at idle, as after a touchdown: in ACRO / ANGLE a stick at the centre is the
 * hover thrust, and the drone would take off by itself */
static void takeoff_abort(uint32_t now)
{
    fc.autom = PV2_AUTO_NONE;
    fc.in_air = 0u;
    fc.land_idle = 1u;
    fc.took_off = 0u;
    fc.arm_ms = now;                              /* the no-take-off auto-disarm counts again */
    fci_event(PV2_EV_WARN, PV2_E_TAKEOFF_ABORTED, 0);
}

/* ---- in air / on ground without an altitude estimate (no baro / ToF, or not valid) ----
 * Lift-off: the collective commanded at the previous step stays above
 * FC_AIR_THR_K x hover for FC_AIR_MS. Touchdown: stick at the bottom for
 * FC_TOUCH_MS_NO_TOF in ACRO / ANGLE (the collective is zero there; in the hold
 * modes it is only a descent, so FC_LAND_OL_MS). The open-loop LAND ends after
 * FC_LAND_OL_MS with the motors off: nothing tells whether it is on the floor,
 * so it must not go on at idle until somebody disarms. Without
 * this the drone flown by hand stays "on the ground": no in-air failsafe, and the
 * 10 s no-take-off auto-disarm would stop the motors in flight. */
static void air_ground_no_alt(uint32_t now, uint32_t dt)
{
    if (fc.autom == PV2_AUTO_TAKEOFF) {                    /* lost the estimate */
        if (fc.in_air && !fc.to_lifted) { takeoff_abort(now); return; }      /* on the floor or a few cm above it: down, no open-loop hover */
        fc.autom = fc.in_air ? PV2_AUTO_HOLD : PV2_AUTO_NONE;
    }
    if (!fc.in_air) {
        if (!fc.land_idle && fc.sp.thrust > FC_AIR_THR_K * fc.hover) {
            fc.air_thr_ms += dt;
            if (fc.air_thr_ms >= FC_AIR_MS) { fci_lift_off(); fc.air_thr = 1u; }
        } else fc.air_thr_ms = 0u;
        return;
    }
    if (fc.land_ol && (now - fc.land_ol_t0) > ll_blind_ms(fc.area_indoor, FC_LAND_OL_MS)) { touch_down(now); fci_disarm(PV2_DISARM_LANDED); return; }
    const uint8_t low = (uint8_t)(!fc.rc_stale && fc.stick[0] < FC_THR_LOW && fc.autom == PV2_AUTO_NONE);
    if (low) fc.touch_ms += dt; else fc.touch_ms = 0u;
    if (fc.touch_ms > (hold_mode() ? FC_LAND_OL_MS : FC_TOUCH_MS_NO_TOF)) touch_down(now);
}

/* bench override (no altitude sensor, or forced): debugger flag; 1 = nothing else decides */
static uint8_t bench_air(uint32_t now)
{
    if (fc.armed && g_fc_dbg_in_air && !fc.in_air) {
        fci_lift_off(); fc.dbg_forced = 1u;
        if (fc.autom == PV2_AUTO_TAKEOFF) fc.autom = PV2_AUTO_NONE;
        return 1u;
    }
    if (fc.dbg_forced) {
        if (!g_fc_dbg_in_air && fc.in_air) { fc.dbg_forced = 0u; touch_down(now); }
        return 1u;
    }
    return 0u;
}

static void takeoff_progress(uint32_t now, float dh)
{
    if (!fc.to_lifted) {
        if (dh > FC_LIFTOFF_DH) fc.to_lifted = 1u;
        else if ((now - fc.to_t0) > FC_LIFTOFF_TIMEOUT_MS) { takeoff_abort(now); return; }
    }
    if (fc.v.h >= fc.to_target - 0.05f) {
        /* target reached: hold it in the mode the sensors allow (§7.2) */
        fc.autom = PV2_AUTO_NONE;
        fc.mode = pos_source() ? PV2_MODE_POS_HOLD : PV2_MODE_ALT_HOLD;
        fc.h_sp = fc.to_target;
        fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
    }
}

static uint8_t descent_commanded(void)
{
    if (fc.autom == PV2_AUTO_LAND) return 1u;
    if (fc.autom != PV2_AUTO_NONE) return 0u;
    return (uint8_t)(fc.stick[0] < (hold_mode() ? -0.3f : -0.9f));
}

/* touchdown: descent commanded, no vertical motion, close to the floor */
static void touchdown_check(uint32_t now, uint32_t dt)
{
    const uint8_t descending = descent_commanded();
    const uint8_t tof = (uint8_t)(has(PV2_S_TOF) && (fc.v.tof_valid || fc.v.tof_ground));
    /* no ToF, no height above the floor. Before #98 "near" was always 1: |vz| < 0.12 m/s for 1 s with a descent
     * commanded meant touchdown at any height (a board held by hand, a drone that had not started to sink yet).
     * Now the drone must have sunk since the descent was commanded (or the descent has been commanded for
     * FC_TOUCH_NOSINK_MS: it was already down), and it must stay put although the collective is well under the
     * hover thrust: something holds it up, the ground. */
    if (descending) {
        if (fc.desc_ms < FC_TOUCH_NOSINK_MS) fc.desc_ms += dt;
        if (fc.sink_ms < FC_TOUCH_SINK_MS && fc.v.vz < -FC_TOUCH_SINK_VZ) fc.sink_ms += dt;
    } else fc.desc_ms = fc.sink_ms = 0u;
    const uint8_t near = tof ? (uint8_t)(fc.v.tof_ground || fc.v.tof_h < 0.08f)
                             : (uint8_t)((fc.sink_ms >= FC_TOUCH_SINK_MS || fc.desc_ms >= FC_TOUCH_NOSINK_MS) &&
                                         fc.sp.thrust < fc.hover * (1.0f - FC_TOUCH_DTHR_K_NO_TOF));
    if (descending && near && fabsf(fc.v.vz) < FC_TOUCH_VZ) fc.touch_ms += dt;
    else fc.touch_ms = 0u;
    /* the ToF sees the floor and the motors hold less than half the weight: down, also with a wrong vertical speed */
    if (descending && has(PV2_S_TOF) && fc.v.tof_ground && fc.sp.thrust < FC_TOUCH_THR_K * fc.hover) fc.floor_ms += dt;
    else fc.floor_ms = 0u;
    if (fc.touch_ms > (tof ? FC_TOUCH_MS : FC_TOUCH_MS_NO_TOF) || fc.floor_ms > FC_TOUCH_MS) touch_down(now);
}

/* off the ground by the height alone: only where the stick gives the thrust, or in a locked landing that touched too soon.
 * In a hold mode the drone takes off with TAKEOFF; without, a hand lifts it, or the barometer drifts, and the height loop
 * would start the motors */
static uint8_t may_lift_off(void) { return (uint8_t)((!hold_mode() && !fc.land_idle) || ll_keeps(&fc.ll, 1u)); }

/* ---- in air / on ground ---- */
void fci_air_ground(uint32_t now, uint32_t dt)
{
    /* hand launch: held in the hand, lifted, thrown: launch.c decides when the drone flies. Flip: inverted, the
     * ToF and the touchdown test mean nothing until it is level again. On the tuning stand it never flies */
    if (fc.autom == PV2_AUTO_LAUNCH || fc.autom == PV2_AUTO_FLIP || fc.autom == PV2_AUTO_STAND) return;
    if (bench_air(now) || !fc.armed) return;
    if (!alt_ok()) { air_ground_no_alt(now, dt); return; }
    fc.air_thr = 0u; fc.air_thr_ms = 0u;
    /* armed without a height, which is back: the ground is here, not where the last flight left it */
    if (!fc.in_air && !fc.took_off && !fc.prev_alt_ok) fci_ground_here();

    /* landed on something higher or lower than the take-off: that is the ground now. For a while, because the baro
     * jumps when the propellers stop blowing on the floor. Without this the drone took off again by itself */
    if (!fc.in_air && fc.land_idle && fc.landed && (now - fc.landed_ms) < FC_GROUND_SETTLE_MS) fc.h_ground = fc.v.h;
    const float dh = fc.v.h - fc.h_ground;
    if (fc.in_air) {
        if (fc.autom == PV2_AUTO_TAKEOFF) takeoff_progress(now, dh);       /* no touchdown while taking off */
        else touchdown_check(now, dt);
    } else if (dh > FC_LIFTOFF_DH + 0.05f && !fc.v.tof_ground && may_lift_off()) {
        fci_lift_off();
        if (ll_keeps(&fc.ll, 1u)) fc.autom = PV2_AUTO_LAND;      /* off the floor after a locked landing: it goes on */
    }
}

/* ================================================================ hover thrust */
static uint8_t hover_airborne(uint32_t now)
{
    /* not while the debugger forces "in the air" (g_fc_dbg_in_air): a board on the bench has zero acceleration at
     * any thrust, so the estimate would follow the thrust up to its clamp (#95: 0.84, "Hover thrust abnormal") */
    return (uint8_t)(fc.in_air && !fc.dbg_forced && alt_ok() && !fc.v.tof_ground && fc.autom != PV2_AUTO_LAUNCH && fc.autom != PV2_AUTO_FLIP &&
        (now - fc.lift_ms) > FC_HOVER_SPOOL_MS &&
        !(fc.autom == PV2_AUTO_TAKEOFF && !fc.to_lifted) &&
        !(fc.v.tof_valid && fc.v.tof_h < FC_HOVER_MIN_TOF_H) &&
        !fc.geofence && !fc.land_idle);
}

void fci_hover_update(uint32_t now)
{
    hover_gate_t g;
    g.airborne = hover_airborne(now);
    g.saturated = fc.ctl_sat;                         /* the collective at a limit of the law */
    g.a_up = fc.v.a_up;
    g.thrust = fc.sp.thrust;
    g.cos_tilt = fc.v.cos_tilt;
    g.vz = fc.v.vz;
    if (hover_track_step(now, fc.armed, &g))
        fci_event(PV2_EV_WARN, PV2_E_HOVER_THRUST, (int32_t)(hover_track_value() * 1000.0f + 0.5f));
    fc.hover = hover_track_value();
}
