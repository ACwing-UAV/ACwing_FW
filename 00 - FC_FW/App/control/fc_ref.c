/**
 * @file  fc_ref.c
 * @brief Flight core: geofence and reference of the control law (ctl_api.h).
 */
#include "fc_int.h"
#include "motor_select.h"

/* ================================================================ geofence on the height */
/* top of the allowed space, in the h frame; *kind = EVENT 23 arg (0 alt, 1 ceiling). Indoors gfCeiling above the floor
 * that the ToF sees, or saw last (tof_watch.h) */
static float ceiling_h_kind(int32_t *kind)
{
    float c = fc.h_ref + PARAM(P_GF_MAX_ALT);
    int32_t k = 0;
    if (fci_area_indoor()) {
        const float ci = fc.tofw.floor_h + PARAM(P_GF_CEILING);
        if (ci < c) { c = ci; k = 1; }
    }
    if (kind) *kind = k;
    return c;
}
float fci_ceiling_h(void) { return ceiling_h_kind(0); }

/* geofence on the height (§6, gfMaxAlt / gfCeiling): *vz limited; flags and EVENT 23 */
static void geofence_vz(float *vz)
{
    int32_t gf_kind;
    const float ceil = ceiling_h_kind(&gf_kind);
    if (fc.v.h >= ceil && *vz > 0.0f) {
        *vz = (fc.v.h > ceil + 0.3f) ? -0.3f : 0.0f;
        if (fc.h_sp > ceil) fc.h_sp = ceil;
        if (fc.autom == PV2_AUTO_TAKEOFF) fc.to_target = fc.v.h;
        if (!fc.geofence) {
            fc.geofence = 1u;
            fc.failsafe |= PV2_FS_GEOFENCE;
            if (!fc.geofence_ev) { fci_event(PV2_EV_WARN, PV2_E_GEOFENCE_BREACH, gf_kind); fc.geofence_ev = 1u; }
        }
    } else if (fc.v.h < ceil - 0.2f && fc.geofence) {
        fc.geofence = 0u;
        if (!fc.fence.at) fc.failsafe &= (uint8_t)~PV2_FS_GEOFENCE;
        fc.geofence_ev = 0u;
    }
}

/* geofence on the height in a closed-loop vertical mode (§6): flags, EVENT 23, and the cut of a climb that the law
 * applies (ref.vz_ceiling). climbing: the reference asks to go up (a climb rate > 0, or a height above). */
static float geofence_ceiling(uint8_t climbing)
{
    float vz = climbing ? 1.0f : 0.0f;
    geofence_vz(&vz);
    return (climbing && vz <= 0.0f) ? vz : CTL_NO_LIMIT;
}

/* ================================================================ attitude and height */
/* collective from the throttle stick (ACRO / ANGLE, or no altitude estimate):
 * bottom = 0, centre = the learned hover, top = 1. Centre = hover makes the
 * change between the altitude-hold modes and the manual ones free of jumps:
 * the app puts the throttle stick at the centre when the mode changes in the
 * air (§6). */
static float collective(float stick)
{
    const float st = clampf(stick, -1.0f, 1.0f);
    return (st <= 0.0f) ? (st + 1.0f) * fc.hover : fc.hover + st * (1.0f - fc.hover);
}

float fci_speed_max(void)
{
    const float v = PARAM(P_MAX_HSPEED) * ((fc.autom == PV2_AUTO_RTH) ? 1.0f : beginner_k());
    return (fc.area_indoor && v > FC_INDOOR_HSPEED) ? FC_INDOOR_HSPEED : v;
}

/* what the drone must do, not how: fc.ref for the control law (ctl_api.h), fc.ref_sp for the app and the log */
static void ref_start(void)
{
    memset(&fc.ref_sp, 0, sizeof fc.ref_sp);
    fc.ref_sp.armed = fc.armed; fc.ref_sp.mode = fc.mode; fc.ref_sp.autom = fc.autom; fc.ref_sp.in_air = fc.in_air;
    memset(&fc.ref, 0, sizeof fc.ref);
    fc.ref.armed = fc.armed; fc.ref.in_air = fc.in_air;
    fc.ref.vz_ceiling = CTL_NO_LIMIT; fc.ref.thrust_max = 1.0f;
}

/* when the height to hold is the present one */
static void hold_from_here(void)
{
    /* entering HOLD / failsafe HOLD */
    if (fc.autom != fc.prev_autom && fc.autom == PV2_AUTO_HOLD) fc.h_sp = fc.v.h;
    fc.prev_autom = fc.autom;
    /* the height is back after a loss: the old setpoint may be metres away */
    const uint8_t alt = alt_ok();
    if (alt && !fc.prev_alt_ok) fc.h_sp = fc.v.h;
    fc.prev_alt_ok = alt;
}

/* attitude from the sticks (neutral when the RC is stale) */
static void ref_sticks(void)
{
    float tilt = indr_limit(fc.area_indoor, PARAM(P_MAX_TILT), INDR_MAX_TILT_DEG) * DEG2RAD;
    if (fc.autom != PV2_AUTO_RTH) tilt *= beginner_k();       /* the way home may be against the wind */
    if (fc.motor_out) tilt = fminf(tilt, FC_OUT_TILT_DEG * DEG2RAD);
    const float yawr = indr_limit(fc.area_indoor, PARAM(P_MAX_YAW_RATE), INDR_MAX_YAW_DPS) * beginner_k() * DEG2RAD;
    float fwd = fc.stick[2], right = fc.stick[3];
    fci_sticks_frame(&fwd, &right);
    fc.ref_sp.roll  = right * tilt;
    fc.ref_sp.pitch = fwd * tilt;
    /* a take-off from a slope starts with the tilt of the ground (cmd_takeoff) */
    if (fc.in_air && !fci_off_ground()) { fc.ref_sp.roll = fc.to_tilt[0]; fc.ref_sp.pitch = fc.to_tilt[1]; }
    fc.ref_sp.roll_rate  = fc.stick[3] * 4.0f * yawr;      /* ACRO: 4x the yaw rate scale */
    fc.ref_sp.pitch_rate = fc.stick[2] * 4.0f * yawr;
    fc.ref_sp.yaw_rate   = ml_yaw() ? -fc.stick[1] * yawr : 0.0f;            /* stick right = clockwise = -z (FLU) */
    fc.ref.att = (uint8_t)((fc.mode == PV2_MODE_ACRO && fc.autom == PV2_AUTO_NONE) ? CTL_ATT_RATE : CTL_ATT_ANGLE);
    fc.ref.tilt_max = tilt;
}

/* a program flies: the sticks at the centre ask for nothing, the turn is its own */
static void ref_guided(void)
{
    fc.ref_sp.roll = fc.ref_sp.pitch = 0.0f;
    fc.ref_sp.yaw_rate = fc.gd.yaw_rate;
}

/* hand launch (launch.c): motors stopped in the hand, then thrust and level attitude */
static void ref_launch(void)
{
    fc.ref_sp.motors_off = fc.ref.motors_off = fc.lno.motors_off;
    fc.ref_sp.roll = fc.ref_sp.pitch = fc.ref_sp.roll_rate = fc.ref_sp.pitch_rate = fc.ref_sp.yaw_rate = 0.0f;
    fc.ref.att = CTL_ATT_ANGLE;
    fc.ref.vert = CTL_V_COLLECTIVE;
    fc.ref.collective = fc.lno.motors_off ? 0.0f : fc.lno.thrust;
}

/* flip (flip.c): body rates while rotating, level otherwise; the collective of the phase */
static void ref_flip(void)
{
    fc.ref.att = fc.flo.rate_mode ? CTL_ATT_RATE : CTL_ATT_ANGLE;
    fc.ref_sp.roll = fc.ref_sp.pitch = 0.0f;
    fc.ref_sp.roll_rate = fc.flo.rate[0]; fc.ref_sp.pitch_rate = fc.flo.rate[1]; fc.ref_sp.yaw_rate = 0.0f;
    fc.ref.vert = CTL_V_COLLECTIVE;
    fc.ref.collective = clampf(fc.flo.collective, 0.0f, 1.0f);
}

/* no altitude estimate: open-loop descent, from the collective at the start to FC_LAND_OL_K x hover in
 * FC_LAND_OL_RAMP_MS (touchdown in air_ground_no_alt) */
static float descent_open_loop(uint32_t now)
{
    const uint8_t first = (uint8_t)!fc.land_ol;
    if (first) { fc.land_ol = 1u; fc.land_ol_t0 = now; fc.land_ol_from = fc.sp.thrust; }
    /* indoors the hover thrust is corrected with the accelerometer: one that is too high would climb to the
     * ceiling, and the motors stop there after 8 s */
    const float hov = fc.area_indoor ? hover_track_descent(first, fc.v.a_up) : fc.hover;
    const float k = clampf((float)(now - fc.land_ol_t0) / (float)FC_LAND_OL_RAMP_MS, 0.0f, 1.0f);
    return fc.land_ol_from + (FC_LAND_OL_K * hov - fc.land_ol_from) * k;
}

/* geofence also in the manual modes: the collective may not push above the ceiling. The climb rate
 * allowed falls with the distance to the ceiling (braking at FC_GF_BRAKE_A), so a full-throttle climb
 * stops in time; the law limits the collective only while it asks for less. */
static void manual_ceiling(void)
{
    const float d = fci_ceiling_h() - fc.v.h;
    fc.ref.vz_ceiling = (d > 0.0f) ? sqrtf(2.0f * FC_GF_BRAKE_A * d) : (d < -0.3f ? -0.3f : 0.0f);
    float vz_now = fc.v.vz;
    geofence_vz(&vz_now);                         /* flags and EVENT 23 at the ceiling */
}

/* no closed loop on the height: the collective itself */
static void ref_collective(uint32_t now)
{
    float thr;
    const uint8_t descent = (uint8_t)(fc.in_air && fc.autom == PV2_AUTO_LAND);
    if (!descent) fc.land_ol = 0u;
    if (!fc.in_air && (hold_mode() || fc.land_idle)) {
        thr = 0.0f;                                      /* hold modes take off with TAKEOFF; idle after a landing */
    } else if (descent) {
        thr = descent_open_loop(now);
    } else if (fc.in_air && fc.autom == PV2_AUTO_HOLD) {
        thr = fc.hover;                                   /* open-loop hover: drifts in height */
    } else if (fc.in_air && hold_mode()) {
        /* ALT_HOLD / POS_HOLD that lost the height: the stick still asks up or down, a little around the hover;
         * as a collective, a pilot descending with the stick down would stop the motors in the air */
        thr = fc.hover * (1.0f + FC_HOLD_OL_K * fc.stick[0]);
    } else {
        thr = collective(fc.stick[0]);                    /* ACRO / ANGLE */
        if (fc.in_air && alt_ok()) manual_ceiling();
    }
    fc.ref.vert = CTL_V_COLLECTIVE;
    fc.ref.collective = clampf(thr, 0.0f, 1.0f);
}

/* closed loop on the height: what to hold, or how fast to climb */
static void ref_height(uint32_t now)
{
    const float maxc = PARAM(P_MAX_CLIMB) * beginner_k();
    const float land = PARAM(P_LAND_SPEED);
    uint8_t climbing;
    fc.land_ol = 0u;
    switch (fc.autom) {
    case PV2_AUTO_TAKEOFF:
        fc.ref.vert = CTL_V_HEIGHT; fc.ref.h_sp = fc.to_target; fc.ref.vz_up = FC_TAKEOFF_VZ; fc.ref.vz_dn = land;
        climbing = (uint8_t)(fc.to_target > fc.v.h);
        fc.h_sp = fc.v.h;
        break;
    case PV2_AUTO_LAND:
        fc.ref.vert = CTL_V_CLIMB;
        fc.ref.vz_sp = -((has(PV2_S_TOF) && fc.v.tof_valid && fc.v.tof_h < 1.0f) ? FC_LAND_SLOW_VZ : land);
        if (fc.v.tof_ground) fc.ref.vz_sp = -FC_LAND_SLOW_VZ;
        climbing = 0u;
        fc.h_sp = fc.v.h;
        break;
    case PV2_AUTO_RTH:
        fc.ref.vert = CTL_V_HEIGHT; fc.ref.h_sp = fc.rth.h_sp; fc.ref.vz_up = PARAM(P_MAX_CLIMB); fc.ref.vz_dn = RTH_FAST_VZ;
        climbing = (uint8_t)(fc.rth.h_sp > fc.v.h);
        fc.h_sp = fc.v.h;
        break;
    case PV2_AUTO_HOLD:
        fc.ref.vert = CTL_V_HEIGHT; fc.ref.h_sp = fc.h_sp; fc.ref.vz_up = maxc; fc.ref.vz_dn = land;
        climbing = (uint8_t)(fc.h_sp > fc.v.h);
        break;
    case PV2_AUTO_GUIDED: {
        if (fc.gd_up != 0.0f) { fc.ref.vert = CTL_V_CLIMB; fc.ref.vz_sp = fc.gd_vz; climbing = (uint8_t)(fc.gd_vz > 0.0f); break; }
        const float v = fminf(fc.gd.runs ? fc.gd.v : GD_V_DEFAULT, maxc);
        fc.ref.vert = CTL_V_HEIGHT; fc.ref.h_sp = fc.h_sp; fc.ref.vz_up = v; fc.ref.vz_dn = v;
        climbing = (uint8_t)(fc.h_sp > fc.v.h);
        break;
    }
    default:                                 /* ALT_HOLD / POS_HOLD, pilot: climb rate */
        if (fabsf(fc.stick[0]) < 0.05f) {
            fc.ref.vert = CTL_V_HEIGHT; fc.ref.h_sp = fc.h_sp; fc.ref.vz_up = maxc; fc.ref.vz_dn = land;
            climbing = (uint8_t)(fc.h_sp > fc.v.h);
        } else {
            fc.ref.vert = CTL_V_CLIMB; fc.ref.vz_sp = fc.stick[0] * maxc; fc.h_sp = fc.v.h;
            climbing = (uint8_t)(fc.ref.vz_sp > 0.0f);
        }
        break;
    }
    fc.ref.vz_ceiling = geofence_ceiling(climbing);          /* may also lower fc.h_sp and the take-off target */

    /* take-off spool-up: thrust ramps from idle until the drone leaves the ground; the ramp is the upper limit of
     * the collective, so the integrator does not wind up */
    if (fc.autom == PV2_AUTO_TAKEOFF && !fc.to_lifted)
        fc.ref.thrust_max = fc.hover * (FC_TAKEOFF_THR0_K + FC_TAKEOFF_RAMP_K * (float)(now - fc.to_t0) * 1e-3f);
    fc.ref_sp.alt_ctrl = 1u;
    fc.ref_sp.h_sp = fc.h_sp;
}

static void ref_flight(uint32_t now)
{
    /* the pilot put the stick at the bottom after a touchdown: manual take-off allowed again */
    if (fc.land_idle && !ll_keeps(&fc.ll, 1u) && !fc.rc_stale && fc.stick[0] < FC_THR_LOW) fc.land_idle = 0u;
    if (fc.in_air && alt_ok() && (fc.autom != PV2_AUTO_NONE || hold_mode())) ref_height(now);
    else ref_collective(now);
}

void fci_setpoints(uint32_t now)
{
    ref_start();
    hold_from_here();
    ref_sticks();
    if (fc.armed) {
        if (fc.autom == PV2_AUTO_LAUNCH)    ref_launch();
        else if (fc.autom == PV2_AUTO_FLIP) ref_flip();
        else if (fc.autom == PV2_AUTO_STAND) fci_stand_ref();
        else {
            if (fc.autom == PV2_AUTO_GUIDED) ref_guided();
            ref_flight(now);
        }
    }
    fc.ref.roll = fc.ref_sp.roll; fc.ref.pitch = fc.ref_sp.pitch;
    fc.ref.rate[0] = fc.ref_sp.roll_rate; fc.ref.rate[1] = fc.ref_sp.pitch_rate; fc.ref.rate[2] = fc.ref_sp.yaw_rate;
}

/* ================================================================ position */
static uint8_t auto_holds_position(void)
{
    return (uint8_t)(fc.autom == PV2_AUTO_TAKEOFF || fc.autom == PV2_AUTO_LAND || fc.autom == PV2_AUTO_RTH ||
                     fc.autom == PV2_AUTO_HOLD || fc.autom == PV2_AUTO_GUIDED);
}

/* The GNSS measures on the ground too, but there a tilt only pushes the drone over: not before the lift-off, nor when
 * a landing touches */
static uint8_t gnss_holds(void) { return (uint8_t)(gnss() && fci_off_ground() && !fc.v.tof_ground && fc.touch_ms < FC_GNSS_TOUCH_MS); }
/* the flow is not usable below its minimum height, so it needs no such rule */
static uint8_t flow_holds(void) { return (uint8_t)(fc.have_v && fc.v.flow_usable && !(fc.failsafe & PV2_FS_FLOW)); }

/* the horizontal group of the reference: a velocity (zero = hold the point) while a position can be held */
void fci_horizontal_ref(void)
{
    ctl_ref_t *r = &fc.ref;
    const uint8_t wanted = (uint8_t)(fc.mode == PV2_MODE_POS_HOLD || auto_holds_position());
    /* a position needs a source that measures here, and the height held by the altitude loop */
    fc.ref_sp.pos_hold = (uint8_t)(fc.armed && fc.in_air && fc.ref_sp.alt_ctrl && wanted && (gnss_holds() || flow_holds()));
    if (!fc.ref_sp.pos_hold) { r->horiz = CTL_H_NONE; return; }
    const uint8_t home = (uint8_t)(fc.autom == PV2_AUTO_RTH);
    const uint8_t guided = (uint8_t)(fc.autom == PV2_AUTO_GUIDED);
    const float vmax = fci_speed_max();
    /* the pilot moves the drone only in POS_HOLD; an automatic action holds the point */
    const uint8_t pilot = (uint8_t)(fc.autom == PV2_AUTO_NONE && !fc.rc_stale);
    r->horiz = CTL_H_VELOCITY;
    r->v_max = vmax;
    float fwd = fc.stick[2], right = fc.stick[3];
    fci_sticks_frame(&fwd, &right);
    r->vel_sp[0] = pilot ? fwd * vmax : 0.0f;                  /* pitch stick + forward  */
    r->vel_sp[1] = pilot ? -right * vmax : 0.0f;         /* roll stick + right = -y */
    if (home) fci_rth_velocity(r->vel_sp);
    r->vel_exact = guided;
    if (guided) { r->vel_sp[0] = fc.gd.vel[0]; r->vel_sp[1] = fc.gd.vel[1]; r->acc_ff[0] = fc.gd.acc[0]; r->acc_ff[1] = fc.gd.acc[1]; }
    if (pilot || guided) fci_fence_cut(r->vel_sp);
}

/* ================================================================ control law */
/* the control law (ctl_api.h): the state and the reference in, the status out; fc_setpoint() is the manager
 * part of the reference with what the law did (collective, attitude targets, climb rate) */
void fci_control_step(uint32_t dt_ms)
{
    ctl_vehicle_t veh;
    veh.h_valid = (uint8_t)(fc.have_v && fc.v.valid);
    veh.h = fc.v.h; veh.vz = fc.v.vz; veh.a_up = fc.v.a_up;
    veh.cos_tilt = fc.have_v ? fc.v.cos_tilt : 1.0f; veh.yaw = fc.v.yaw - fc.v.decl;
    veh.pos_valid = gnss();
    veh.pos[0] = fc.v.pos[0]; veh.pos[1] = fc.v.pos[1]; veh.pos_epoch = fc.v.pos_epoch;
    veh.vel_valid = (uint8_t)(veh.pos_valid || (fc.have_v && fc.v.flow_usable));
    const float *const vel = veh.pos_valid ? fc.v.vel_h : fc.v.vel_b;
    veh.vel_b[0] = vel[0]; veh.vel_b[1] = vel[1];
    ctl_io_feed_vehicle(&veh);
    ctl_io_feed_hover(fc.hover);
    ctl_io_feed_thrust_share(ml_share());
    ctl_io_set_ref(&fc.ref);
    ctl_io_outer((float)dt_ms * 1e-3f);
    ctl_status_t st;
    ctl_get_status(&st);
    fc_setpoint_t sp = fc.ref_sp;
    sp.thrust = fc.ref.armed ? st.collective : 0.0f;
    if (fc.ref.horiz == CTL_H_VELOCITY) { sp.roll = st.roll; sp.pitch = st.pitch; }
    if (sp.alt_ctrl) sp.vz_sp = st.vz_sp;
    fc.sp = sp;
    fc.ctl_sat = st.saturated;
}
