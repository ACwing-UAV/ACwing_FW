/**
 * @file  fc_home.c
 * @brief Flight core: return to home (rth.h) and largest distance from it (dist_fence.h).
 */
#include "fc_int.h"

/* ================================================================ return to home */
static void rth_inputs(rth_in_t *in, float dt)
{
    memset(in, 0, sizeof *in);
    in->dt = dt;
    in->pos_ok = fci_home_vector(in->home);
    in->h_ok = alt_ok();
    in->speed = sqrtf(fc.v.vel_h[0] * fc.v.vel_h[0] + fc.v.vel_h[1] * fc.v.vel_h[1]);
    in->h = fc.v.h; in->h_home = fc.h_ref; in->h_top = fci_ceiling_h();
    in->alt = PARAM(P_RTH_ALT);
    in->v_max = PARAM(P_MAX_HSPEED); in->vz_up = PARAM(P_MAX_CLIMB);
    in->wait_s = (PARAM(P_FS_GPS_LOST) > 1.5f) ? 0.0f : PARAM(P_FS_HOVER_TIME);
}

/* whoever asked for it (app, battery, silence, distance) only sets fc.autom */
void fci_rth_service(uint32_t dt_ms)
{
    const uint8_t was = fc.rth_on;
    fc.rth_on = (uint8_t)(fc.armed && fc.in_air && fc.autom == PV2_AUTO_RTH);
    if (!fc.rth_on) return;
    rth_in_t in;
    rth_inputs(&in, (float)dt_ms * 1e-3f);
    if (!was) {
        rth_start(&fc.rth, &in);
        fc.sticks_wait = 1u;
        fci_event(PV2_EV_INFO, PV2_E_RTH_STARTED, 0);
    }
    rth_step(&fc.rth, &in);
    if (fc.rth.phase != RTH_LAND) return;
    fc.autom = PV2_AUTO_LAND;
    fc.touch_ms = 0u;
    fc.rth_on = 0u;
    if (fc.rth.why == RTH_AWAY) fc.pos_bad = 1u;             /* the landing keeps level instead */
    if (fc.rth.why != RTH_HOME) fci_event(PV2_EV_ERROR, PV2_E_RTH_STOPPED, fc.rth.why);
}

uint16_t fci_rth_eta(void)
{
    if (!rth_ready() || !fc.armed || !fc.in_air) return 0xFFFFu;
    rth_in_t in;
    rth_inputs(&in, 0.0f);
    return (uint16_t)clampf(rth_eta(&in, PARAM(P_LAND_SPEED)) + 0.5f, 0.0f, 65534.0f);
}

/* ================================================================ largest distance */
/* room left and direction away from home; 0 = not known, so there is no limit */
static uint8_t fence(float *room, float out[2])
{
    float d[2];
    if (!fci_home_vector(d)) return 0u;
    const float m = sqrtf(d[0] * d[0] + d[1] * d[1]);
    if (m < 1.0f) return 0u;
    out[0] = -d[0] / m; out[1] = -d[1] / m;
    *room = PARAM(P_GF_MAX_DIST) - m;
    return 1u;
}

/* gfAction at the limit; stopping there is the rule of every action */
static void at_the_limit(void)
{
    const int act = (int)(PARAM(P_GF_ACTION) + 0.5f);
    fci_event(PV2_EV_WARN, PV2_E_GEOFENCE_BREACH, 2);
    if (act == 0 || fc.autom != PV2_AUTO_NONE) return;
    fc.autom = (act == 2 && rth_ready()) ? PV2_AUTO_RTH : PV2_AUTO_HOLD;
    if (fc.autom == PV2_AUTO_RTH) fr_cause(&fc.rec, FR_FENCE);
    fc.sticks_wait = 1u;
}

/* The modes without a position cannot stop at a point: too fast for the room left, the drone goes to POS_HOLD, where
 * fci_fence_cut() does it. The pilot may choose the mode again, on the way back too */
static void take_over(float room, const float out[2])
{
    if (fc.mode == PV2_MODE_POS_HOLD || fc.autom != PV2_AUTO_NONE) return;
    if (fc.v.vel_h[0] * out[0] + fc.v.vel_h[1] * out[1] <= df_speed(room)) return;
    fc.mode = PV2_MODE_POS_HOLD; fc.h_sp = fc.v.h;
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
}

void fci_fence_service(void)
{
    float room, out[2];
    if (!fc.armed || !fci_off_ground() || !alt_ok() || !fence(&room, out)) fc.fence.at = 0u;
    else {
        take_over(room, out);
        if (df_step(&fc.fence, room)) at_the_limit();
    }
    if (fc.fence.at) fc.failsafe |= PV2_FS_GEOFENCE;
    else if (!fc.geofence) fc.failsafe &= (uint8_t)~PV2_FS_GEOFENCE;
}

static void to_heading(float v[2])
{
    const float yaw = fc.v.yaw - fc.v.decl, c = cosf(yaw), s = sinf(yaw), n = v[0];
    v[0] = c * n + s * v[1]; v[1] = -s * n + c * v[1];
}

void fci_fence_cut(float vel[2])
{
    float room, out[2];
    if (!fence(&room, out)) return;
    to_heading(out);
    df_cut(vel, out, df_speed(room));
}

void fci_rth_velocity(float vel[2])
{
    vel[0] = fc.rth.vel[0]; vel[1] = fc.rth.vel[1];
    to_heading(vel);
}
