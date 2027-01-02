/**
 * @file  fc_guided.c
 * @brief Flight core: guided mode (ADR 0033). guided.c moves, this decides who may ask, how far, and when it ends.
 *
 * The pilot keeps the sticks: moving one gives the drone back at once. Every other automatic action, a landing of a failsafe
 * first of all, only sets fc.autom, and this mode is over.
 */
#include "fc_int.h"
#include "motor_select.h"

#define GUIDED_LOW_H   0.4f                  /* m over the floor: lowest height that an order may ask for */
#define GUIDED_TOP_M   0.2f                  /* m below the ceiling of the geofence */

/* the horizontal velocity is measured, and the law can use it */
static uint8_t measured(void)
{
    return (uint8_t)(alt_ok() && (gnss() || (fc.have_v && fc.v.flow_usable && !(fc.failsafe & PV2_FS_FLOW))));
}

static void look(gd_in_t *in, uint32_t dt_ms)
{
    const uint8_t sat = gnss();
    const float *const v = sat ? fc.v.vel_h : fc.v.vel_b;
    memset(in, 0, sizeof *in);
    in->dt_ms = dt_ms;
    in->vel_ok = measured();
    in->vel[0] = v[0]; in->vel[1] = v[1];
    in->yaw = fc.v.yaw - fc.v.decl;
    in->pos_ok = sat; in->epoch = fc.v.pos_epoch;
    in->pos[0] = fc.v.pos[0]; in->pos[1] = fc.v.pos[1];
    in->climb = fc.h_sp - fc.v.h;
    in->v_max = fci_speed_max();
    in->yaw_max = ml_yaw() ? indr_limit(fc.area_indoor, PARAM(P_MAX_YAW_RATE), INDR_MAX_YAW_DPS) * beginner_k() * DEG2RAD : 0.0f;
    in->near_m = sat ? 0.8f : 0.1f;               /* the position of the receiver wanders by about a metre */
    in->near_v = sat ? 0.4f : 0.1f;
    in->radius = fc.gd_radius;
}

/* ================================================================ commands */
/* only out of a normal flight or a hover: not of a take-off, a landing, a return or a flip */
uint8_t fci_guided_busy(void)
{
    return (uint8_t)((fc.autom != PV2_AUTO_NONE && fc.autom != PV2_AUTO_HOLD) || fc.motor_out || !fci_pilot_link_ok());
}

uint8_t fci_guided_refusal(void)
{
    if (!fc.armed || !fci_off_ground()) return PV2_R_NOT_ARMED;
    if (fc.radio_ctrl) return PV2_R_RADIO_OVERRIDE;
    if (fc.batt_level >= PV2_BATT_CRITICAL || fci_batt_unusable()) return PV2_R_BATTERY_LOW;
    if (!measured()) return PV2_R_SENSOR_MISSING;
    if (fc.rc_stale || fci_sticks_moved(fc.stick[0])) return PV2_R_STICKS;
    return PV2_R_NONE;
}

void fci_guided_start(uint8_t radius_m)
{
    gd_in_t in;
    fc.h_sp = fc.v.h;
    look(&in, 0u);
    gd_start(&fc.gd, &in);
    fc.gd_radius = (float)(radius_m ? radius_m : FC_GUIDED_RADIUS);
    fc.gd_thr = fc.stick[0];
    fc.gd_id = fc.gd_last = 0u;
    fc.gd_up = fc.gd_vz = 0.0f;
    fc.gd_on = 1u;
    fc.fs_short_hold = fc.rfs_hold = 0u;
    fc.autom = PV2_AUTO_GUIDED;
    if (fc.mode == PV2_MODE_POS_HOLD) return;
    fc.mode = PV2_MODE_POS_HOLD;                                    /* what the pilot gets back with the sticks */
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
}

/* PV2_R_NONE, or PV2_R_OUT_OF_RANGE: outside the circle, or too low, or too high */
uint8_t fci_guided_order(uint8_t id, const gd_order_t *o)
{
    const float floor = fc.area_indoor ? fc.tofw.floor_h : fc.h_ref, h = fc.h_sp + o->up;
    if ((o->fwd != 0.0f || o->left != 0.0f) && gd_reach(&fc.gd, o->fwd, o->left) > fc.gd_radius) return PV2_R_OUT_OF_RANGE;
    if (o->up > 0.0f && h > fci_ceiling_h() - GUIDED_TOP_M) return PV2_R_OUT_OF_RANGE;
    if (o->up < 0.0f && h < floor + GUIDED_LOW_H) return PV2_R_OUT_OF_RANGE;
    gd_order(&fc.gd, o->fwd, o->left, o->turn, o->v);
    fc.h_sp = h;
    fc.gd_id = fc.gd_last = id;
    return PV2_R_NONE;
}

/* a velocity: nothing is refused for where it leads, the drone stops at the limits */
void fci_guided_velocity(const gd_order_t *o)
{
    const float most = PARAM(P_MAX_CLIMB) * beginner_k();
    gd_velocity(&fc.gd, o->fwd, o->left, o->turn);
    fc.gd_up = clampf(o->up, -most, most);
}

/* ================================================================ every step */
/* the vertical speed of the program, slower and slower towards the same two limits as an order. Not a height that runs ahead: the drone
 * follows one late, and would go on for as much after the program has stopped (0.25 m, sitl) */
static void climb(void)
{
    const float low = (fc.area_indoor ? fc.tofw.floor_h : fc.h_ref) + GUIDED_LOW_H, top = fci_ceiling_h() - GUIDED_TOP_M;
    if (fc.gd.cmd_ms > GD_V_KEEP_MS) fc.gd_up = 0.0f;
    fc.gd_vz = clampf(fc.gd_up, -fmaxf(fc.v.h - low, 0.0f), fmaxf(top - fc.v.h, 0.0f));
    if (fc.gd_up != 0.0f) fc.h_sp = clampf(fc.v.h, low, fmaxf(top, low));            /* held when it stops */
}

static void over(uint8_t why, uint8_t next)
{
    fc.gd_on = 0u;
    fc.autom = next;
    /* a program that ends with a landing is not a warning */
    const uint8_t calm = (uint8_t)(why == PV2_GUIDED_COMMAND || (why == PV2_GUIDED_OTHER && !fc.gd_id));
    fci_event(calm ? PV2_EV_INFO : PV2_EV_WARN, PV2_E_GUIDED_ENDED, (int32_t)(((uint32_t)why << 8) | fc.gd_id));
    fc.gd_id = 0u;
}

void fci_guided_stop(void) { if (fc.gd_on) over(PV2_GUIDED_COMMAND, PV2_AUTO_HOLD); }

void fci_guided_service(uint32_t dt_ms)
{
    if (!fc.gd_on) return;
    if (!fc.armed || fc.autom != PV2_AUTO_GUIDED) { over(PV2_GUIDED_OTHER, fc.autom); return; }
    if (fc.radio_ctrl || fci_sticks_moved(fc.gd_thr)) { over(PV2_GUIDED_STICKS, PV2_AUTO_NONE); return; }
    if (fc.motor_out) { over(PV2_GUIDED_OTHER, PV2_AUTO_HOLD); return; }
    gd_in_t in;
    climb();
    look(&in, dt_ms);
    switch (gd_step(&fc.gd, &in)) {
    case GD_DONE:
        fci_event(PV2_EV_INFO, PV2_E_GUIDED_DONE, fc.gd_id);
        fc.gd_id = 0u;
        break;
    case GD_NO_POSITION: over(PV2_GUIDED_NO_POSITION, PV2_AUTO_HOLD); break;
    case GD_STUCK:       over(PV2_GUIDED_STUCK, PV2_AUTO_HOLD); break;
    default: break;
    }
}
