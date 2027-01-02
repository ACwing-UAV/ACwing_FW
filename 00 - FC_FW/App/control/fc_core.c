/**
 * @file  fc_core.c
 * @brief Flight core: queues, one step, snapshot (see fc_core.h, and fc_int.h for the other files). Behavioural
 *        reference: the app simulator src/sim/simDrone.ts (exec(), stepFlight()).
 */
#include "fc_int.h"
#include "latest.h"
#include "rc_switches.h"

volatile uint8_t g_fc_dbg_in_air;
volatile uint8_t g_fc_dbg_no_alt;

SPSC_DEFINE(s_cmdq, fc_cmd_t,   8u);
SPSC_DEFINE(s_resq, fc_res_t,   8u);
SPSC_DEFINE(s_evq,  fc_event_t, 16u);
SPSC_DEFINE(s_batq, fc_batt_sig_t, 8u);

fc_ctx_t    fc;
fc_config_t g_fc_cfg;

/* ---- published snapshot ---- */
static fc_state_t s_snap;                       /* being filled */
LATEST_DEFINE(s_state, fc_state_t);

void fc_init(const fc_config_t *cfg)
{
    g_fc_cfg = *cfg;
    if (g_fc_cfg.n_motors == 0u || g_fc_cfg.n_motors > 8u) g_fc_cfg.n_motors = 4u;
    memset(&fc, 0, sizeof fc);
    fc.sensors = cfg->sensors;
    fc.mode = PV2_MODE_ANGLE;
    fc.radio_sil = UINT32_MAX;
    fc.rc_stale = 1u;
    fc.last_thr = -1.0f;
    fc.batt_stale = cfg->batt_monitor;      /* unknown until the first heartbeat */
    g_fc_dbg_in_air = 0u; g_fc_dbg_no_alt = 0u;
    spsc_reset(&s_cmdq); spsc_reset(&s_resq); spsc_reset(&s_evq); spsc_reset(&s_batq);
    ia_init(); rfs_init(); rsw_init();
    hover_track_init();
    fc.hover = hover_track_value();
    ctl_io_init();                         /* the control law (ADR 0013): default cascade, or the one of ctlLaw */
    ctl_io_feed_hover(fc.hover);
}

/* ================================================================ other tasks */
int  fc_batt_signal(const fc_batt_sig_t *b) { return spsc_push(&s_batq, b); }
void fc_batt_heartbeat(uint32_t now)       { fc.batt_hb_ms = now; SPSC_BARRIER(); fc.batt_hb_set = 1u; }
void fc_bridge_resets(uint16_t total)  { fc.br_total = total; }
void fc_set_sensors(uint16_t sensors) { fc.sensors = sensors; }

/* The task that writes has a lower priority than the core: between the two lines below the core either sees the flag and
 * refuses, or has armed already */
int fc_flash_begin(void)
{
    fc.flash_busy = 1u;
    SPSC_BARRIER();
    if (!fc.armed) return 0;
    fc.flash_busy = 0u;
    return -1;
}

void fc_flash_end(void) { fc.flash_busy = 0u; }

void fc_set_fw_busy(uint8_t busy) { fc.fw_busy = busy; }

void fc_set_ground_info(uint8_t ready, uint8_t batt_fail, uint8_t calibrating)
{
    fc.checks_ready = ready; fc.batt_fail = batt_fail; fc.calibrating = calibrating;
}

uint8_t fc_is_core_op(uint8_t op)
{
    switch (op) {
    case PV2_OP_ARM: case PV2_OP_DISARM: case PV2_OP_TAKEOFF: case PV2_OP_LAND:
    case PV2_OP_RTH: case PV2_OP_HOLD: case PV2_OP_KILL: case PV2_OP_SET_MODE:
    case PV2_OP_MOTOR_TEST: case FC_OP_MOTOR_STOP: case PV2_OP_LAUNCH: case PV2_OP_FLIP: case PV2_OP_FIND: case PV2_OP_STAND:
    case PV2_OP_GUIDED: case PV2_OP_MOVE: case PV2_OP_VELOCITY:
        return 1u;
    default:
        return 0u;
    }
}

int fc_post(const fc_cmd_t *c)            { return spsc_push(&s_cmdq, c); }
int fc_take_result(fc_res_t *r)           { return spsc_pop(&s_resq, r); }
int fc_take_event(fc_event_t *e)          { return spsc_pop(&s_evq, e); }

void fc_snapshot(fc_state_t *out) { (void)latest_get(&s_state, out); }

/* ---- the AppTask, which carries the commands of the app ---- */
void fc_app_alive(uint32_t now) { fc.app_ms = now; SPSC_BARRIER(); fc.app_ever = 1u; }

uint32_t fci_app_task_silence(uint32_t now) { return fc.app_ever ? age_ms(now, fc.app_ms) : 0u; }

uint8_t fc_app_stuck(uint32_t now)
{
    return (uint8_t)(!fc.armed && !fc.test_motor && fci_app_task_silence(now) > FC_APP_STUCK_MS);
}

uint8_t fc_armed(void) { return fc.armed; }

/* ================================================================ the ImuTask */
void fc_setpoint(fc_setpoint_t *out)  { *out = fc.sp; }
uint8_t fc_mag_hold(void)             { return (uint8_t)(fc.armed && fc.area_indoor); }
uint8_t fc_vector_hold(void)          { return (uint8_t)(fc.autom == PV2_AUTO_FLIP && fc.flo.vector_hold); }

void fc_raise_event(uint8_t level, uint16_t code, int32_t arg) { fci_event(level, code, arg); }

void fc_imu_lost(void) { if (fc.armed) fci_disarm(PV2_DISARM_IMU); }

void fc_control_bad(void) { if (fc.armed) fci_disarm(PV2_DISARM_CONTROL); }

/* ================================================================ inside the flight core */
int fci_next_cmd(fc_cmd_t *c)        { return spsc_pop(&s_cmdq, c); }
int fci_next_batt(fc_batt_sig_t *b)  { return spsc_pop(&s_batq, b); }

void fci_event(uint8_t level, uint16_t code, int32_t arg)
{
    const fc_event_t e = { level, code, arg };
    (void)spsc_push(&s_evq, &e);             /* full: the AppTask is stalled, nothing to do */
    if (g_fc_cfg.on_event) g_fc_cfg.on_event(&e);
}

void fci_result(const fc_cmd_t *c, uint8_t res, uint8_t why)
{
    if (c->op == FC_OP_MOTOR_STOP) return;   /* internal: no ACK */
    if (res == PV2_ACK_REJECTED && (c->op == PV2_OP_ARM || c->op == PV2_OP_LAUNCH || c->op == PV2_OP_STAND)) fci_tones_refused();
    if (fc.exec_radio) {                      /* radio switch: no ACK, a refusal is an EVENT (the app shows why) */
        if (res != PV2_ACK_OK) fci_event(PV2_EV_WARN, PV2_E_RADIO_REFUSED, (int32_t)(((uint32_t)c->op << 8) | why));
        return;
    }
    const fc_res_t r = { c->op, c->seq, res, why };
    (void)spsc_push(&s_resq, &r);
}

static void bridge_events(void)
{
    const uint16_t n = fc.br_total;
    if (n == fc.br_seen) return;
    fc.br_seen = n;
    fci_event(PV2_EV_ERROR, PV2_E_BRIDGE_RESET, n);
}

static void publish_height(void)
{
    if (fc.have_v && fc.v.valid) {
        const float a = (fc.v.h - (fc.armed || fc.took_off ? fc.h_ref : fc.v.h)) * 100.0f;
        s_snap.alt_rel_cm = (int32_t)(a + (a >= 0.0f ? 0.5f : -0.5f));
        const float w = clampf(fc.v.vz * 100.0f, -32767.0f, 32767.0f);
        s_snap.vz_cms = (int16_t)w;
    } else {
        s_snap.alt_rel_cm = 0; s_snap.vz_cms = 0;
    }
}

static void publish_home(void)
{
    float d[2];
    s_snap.gnss_ok = gnss(); s_snap.home_set = home_set(); s_snap.indoor = fci_area_indoor();
    s_snap.home_dist_m = 0xFFFFu; s_snap.home_bearing_cdeg = 0u;
    s_snap.rth_eta_s = fci_rth_eta();
    if (!fci_home_vector(d)) return;
    const float m = sqrtf(d[0] * d[0] + d[1] * d[1]);
    s_snap.home_dist_m = (uint16_t)(m < 65534.0f ? m + 0.5f : 65534.0f);
    const float b = atan2f(-d[1], d[0]) / DEG2RAD;                      /* west is + */
    s_snap.home_bearing_cdeg = (uint16_t)((uint32_t)((b < 0.0f ? b + 360.0f : b) * 100.0f + 0.5f) % 36000u);
}

static void publish(void)
{
    s_snap.armed = fc.armed; s_snap.mode = fc.mode; s_snap.autom = fc.autom;
    s_snap.failsafe = fc.failsafe; s_snap.in_air = fc.in_air;
    s_snap.input = fc.radio_ctrl ? PV2_INPUT_ELRS : ((fc.silence < FC_FS_SHORT_MS) ? PV2_INPUT_APP : PV2_INPUT_NONE);
    s_snap.rc_stale = fc.rc_stale;
    s_snap.fs_long = fc.fs_long;
    s_snap.flight_time_s = (uint16_t)((fc.flight_ms / 1000u > 0xFFFFu) ? 0xFFFFu : fc.flight_ms / 1000u);
    memset(s_snap.motor_out_pct, 0, sizeof s_snap.motor_out_pct);
    if (fc.test_motor) s_snap.motor_out_pct[fc.test_motor - 1u] = fc.test_pct;
    s_snap.test_motor = fc.test_motor;
    s_snap.landed = fc.landed;
    s_snap.geofence = (uint8_t)(fc.geofence || fc.fence.at);
    s_snap.batt_level = fc.batt_level;
    s_snap.batt_stale = (uint8_t)(g_fc_cfg.batt_monitor && fc.batt_stale);
    publish_height();
    publish_home();
    s_snap.silence_ms = fc.silence;
    s_snap.land_idle = fc.land_idle;
    s_snap.air_by_thrust = fc.air_thr;
    s_snap.hover = fc.hover;
    s_snap.hover_sd = hover_track_sd();
    s_snap.hover_nis = hover_track_nis();
    memcpy(s_snap.stick, fc.stick, sizeof fc.stick);
    latest_put(&s_state, &s_snap);
}

/* ================================================================ one step */
void fc_service(uint32_t now, uint8_t est_running, const fc_vert_t *v)
{
    fc.now = now;
    const uint32_t dt = fc.have_last ? (now - fc.last_ms) : 0u;
    fc.last_ms = now; fc.have_last = 1u;
    if (v) { fc.v = *v; fc.have_v = 1u; } else { fc.have_v = 0u; fc.v.valid = 0u; fc.v.flow_q = 0xFFu; }
    if (g_fc_dbg_no_alt) fc.v.valid = 0u;     /* bench: the altitude estimate is "not valid" (#28 item 4) */

    fci_update_sticks(now);
    if (fc.armed) fr_silence(&fc.rec, (uint8_t)!fc.radio_ctrl, appl_silence_ms(now, 0u));

    fci_kill_latch(now);
    bridge_events();
    fci_commands(now, est_running);
    fci_radio_switches(now, est_running);
    fci_launch_service(est_running, dt);
    fci_flip_service(est_running, dt);
    fci_stand_service(est_running, dt);

    fci_air_ground(now, dt);

    fci_app_link_failsafe(now);
    fci_no_sticks_failsafe(dt);
    fci_radio_failsafe();
    fci_tof_failsafe(dt);
    fci_home_service();
    fci_gps_failsafe();
    fci_flow_failsafe(dt);
    fci_battery(now);
    fci_esc_failsafe(est_running, dt);
    fci_motor_watch(est_running, dt);
    fci_crash_service(est_running, dt);

    fci_fence_service();
    fci_rth_service(dt);
    fci_stick_cancel();
    fci_guided_service(dt);
    fci_auto_disarm(now);
    if (fc.armed && fc.in_air) fc.flight_ms += dt;
    fr_landing(&fc.rec, (uint8_t)(fc.autom == PV2_AUTO_LAND || fc.autom == PV2_AUTO_RTH));
    fci_test_end(now);
    fci_tones(now);

    fci_setpoints(now);
    fci_horizontal_ref();
    fci_control_step(dt);
    fci_hover_update(now);
    publish();
}
