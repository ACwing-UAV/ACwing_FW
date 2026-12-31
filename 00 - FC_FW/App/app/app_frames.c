/**
 * @file  app_frames.c
 * @brief The periodic frames: CAPS, FLIGHT, NAV, MOTORS, SYSTEM, POWER, CHECKS, INIT (see app_int.h).
 */
#include "app_int.h"
#include "app_link.h"
#include "checks.h"
#include "compass_sel.h"
#include "control_hooks.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "frame.h"
#include "gnss_nav.h"
#include "mixer.h"
#include "motor_select.h"
#include "params.h"
#include "rc_input.h"
#include "usb_link.h"
#include <math.h>
#include <string.h>

/* checks: built once per CHECKS_MAX_AGE_MS and shared by the 10 Hz ground information,
 * the CHECKS stream and REQUEST(CHECKS) */
#define CHECKS_MAX_AGE_MS 100u
static pv2_check_t s_chk[PV2_CHECKS_MAX];
static uint32_t s_chk_t;

void app_send_caps(void)
{
    pv2_caps_t c;
    memset(&c, 0, sizeof c);
    c.proto = PV2_PROTO_VERSION;
    c.fw[0] = APP_FW_MAJOR; c.fw[1] = APP_FW_MINOR; c.fw[2] = APP_FW_PATCH;
    c.hw_rev = (uint8_t)app.cfg.hw_rev;
    c.model = (app.sensors & PV2_S_GNSS) ? 1u : 0u;
    c.sensors = app.sensors;
    c.n_motors = app.cfg.n_motors;
    c.frame = ml_now()->layout->id;
    c.cells = app_batt().cells;                     /* 0 = not known yet */
    memcpy(c.name, app.img.name, sizeof c.name);
    {
        uint32_t h = 2166136261u;                   /* FNV-1a of the 96-bit UID */
        for (int i = 0; i < 3; ++i)
            for (int b = 0; b < 4; ++b) { h ^= (app.cfg.uid[i] >> (8 * b)) & 0xFFu; h *= 16777619u; }
        static const char hex[] = "0123456789ABCDEF";
        memcpy(c.serial, "ACW-", 4);
        for (int i = 0; i < 8; ++i) c.serial[4 + i] = hex[(h >> (28 - 4 * i)) & 0xFu];
    }
    app_tx(app.frame, pv2_frame(PV2_FT_CAPS, &c, sizeof c, app.frame, sizeof app.frame));
}

/* clockwise from the north: the true one with the declination of the place, else the magnetic one */
static float yaw_heading_deg(const float q[4], float decl)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float yaw = atan2f(2.0f * (w*z + x*y), 1.0f - 2.0f * (y*y + z*z));   /* NWU, CCW + */
    float h = (decl - yaw) * 57.29578f;                                          /* compass, CW + */
    while (h < 0.0f) h += 360.0f;
    while (h >= 360.0f) h -= 360.0f;
    return h;
}

void app_send_flight(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    pv2_flight_t m;
    memset(&m, 0, sizeof m);
    m.arm = f.armed; m.mode = f.mode; m.autom = f.autom; m.failsafe = f.failsafe;
    uint16_t fl = 0;
    if (f.in_air) fl |= PV2_FF_IN_AIR;
    if (f.landed) fl |= PV2_FF_LANDED;
    if (app.sensors & (PV2_S_BARO | PV2_S_TOF | PV2_S_GNSS)) fl |= PV2_FF_GEOFENCE_ON;
    if (PARAM(P_BEGINNER) > 0.5f) fl |= PV2_FF_BEGINNER;
    if (f.home_set) fl |= PV2_FF_HOME_SET;
    if (!f.armed && !app.ready) fl |= PV2_FF_ARM_BLOCKED;
    m.flags = fl;
    m.input = f.input;
    m.flight_time_s = f.flight_time_s;
    m.alt_rel_cm = f.alt_rel_cm;
    m.vz_cms = f.vz_cms;
    if (f.gnss_ok || e.flow_usable) {
        const float gs = (f.gnss_ok ? e.gnss_speed : sqrtf(e.vel_body[0]*e.vel_body[0] + e.vel_body[1]*e.vel_body[1])) * 100.0f;
        m.ground_speed_cms = (uint16_t)(gs > 65535.0f ? 65535.0f : gs);
    }
    m.heading_cdeg = (uint16_t)(yaw_heading_deg(e.q, e.decl) * 100.0f + 0.5f) % 36000u;
    m.home_dist_m = f.home_dist_m;
    m.home_bearing_cdeg = f.home_bearing_cdeg;
    m.rth_eta_s = f.rth_eta_s;
    app_tx(app.frame, pv2_frame(PV2_FT_FLIGHT, &m, sizeof m, app.frame, sizeof app.frame));
}

static int16_t sat16(float v) { return (int16_t)(v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int)v)); }

void app_send_nav(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    pv2_nav_t n;
    memset(&n, 0, sizeof n);
    n.fix = 0xFFu;                                   /* no GNSS hardware */
    n.hdop_x100 = 0xFFFFu;
    if (e.baro_pa) {
        n.alt_msl_cm = (int32_t)(44330.0f * (1.0f - powf((float)e.baro_pa / 101325.0f, 0.190295f)) * 100.0f);
        n.baro_pa = e.baro_pa;
    }
    {
        const float psi = -yaw_heading_deg(e.q, e.decl) * 0.01745329f;      /* NWU yaw */
        float vn = 0.0f, ve = 0.0f;
        if (e.flow_usable) {
            const float vx = e.vel_body[0], vy = e.vel_body[1];       /* body x fwd, y left */
            vn = cosf(psi) * vx - sinf(psi) * vy;
            ve = -(sinf(psi) * vx + cosf(psi) * vy);                  /* E = -W */
        }
        n.vel_ned_cms[0] = sat16(vn * 100.0f);
        n.vel_ned_cms[1] = sat16(ve * 100.0f);
        n.vel_ned_cms[2] = e.alt_valid ? sat16(-e.vz * 100.0f) : 0;
    }
    {   /* the GNSS solution replaces the baro altitude and the flow velocity while it is good */
        ext_gnss_t g;
        const uint8_t have = (uint8_t)ext_gnss_read(&g);
        gnss_nav_fill(&n, (uint8_t)((app.sensors & PV2_S_GNSS) != 0u), have, &g, app.now);
    }
    n.tof_mm = e.tof_mm;
    n.flow_q = e.flow_q;
    n.wind_cms = 0xFFFFu;
    app_tx(app.frame, pv2_frame(PV2_FT_NAV, &n, sizeof n, app.frame, sizeof app.frame));
}

/* speed and temperature of motor 1..n, not available without a recent answer of its ESC */
static void motor_tlm(uint8_t motor, pv2_motor_t *m)
{
    esc_tlm_t t;
    m->rpm = 0xFFFFu; m->temp_c = -128;
    if (!app.cfg.esc_tlm || !app.cfg.esc_tlm(motor, &t)) return;
    const uint32_t rpm = etl_rpm(t.erpm, (uint32_t)(PARAM(P_MOTOR_POLES) + 0.5f));
    m->rpm = (uint16_t)(rpm > 0xFFFEu ? 0xFFFEu : rpm);
    m->temp_c = t.temp_c;
}

void app_send_motors(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    pv2_motor_t m[PV2_MOTORS_MAX];
    const uint8_t n = (app.cfg.n_motors > PV2_MOTORS_MAX) ? PV2_MOTORS_MAX : app.cfg.n_motors;
    /* armed: the mixer output (ctrl_loop.c); disarmed: the motor under test, if any (fc_core) */
    for (uint8_t i = 0; i < n; ++i) {
        motor_tlm((uint8_t)(i + 1u), &m[i]);
        m[i].out_pct = f.armed ? ctrl_motor_pct(i) : f.motor_out_pct[i];
    }
    app_tx(app.frame, pv2_motors(m, n, app.frame, sizeof app.frame));
}

void app_send_system(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    pv2_system_t s;
    memset(&s, 0, sizeof s);
    s.lq = 0xFFu;
    {
        rc_state_t rc;
        if (rc_input_read(&rc)) {                                   /* RC receiver link (CRSF carries all of it) */
            s.lq = rc.valid ? (rc.link.lq == 0xFFu ? 100u : rc.link.lq) : 0u;
            s.rssi = rc.link.rssi;
            s.snr = rc.link.snr;
            s.pkt_rate_hz = rc.link.pkt_rate_hz;
            s.tx_power_mw = rc.link.tx_power_mw;
        }
    }
    s.cpu_pct = (uint8_t)(e.cpu_pct > 100.0f ? 100.0f : e.cpu_pct);
    s.loop_hz = (uint16_t)(e.loop_hz + 0.5f);
    s.jitter_us = (uint16_t)(e.jitter_us > 65535.0f ? 65535.0f : e.jitter_us);
    s.imu_temp_cc = sat16(e.imu_temp_c * 100.0f);
    s.vibration_mg = (uint16_t)(e.vib_mg > 65535.0f ? 65535.0f : e.vib_mg);
    s.acc_clip = e.acc_clip;
    s.att_unc_cdeg = (uint16_t)(e.att_unc_deg * 100.0f > 65535.0f ? 65535.0f : e.att_unc_deg * 100.0f);
    s.est_flags = (uint8_t)((e.running ? 1u : 0u) | (e.acc_gated ? 2u : 0u) | (e.mag_gated ? 4u : 0u) |
                            (e.mag_interf_pct > 30.0f ? 8u : 0u));
    s.mag_interf_pct = (uint8_t)(e.mag_interf_pct > 100.0f ? 100.0f : e.mag_interf_pct);
    s.log_pct = app.cfg.log_pct ? app.cfg.log_pct() : 0u;
    if (s.log_pct == 0xFFu) s.log_pct = 0u;
    s.heap_min_free = s.stack_min_free = 0xFFFFu;
    if (app.cfg.mem_health) app.cfg.mem_health(&s.heap_min_free, &s.stack_min_free, s.stack_min_task);
    app_tx(app.frame, pv2_frame(PV2_FT_SYSTEM, &s, sizeof s, app.frame, sizeof app.frame));
}

static uint16_t u16c(float v) { return (uint16_t)(v > 65535.0f ? 65535.0f : (v < 0.0f ? 0.0f : v + 0.5f)); }

void app_send_power(void)
{
    const batt_state_t b = app_batt();
    pv2_power_t p;
    memset(&p, 0, sizeof p);
    p.vbat_mv = u16c(b.vbat * 1000.0f);
    p.current_ca = (app.sensors & PV2_S_CURRENT) ? sat16(b.current * 100.0f) : 0;
    p.used_mah = u16c(b.used_mah);
    p.cells = b.cells;
    p.cell_mv = u16c(b.cell_v * 1000.0f);
    p.pct = b.pct;
    p.remain_s = (b.remain_s < 0.0f) ? 0xFFFFu : u16c(b.remain_s > 65534.0f ? 65534.0f : b.remain_s);
    p.warn = b.level;
    app_tx(app.frame, pv2_frame(PV2_FT_POWER, &p, sizeof p, app.frame, sizeof app.frame));
}

static void build_checks(pv2_check_t *it, uint8_t *n)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    checks_in_t in;
    memset(&in, 0, sizeof in);
    in.sensors = app.sensors;
    in.imu_ok = e.imu_ok;
    in.imu_note = e.imu_note;
    in.est_running = e.running;
    in.att_unc_deg = e.att_unc_deg;
    in.mag_interf_pct = e.mag_interf_pct;
    in.mag_lost = e.mag_lost;
    in.mag_differ = e.mag_differ;
    in.cal_done_mask = app.img.cal.done_mask;
    if (!(app.img.cal.compass_done & (e.mag_src == CSEL_GPS ? CAL_COMPASS_GPS : CAL_COMPASS_FC)))
        in.cal_done_mask &= ~(1u << (PV2_CAL_COMPASS - 1u));
    {
        appl_rc_t rc; uint32_t t;
        if (appl_rc_read(&rc, &t) && (f.silence_ms < FC_ARM_RC_FRESH_MS) && !f.rc_stale) {
            in.rc_fresh = 1u; in.rc_thr = rc.thr;
        }
    }
    in.hold_mode = (uint8_t)(f.mode == PV2_MODE_ALT_HOLD || f.mode == PV2_MODE_POS_HOLD);
    in.gf_max_alt = PARAM(P_GF_MAX_ALT);
    in.gnss_nav = (uint8_t)!f.indoor;
    in.home_set = (uint8_t)(f.home_set || f.gnss_ok); in.home_sd = e.pos_sd;
    in.gf_max_dist = PARAM(P_GF_MAX_DIST);
    in.alt_valid = e.alt_valid;
    in.flow_q = e.flow_q;
    in.flow_ok = e.flow_ok;
    in.in_air = f.in_air;
    if (app.cfg.batt_monitor) {
        const batt_state_t b = app_batt();
        in.batt_monitor = 1u;
        in.batt_stale = f.batt_stale;
        in.batt_present = b.present;
        in.batt_level = f.batt_level;
        in.batt_cell_v = b.cell_v;
        in.batt_warn = PARAM(P_BATT_WARN);
        in.batt_crit = PARAM(P_BATT_CRIT);
    }
    in.usb_host = usbl_host();
    in.hover = f.hover;
    const mixer_cfg_t mix = { PARAM(P_MOTOR_IDLE), PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL };
    in.thr_top = mixer_ceiling(&mix, in.batt_cell_v);
    in.layout = ml_state();
    in.frame_ok = frame_ready(PARAM(P_FRAME), PARAM(P_BATT_CELLS), in.batt_cell_v);
    {
        ext_gnss_t g;
        if (ext_gnss_read(&g) && gnss_fresh(&g, app.now)) { in.gnss_fix = gnss_fix_code(&g.pvt); in.gnss_sats = g.pvt.num_sv; }
    }
    {
        rc_state_t rc;
        memset(&rc, 0, sizeof rc);
        in.rc_ever = rc_input_read(&rc);
        in.rc_valid = rc.valid; in.rc_lq = rc.link.lq;
        in.rc_kill = (uint8_t)(PARAM(P_RC_KILL_SW) > 0.5f);
    }
    *n = checks_build(&in, it, &app.ready, &app.batt_fail);
}

/* the checks, rebuilt when older than CHECKS_MAX_AGE_MS (or when forced) */
void app_checks(uint8_t force)
{
    if (!force && app.chk_have && (app.now - s_chk_t) < CHECKS_MAX_AGE_MS) return;
    build_checks(s_chk, &app.chk_n);
    s_chk_t = app.now; app.chk_have = 1u;
}

void app_send_checks(uint8_t force)
{
    app_checks(force);
    app_tx(app.frame, pv2_checks(app.ready, s_chk, app.chk_n, app.frame, sizeof app.frame));
}

void app_send_init(void)
{
    if (!app.cfg.get_init) return;
    static uint8_t f[160];
    const size_t n = app.cfg.get_init(f, sizeof f);
    app_tx(f, n);
}
