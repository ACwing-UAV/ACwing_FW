/**
 * @file  app_task.c
 * @brief AppTask (see app_task.h). Behavioural reference: the app simulator
 *        src/sim/simDrone.ts (command(), tick()) and HANDOVER_FW.md §3-§11.
 *
 * The protocol logic is app_step(now): pure C on top of host-testable modules
 * (tlm_ble, app_link, fc_core, params, calib_mgr, cfg_store, checks). The RTOS
 * part is only the task loop at the end of the file (not built with HOST_TEST).
 */
#include "app_task.h"
#include "frame.h"
#include "motor_select.h"
#include "mixer.h"
#include "proto_v2.h"
#include "ack_cache.h"
#include "app_link.h"
#include "tlm_ble.h"
#include "fc_core.h"
#include "params.h"
#include "cfg_store.h"
#include "checks.h"
#include "compass_sel.h"
#include "fc_shared.h"
#include "ext_sens.h"
#include "gnss_nav.h"
#include "batt_task.h"
#include "log_task.h"
#include "usb_link.h"
#include "control_hooks.h"
#include "rc_input.h"
#include "boot_confirm.h"
#include <string.h>
#include <math.h>

#define FRAME_CAP        64u
#define CORE_PENDING_MS  1000u    /* a core command not answered after 1 s: stop waiting */
#define REPEAT_N         3u       /* ERROR / CRITICAL events: 3 copies ...               */
#define REPEAT_MS        100u     /* ... 100 ms apart                                     */
#define CAL_LINK_ABORT_MS 3000u   /* calibration aborted when the app is silent           */
#define LIST_HEADROOM    256u     /* bytes left in the HI ring for ACKs while listing     */
#define EV_RATE_MS       30000u   /* MAG_INTERFERENCE / HIGH_VIBRATION                   */
#define VIB_WARN_MG      1500.0f

/* ------------------------------------------------------------------ state */
static app_task_cfg_t s_cfg;
static bc_t           s_bc;              /* confirmation of a test-booted firmware (ADR 0015) */
static cfg_image_t    s_img;              /* what is (or will be) in flash */
static cal_set_t      s_cal;              /* calibrations in effect (RAM)  */
static uint16_t       s_sensors;
static uint8_t        s_esc_tlm;                      /* an ESC has answered since the start */
static uint8_t        s_frame[FRAME_CAP];

/* core command waiting for its result */
static uint8_t  s_pend, s_pend_op, s_pend_seq;
static uint32_t s_pend_t;

/* stream rates (Hz) and next send times */
static uint8_t  s_hz_flight = 10, s_hz_power = 5, s_hz_nav = 5, s_hz_motors = 5, s_hz_system = 2;
/* STREAM_RATES lasts one session: defaults again for every new subscriber (§3 rates) */
static void rates_default(void) { s_hz_flight = 10; s_hz_power = 5; s_hz_nav = 5; s_hz_motors = 5; s_hz_system = 2; }
static uint32_t s_t_power;
static uint16_t s_fl_count;
static uint32_t s_t_flight, s_t_nav, s_t_motors, s_t_system, s_t_checks, s_t_caps, s_t_calib, s_t_ground;

/* paced PARAM list */
static int      s_list_next = -1;         /* table index, -1 = no list running */

/* ERROR+ event copies */
typedef struct { uint8_t f[FRAME_CAP]; uint8_t len, left; uint32_t next; } rep_t;
static rep_t    s_rep[6];

/* rate-limited events */
static uint32_t s_t_ev_mag, s_t_ev_vib;
static uint8_t  s_have_ev_mag, s_have_ev_vib;

/* checks: built once per CHECKS_MAX_AGE_MS and shared by the 10 Hz ground information,
 * the CHECKS stream and REQUEST(CHECKS) */
#define CHECKS_MAX_AGE_MS 100u
static uint8_t  s_ready, s_batt_fail;
static pv2_check_t s_chk[PV2_CHECKS_MAX];
static uint8_t  s_chk_n, s_chk_have;
static uint32_t s_chk_t;
static uint32_t s_now;                    /* time of the current app_step */

/* links: BLE (the app, can fly) and USB (ground link: telemetry, parameters,
 * calibrations; never flight commands, ADR 0009). The first link opened has
 * control of the configuration; the other one reads only. */
enum { LINK_BLE = 0, LINK_USB = 1, LINK_NONE = 0xFF, DEST_ALL = 0xFE };
#define APP_BLE_OPEN_MS 3000u            /* BLE has control while a command arrived in the last 3 s */
static uint8_t  s_owner = LINK_NONE;
static uint8_t  s_dest  = DEST_ALL;       /* where tx() goes: DEST_ALL or one link */
static uint8_t  s_usb_was;                /* USB link open at the previous step */
static uint8_t  s_usb_now;                /* USB link open at this step         */
static uint8_t  s_cal_link = LINK_BLE;    /* link that started the calibration  */

/* BLE log download: one answer frame of the LogTask waiting for room in the HI ring */
static log_msg_t s_logmsg;
static uint8_t   s_have_logmsg;

/* ------------------------------------------------------------------ helpers */
static uint8_t armed_now(void);
static void tx(const uint8_t *f, size_t len)
{
    if (!len) return;
    if (s_dest == DEST_ALL || s_dest == LINK_BLE) (void)tlm_ble_push_hi(f, (uint16_t)len);
    if ((s_dest == DEST_ALL || s_dest == LINK_USB) && s_usb_now) (void)usbl_put_frame(USBL_SRC_APP, f, (uint32_t)len);
}

/* frame buffer for frames longer than FRAME_CAP (log data over BLE) */
static uint8_t s_big[4u + 255u + 2u];

static uint32_t bit(uint8_t type) { return 1u << (type - 1u); }

/* the ACK cache keeps the two links apart: USB entries have bit 7 of op set
 * (every opcode is < 0x80) */
static uint8_t ack_key(uint8_t link, uint8_t op) { return (uint8_t)(link == LINK_USB ? (op | 0x80u) : op); }

static void ack_link(uint8_t link, uint8_t op, uint8_t seq, uint8_t res, uint8_t why)
{
    ackc_finish(ack_key(link, op), seq, res, why);
    const uint8_t d = s_dest;
    s_dest = link;                                       /* an ACK goes back where the command came from */
    tx(s_frame, pv2_ack(op, seq, res, why, s_frame, sizeof s_frame));
    s_dest = d;
}

/* the link of the command being executed (local_cmd) */
static uint8_t s_link = LINK_BLE;
static void ack(uint8_t op, uint8_t seq, uint8_t res, uint8_t why) { ack_link(s_link, op, seq, res, why); }

static const char *ev_text(uint16_t code)
{
    switch (code) {
    case PV2_E_ARMED:              return "Armed";
    case PV2_E_DISARMED:           return "Disarmed";
    case PV2_E_TAKEOFF_STARTED:    return "Takeoff";
    case PV2_E_LANDED:             return "Landed";
    case PV2_E_MODE_CHANGED:       return "Mode changed";
    case PV2_E_RTH_STARTED:        return "Return to home";
    case PV2_E_HOME_SET:           return "Home set";
    case PV2_E_TAKEOFF_ABORTED:    return "Takeoff aborted: no lift-off";
    case PV2_E_RADIO_REFUSED:      return "Radio switch refused";
    case PV2_E_LAUNCH_READY:       return "Launch ready: toss it up";
    case PV2_E_LAUNCH_RELEASED:    return "Launched";
    case PV2_E_LAUNCH_ABORTED:     return "Launch cancelled";
    case PV2_E_FLIP_DONE:          return "Flip done";
    case PV2_E_FLIP_ABORTED:       return "Flip cut short";
    case PV2_E_FAILSAFE_APP_LINK:  return "App link lost: failsafe";
    case PV2_E_FAILSAFE_RADIO:     return "Radio lost: failsafe";
    case PV2_E_FAILSAFE_BATTERY:   return "Battery failsafe";
    case PV2_E_GEOFENCE_BREACH:    return "Geofence reached";
    case PV2_E_GPS_LOST:           return "GPS lost";
    case PV2_E_FLOW_LOST:          return "Optical flow lost";
    case PV2_E_BATTERY_LOW:        return "Battery low";
    case PV2_E_BATTERY_CRITICAL:   return "Battery critical";
    case PV2_E_BATTERY_EMERGENCY:  return "Battery emergency: landing";
    case PV2_E_BATTERY_MONITOR_LOST: return "Battery monitor stopped";
    case PV2_E_MAG_INTERFERENCE:   return "Magnetic interference";
    case PV2_E_HIGH_VIBRATION:     return "High vibration";
    case PV2_E_MOTOR_HOT:          return "ESC hot";
    case PV2_E_MOTOR_STOPPED:      return "Motor stopped";
    case PV2_E_RADIO_OVERRIDE:     return "Radio took control";
    case PV2_E_HOVER_THRUST:       return "Hover thrust abnormal";
    case PV2_E_IMU_SPARE:          return "Second IMU";
    case PV2_E_COMPASS:            return "Compass in use changed";
    case PV2_E_IMU_LOST:           return "IMU lost: restarting the sensor";
    case PV2_E_IMU_RECOVERED:      return "IMU back";
    case PV2_E_CRASH_STOP:         return "Crash or grab: motors stopped";
    case PV2_E_FC_RESTARTED:       return "Flight controller restarted after an error";
    case PV2_E_NO_STICKS:          return "No sticks from the app";
    case PV2_E_TOF_LOST:           return "Height sensor lost: landing";
    case PV2_E_BRIDGE_RESET:       return "Bluetooth module restarted";
    case PV2_E_CALIB_DONE:         return "Calibration saved";
    case PV2_E_CALIB_FAILED:       return "Calibration failed";
    case PV2_E_RTH_STOPPED:        return "Return not possible: landing here";
    case PV2_E_PARAMS_SAVED:       return "Settings saved";
    case PV2_E_MOTOR_KILLED:       return "Motors killed";
    default:                       return "";
    }
}

static void send_event(uint8_t level, uint16_t code, int32_t arg, uint32_t now)
{
    const size_t n = pv2_event(level, code, arg, ev_text(code), s_frame, sizeof s_frame);
    tx(s_frame, n);
    if (level < PV2_EV_ERROR || !n) return;
    for (unsigned i = 0; i < sizeof s_rep / sizeof s_rep[0]; ++i) {
        if (s_rep[i].left) continue;
        memcpy(s_rep[i].f, s_frame, n);
        s_rep[i].len = (uint8_t)n;
        s_rep[i].left = REPEAT_N - 1u;
        s_rep[i].next = now + REPEAT_MS;
        return;
    }
}

static void repeats(uint32_t now)
{
    for (unsigned i = 0; i < sizeof s_rep / sizeof s_rep[0]; ++i) {
        rep_t *r = &s_rep[i];
        if (!r->left || (int32_t)(now - r->next) < 0) continue;
        tx(r->f, r->len);
        r->left--;
        r->next = now + REPEAT_MS;
    }
}

/* the ESCs can get their supply after the board: the bit comes with the first answer, and stays */
static uint16_t esc_tlm_seen(void)
{
    esc_tlm_t t;
    for (uint8_t m = 1u; s_cfg.esc_tlm && !s_esc_tlm && m <= s_cfg.n_motors; ++m) s_esc_tlm = s_cfg.esc_tlm(m, &t);
    return s_esc_tlm ? PV2_S_ESC_TLM : 0u;
}

static uint16_t sensors_now(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    rc_state_t rc;
    const uint16_t radio = rc_input_read(&rc) ? PV2_S_ELRS : 0u;     /* any RC receiver seen (CAPS bit 9) */
    const uint16_t log = s_cfg.log_pct && s_cfg.log_pct() != 0xFFu ? PV2_S_FLASH_LOG : 0u;     /* a card can come and go */
    return (uint16_t)(e.sensors | ext_sensors() | s_cfg.board_sensors | radio | log | esc_tlm_seen());
}

static batt_state_t batt_now(void)
{
    batt_state_t b;
    memset(&b, 0, sizeof b);
    if (s_cfg.batt_monitor) batt_read(&b);
    return b;
}

/* ------------------------------------------------------------------ frames */
static void send_caps(void)
{
    pv2_caps_t c;
    memset(&c, 0, sizeof c);
    c.proto = PV2_PROTO_VERSION;
    c.fw[0] = APP_FW_MAJOR; c.fw[1] = APP_FW_MINOR; c.fw[2] = APP_FW_PATCH;
    c.hw_rev = (uint8_t)s_cfg.hw_rev;
    c.model = (s_sensors & PV2_S_GNSS) ? 1u : 0u;
    c.sensors = s_sensors;
    c.n_motors = s_cfg.n_motors;
    c.frame = ml_now()->layout->id;
    c.cells = batt_now().cells;                     /* 0 = not known yet */
    memcpy(c.name, s_img.name, sizeof c.name);
    {
        uint32_t h = 2166136261u;                   /* FNV-1a of the 96-bit UID */
        for (int i = 0; i < 3; ++i)
            for (int b = 0; b < 4; ++b) { h ^= (s_cfg.uid[i] >> (8 * b)) & 0xFFu; h *= 16777619u; }
        static const char hex[] = "0123456789ABCDEF";
        memcpy(c.serial, "ACW-", 4);
        for (int i = 0; i < 8; ++i) c.serial[4 + i] = hex[(h >> (28 - 4 * i)) & 0xFu];
    }
    tx(s_frame, pv2_frame(PV2_FT_CAPS, &c, sizeof c, s_frame, sizeof s_frame));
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

static void send_flight(void)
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
    if (s_sensors & (PV2_S_BARO | PV2_S_TOF | PV2_S_GNSS)) fl |= PV2_FF_GEOFENCE_ON;
    if (PARAM(P_BEGINNER) > 0.5f) fl |= PV2_FF_BEGINNER;
    if (f.home_set) fl |= PV2_FF_HOME_SET;
    if (!f.armed && !s_ready) fl |= PV2_FF_ARM_BLOCKED;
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
    tx(s_frame, pv2_frame(PV2_FT_FLIGHT, &m, sizeof m, s_frame, sizeof s_frame));
}

static int16_t sat16(float v) { return (int16_t)(v > 32767.0f ? 32767 : (v < -32768.0f ? -32768 : (int)v)); }

static void send_nav(void)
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
        gnss_nav_fill(&n, (uint8_t)((s_sensors & PV2_S_GNSS) != 0u), have, &g, s_now);
    }
    n.tof_mm = e.tof_mm;
    n.flow_q = e.flow_q;
    n.wind_cms = 0xFFFFu;
    tx(s_frame, pv2_frame(PV2_FT_NAV, &n, sizeof n, s_frame, sizeof s_frame));
}

/* speed and temperature of motor 1..n, not available without a recent answer of its ESC */
static void motor_tlm(uint8_t motor, pv2_motor_t *m)
{
    esc_tlm_t t;
    m->rpm = 0xFFFFu; m->temp_c = -128;
    if (!s_cfg.esc_tlm || !s_cfg.esc_tlm(motor, &t)) return;
    const uint32_t rpm = etl_rpm(t.erpm, (uint32_t)(PARAM(P_MOTOR_POLES) + 0.5f));
    m->rpm = (uint16_t)(rpm > 0xFFFEu ? 0xFFFEu : rpm);
    m->temp_c = t.temp_c;
}

static void send_motors(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    pv2_motor_t m[PV2_MOTORS_MAX];
    const uint8_t n = (s_cfg.n_motors > PV2_MOTORS_MAX) ? PV2_MOTORS_MAX : s_cfg.n_motors;
    /* armed: the mixer output (ctrl_loop.c); disarmed: the motor under test, if any (fc_core) */
    for (uint8_t i = 0; i < n; ++i) {
        motor_tlm((uint8_t)(i + 1u), &m[i]);
        m[i].out_pct = f.armed ? ctrl_motor_pct(i) : f.motor_out_pct[i];
    }
    tx(s_frame, pv2_motors(m, n, s_frame, sizeof s_frame));
}

static void send_system(void)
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
    s.log_pct = s_cfg.log_pct ? s_cfg.log_pct() : 0u;
    if (s.log_pct == 0xFFu) s.log_pct = 0u;
    s.heap_min_free = s.stack_min_free = 0xFFFFu;
    if (s_cfg.mem_health) s_cfg.mem_health(&s.heap_min_free, &s.stack_min_free, s.stack_min_task);
    tx(s_frame, pv2_frame(PV2_FT_SYSTEM, &s, sizeof s, s_frame, sizeof s_frame));
}

static uint16_t u16c(float v) { return (uint16_t)(v > 65535.0f ? 65535.0f : (v < 0.0f ? 0.0f : v + 0.5f)); }

static void send_power(void)
{
    const batt_state_t b = batt_now();
    pv2_power_t p;
    memset(&p, 0, sizeof p);
    p.vbat_mv = u16c(b.vbat * 1000.0f);
    p.current_ca = (s_sensors & PV2_S_CURRENT) ? sat16(b.current * 100.0f) : 0;
    p.used_mah = u16c(b.used_mah);
    p.cells = b.cells;
    p.cell_mv = u16c(b.cell_v * 1000.0f);
    p.pct = b.pct;
    p.remain_s = (b.remain_s < 0.0f) ? 0xFFFFu : u16c(b.remain_s > 65534.0f ? 65534.0f : b.remain_s);
    p.warn = b.level;
    tx(s_frame, pv2_frame(PV2_FT_POWER, &p, sizeof p, s_frame, sizeof s_frame));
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
    in.sensors = s_sensors;
    in.imu_ok = e.imu_ok;
    in.imu_note = e.imu_note;
    in.est_running = e.running;
    in.att_unc_deg = e.att_unc_deg;
    in.mag_interf_pct = e.mag_interf_pct;
    in.mag_lost = e.mag_lost;
    in.mag_differ = e.mag_differ;
    in.cal_done_mask = s_img.cal.done_mask;
    if (!(s_img.cal.compass_done & (e.mag_src == CSEL_GPS ? CAL_COMPASS_GPS : CAL_COMPASS_FC)))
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
    if (s_cfg.batt_monitor) {
        const batt_state_t b = batt_now();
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
        if (ext_gnss_read(&g) && gnss_fresh(&g, s_now)) { in.gnss_fix = gnss_fix_code(&g.pvt); in.gnss_sats = g.pvt.num_sv; }
    }
    {
        rc_state_t rc;
        memset(&rc, 0, sizeof rc);
        in.rc_ever = rc_input_read(&rc);
        in.rc_valid = rc.valid; in.rc_lq = rc.link.lq;
    }
    *n = checks_build(&in, it, &s_ready, &s_batt_fail);
}

/* the checks, rebuilt when older than CHECKS_MAX_AGE_MS (or when forced) */
static void refresh_checks(uint8_t force)
{
    if (!force && s_chk_have && (s_now - s_chk_t) < CHECKS_MAX_AGE_MS) return;
    build_checks(s_chk, &s_chk_n);
    s_chk_t = s_now; s_chk_have = 1u;
}

static void send_checks(uint8_t force)
{
    refresh_checks(force);
    tx(s_frame, pv2_checks(s_ready, s_chk, s_chk_n, s_frame, sizeof s_frame));
}

static void send_init(void)
{
    if (!s_cfg.get_init) return;
    static uint8_t f[160];
    const size_t n = s_cfg.get_init(f, sizeof f);
    tx(f, n);
}

static void send_param(int idx)
{
    const param_def_t *d = &g_param_def[idx];
    const int pos = params_visible_pos(idx, s_sensors);
    const uint16_t count = params_visible_count(s_sensors);
    tx(s_frame, pv2_param(d->id, param_get(idx), params_dirty(idx) ? 1u : 0u,
                          (uint16_t)(pos < 0 ? 0 : pos), count, s_frame, sizeof s_frame));
}

static void list_start(void) { s_list_next = 0; }

static void list_pace(void)
{
    while (s_list_next >= 0 && s_list_next < PARAM_COUNT && tlm_ble_hi_free() > LIST_HEADROOM &&
           (!s_usb_now || usbl_tx_free_src(USBL_SRC_APP) > LIST_HEADROOM)) {
        if (params_visible(s_list_next, s_sensors)) send_param(s_list_next);
        s_list_next++;
    }
    if (s_list_next >= PARAM_COUNT) s_list_next = -1;
}

static void send_calib(void)
{
    const size_t n = cal_frame(s_frame, sizeof s_frame);
    tx(s_frame, n);
}

/* ------------------------------------------------------------------ flash
 * Every change of the flash image is made on a copy (s_next) and becomes the
 * image in RAM (s_img) only once it is in flash: a failed write leaves RAM as it
 * was (calibration backups, done mask, name). s_img.params always holds the
 * parameters last SAVED: only PARAM_SAVE puts the RAM values in; CAL_SAVE,
 * CAL_RESTORE, SET_NAME and the battery record keep them, so unsaved edits are
 * not written behind the user's back and stay flagged "not saved". */
static cfg_image_t s_next;

static cfg_image_t *image_begin(void) { s_next = s_img; return &s_next; }

/* a firmware update writes the same flash bank */
static uint8_t fw_busy(void) { return (uint8_t)(s_cfg.fw && s_cfg.fw->busy()); }

static int image_commit(void)
{
    if (fw_busy()) return -1;
    if (fc_flash_begin() != 0) return -1;                 /* armed since the command was checked */
    const int rc = cfg_save(&s_next);
    fc_flash_end();
    if (rc != 0) return -1;
    s_img = s_next;
    return 0;
}

/* calibration apply hook (calib_mgr -> ImuTask, BATTERY -> BattTask) */
/* STICKS calibration -> rc_input (taken over by the RcTask) */
static void sticks_apply(const cal_sticks_t *c)
{
    rc_cal_t r;
    memcpy(r.centre, c->centre, sizeof r.centre);
    memcpy(r.min, c->min, sizeof r.min);
    memcpy(r.max, c->max, sizeof r.max);
    rc_input_set_cal(&r);
}

static void cal_apply(uint8_t type, const cal_set_t *set)
{
    if (type == PV2_CAL_BATTERY) (void)batt_task_post_scales(set->battery.scale_v, set->battery.scale_i);
    else if (type == PV2_CAL_STICKS) sticks_apply(&set->sticks);
    else (void)fsh_apply_post(type, set);
}

/* RC receiver readings for the STICKS calibration */
static uint8_t cal_rc(uint16_t stick_us[4], uint16_t aux_us[4])
{
    rc_state_t r;
    memset(&r, 0, sizeof r);
    if (!rc_input_read(&r) || !r.valid) return 0u;
    memcpy(stick_us, r.stick_us, sizeof r.stick_us);
    memcpy(aux_us, r.aux_us, sizeof r.aux_us);
    return 1u;
}

/* MOTORS calibration: the motor MOTOR_TEST is spinning now (cal_motors.c follows it) */
static uint8_t cal_test_motor(void)
{
    fc_state_t f;
    fc_snapshot(&f);
    return f.test_motor;
}

/* BATTERY calibration readings */
static void cal_batt(float *vbat, float *used, float *scale_i)
{
    *vbat = batt_now().vbat;
    *used = s_img.batt_used_mah;
    *scale_i = s_img.batt_used_scale_i;
}

/* after a flight: keep its charge for the BATTERY calibration (§10.6) */
static void battery_flight(void)
{
    if (!s_cfg.batt_monitor) return;
    batt_flight_t fl;
    memset(&fl, 0, sizeof fl);
    batt_task_last_flight(&fl);
    if (fl.count == s_fl_count) return;
    s_fl_count = fl.count;
    if (fl.used_mah < 20.0f || armed_now()) return;       /* not a flight worth keeping */
    cfg_image_t *im = image_begin();
    im->batt_used_mah = fl.used_mah;
    im->batt_used_scale_i = fl.scale_i;
    (void)image_commit();                                 /* disarmed: flash write allowed */
}

/* ------------------------------------------------------------------ commands */
static uint8_t armed_now(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return f.armed;
}

/* a layout with more motors than this board has outputs, or an output that it does not have */
static uint8_t layout_fits(int idx, float v)
{
    const float outputs = s_cfg.motor_outputs ? (float)s_cfg.motor_outputs : 4.0f;
    if (idx != P_MOTOR_LAYOUT) return (uint8_t)!(v > outputs + 0.5f);
    const ml_layout_t *l = (v >= 0.0f && v < 255.0f) ? ml_get((uint8_t)(v + 0.5f)) : NULL;
    return (uint8_t)(!l || (float)l->n <= outputs);      /* no such layout: params_set() refuses it */
}

/* a frame profile was chosen: its values go in the parameters, and to the app */
static void frame_chosen(void)
{
    uint8_t n;
    const frame_param_t *v = frame_values((uint8_t)(PARAM(P_FRAME) + 0.5f), &n);
    for (unsigned i = 0; i < n; ++i) {
        uint8_t why;
        (void)params_set(g_param_def[v[i].param].id, v[i].value, &why);
        send_param(v[i].param);
    }
}

static void local_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    uint8_t why = PV2_R_NONE, res;
    switch (op) {
    case PV2_OP_PARAM_GET: {
        if (plen < 2u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        const int idx = params_index(pv2_rd_u16(p));
        if (idx < 0 || !params_visible(idx, s_sensors)) { ack(op, seq, PV2_ACK_INVALID, PV2_R_UNKNOWN_PARAM); return; }
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_param(idx);
        return;
    }
    case PV2_OP_PARAM_SET: {
        if (plen < 6u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        const uint16_t id = pv2_rd_u16(p);
        const int idx = params_index(id);
        if (idx >= 0 && !params_visible(idx, s_sensors)) { ack(op, seq, PV2_ACK_INVALID, PV2_R_UNKNOWN_PARAM); return; }
        if (idx == P_FRAME && armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        if (idx == P_MOTOR_LAYOUT || (idx >= P_MOTOR_OUT1 && idx <= P_MOTOR_OUT8)) {
            if (armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
            if (!layout_fits(idx, pv2_rd_f32(&p[2]))) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_MOTOR_LAYOUT); return; }
        }
        res = params_set(id, pv2_rd_f32(&p[2]), &why);
        ack(op, seq, res, why);
        if (res != PV2_ACK_OK) return;
        send_param(idx);
        if (idx == P_FRAME) frame_chosen();
        return;
    }
    case PV2_OP_PARAM_SAVE:
        if (armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        {
            float v[PARAM_COUNT];
            params_get_all(v);
            cfg_params_put(image_begin(), v);
        }
        if (image_commit() != 0) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }   /* flash error */
        params_mark_saved();
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_event(PV2_EV_INFO, PV2_E_PARAMS_SAVED, 0, now);
        list_start();
        return;
    case PV2_OP_PARAM_DEFAULTS:
        if (armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        params_defaults();
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        list_start();
        return;
    case PV2_OP_PARAM_LIST:
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        list_start();
        return;

    case PV2_OP_CAL_START:
        if (plen < 1u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        res = cal_start(p[0], plen >= 2u ? p[1] : 0u, armed_now(), now, &why);
        ack(op, seq, res, why);
        if (res == PV2_ACK_OK) { s_cal_link = s_link; send_calib(); }
        return;
    case PV2_OP_CAL_CAPTURE:
        ack(op, seq, cal_capture(now, &why), why);
        return;
    case PV2_OP_CAL_ABORT:
        ack(op, seq, cal_abort(&why), why);
        send_calib();
        return;
    case PV2_OP_CAL_SAVE: {
        res = cal_save_check(&why);
        if (res != PV2_ACK_OK) { ack(op, seq, res, why); return; }
        const uint8_t t = cal_type();
        cfg_image_t *im = image_begin();
        /* the set saved until now becomes the backup of this type */
        cal_copy_type(&im->bak, &im->cal, t);
        im->bak_mask |= bit(t);
        cal_copy_type(&im->cal, cal_result(), t);
        im->cal.done_mask |= bit(t);
        if (image_commit() != 0) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }   /* RAM unchanged */
        s_cal.done_mask |= bit(t);
        cal_saved();
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_calib();
        send_event(PV2_EV_INFO, PV2_E_CALIB_DONE, t, now);
        return;
    }
    case PV2_OP_CAL_RESTORE: {
        if (plen < 1u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        const uint8_t t = p[0];
        if (t < PV2_CAL_ACCEL || t > PV2_CAL_STICKS) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        if (armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        if (cal_running()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_CALIBRATING); return; }
        if (!(s_img.bak_mask & bit(t))) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }
        cfg_image_t *im = image_begin();
        cal_copy_type(&im->cal, &s_img.bak, t);       /* swap: a second RESTORE undoes it */
        cal_copy_type(&im->bak, &s_img.cal, t);
        if (image_commit() != 0) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }
        cal_copy_type(&s_cal, &s_img.cal, t);
        cal_apply(t, &s_cal);
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        return;
    }
    case PV2_OP_CAL_SET_REF:
        if (plen < 6u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        ack(op, seq, cal_set_ref(p[0], p[1], pv2_rd_f32(&p[2]), &why), why);
        return;

    case PV2_OP_MOTOR_REVERSE:                             /* brushed motors: one direction only (cal_motors.h) */
        ack(op, seq, PV2_ACK_REJECTED, PV2_R_FIXED_DIRECTION);
        return;
    case PV2_OP_MOTOR_REMAP:
        ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);     /* parameters motorOut1..8 (motor_layout.h) */
        return;

    case PV2_OP_STREAM_RATES: {
        if (plen < 5u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
#define RATE(dst, v, lo, hi) do { if ((v) != 0u) dst = (uint8_t)((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v))); } while (0)
        RATE(s_hz_flight, p[0], 1u, 20u);
        RATE(s_hz_power,  p[1], 1u, 10u);
        RATE(s_hz_nav,    p[2], 1u, 10u);
        RATE(s_hz_motors, p[3], 1u, 10u);
        RATE(s_hz_system, p[4], 1u, 5u);
#undef RATE
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        return;
    }
    case PV2_OP_REQUEST:
        if (plen < 1u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        switch (p[0]) {
        case PV2_FT_CAPS:   ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_caps();   return;
        case PV2_FT_CHECKS: ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_checks(1u); return;
        case PV2_FT_INIT:   ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_init();   return;
        case PV2_FT_FLIGHT: ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_flight(); return;
        case PV2_FT_NAV:    ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_nav();    return;
        case PV2_FT_MOTORS: ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_motors(); return;
        case PV2_FT_SYSTEM: ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_system(); return;
        case PV2_FT_POWER:
            if (!s_cfg.batt_monitor) { ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE); return; }
            ack(op, seq, PV2_ACK_OK, PV2_R_NONE); send_power(); return;
        default:            ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);      return;
        }
    case PV2_OP_SET_NAME: {
        if (armed_now()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        if (plen < 1u) { ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        cfg_image_t *im = image_begin();
        memset(im->name, 0, sizeof im->name);
        memcpy(im->name, p, plen > 16u ? 16u : plen);
        if (image_commit() != 0) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }
        ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_caps();
        return;
    }
    default:
        ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);
        return;
    }
}

/* ------------------------------------------------------------------ firmware update (ADR 0024) */
static uint8_t is_fw_op(uint8_t op) { return (uint8_t)(op >= PV2_OP_FW_INFO && op <= PV2_OP_FW_ABORT); }

/* during an update: only its commands, what stops the drone, and the reads */
static uint8_t fw_blocks(uint8_t op)
{
    if (!fw_busy() || is_fw_op(op)) return 0u;
    switch (op) {
    case PV2_OP_KILL: case PV2_OP_DISARM: case PV2_OP_CAL_ABORT: case PV2_OP_PARAM_GET: case PV2_OP_PARAM_LIST:
    case PV2_OP_REQUEST: case PV2_OP_STREAM_RATES: case PV2_OP_SET_TIME:
        return 0u;
    default:
        return 1u;
    }
}

static void send_fw(uint8_t link, const pv2_fw_t *m)
{
    const uint8_t d = s_dest;
    s_dest = link;
    tx(s_frame, pv2_frame(PV2_FT_FW, m, sizeof *m, s_frame, sizeof s_frame));
    s_dest = d;
}

static void fw_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    uint8_t why = PV2_R_NONE, res = PV2_ACK_OK;
    if (!s_cfg.fw || op == PV2_OP_FW_DATA) { ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE); return; }
    if (op == PV2_OP_FW_BEGIN && cal_running()) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_CALIBRATING); return; }
    if (op != PV2_OP_FW_INFO) res = s_cfg.fw->cmd(s_link, op, p, plen, now, &why);
    pv2_fw_t m;
    s_cfg.fw->info(s_link, &m);
    send_fw(s_link, &m);                                 /* before the ACK, as every answer with data */
    ack(op, seq, res, why);
}

static void fw_step(uint32_t now)
{
    pv2_fw_t m;
    uint8_t link;
    if (s_cfg.fw && s_cfg.fw->step(now, &link, &m)) send_fw(link, &m);
}

/* commands the USB link may carry (ground link, ADR 0009) */
static int usb_allowed(uint8_t op)
{
    switch (op) {
    case PV2_OP_PARAM_GET: case PV2_OP_PARAM_SET: case PV2_OP_PARAM_SAVE: case PV2_OP_PARAM_DEFAULTS:
    case PV2_OP_PARAM_LIST:
    case PV2_OP_CAL_START: case PV2_OP_CAL_CAPTURE: case PV2_OP_CAL_ABORT: case PV2_OP_CAL_SAVE:
    case PV2_OP_CAL_RESTORE: case PV2_OP_CAL_SET_REF:
    case PV2_OP_STREAM_RATES: case PV2_OP_REQUEST: case PV2_OP_SET_NAME:
    case PV2_OP_FW_INFO: case PV2_OP_FW_BEGIN: case PV2_OP_FW_APPLY: case PV2_OP_FW_ABORT:
        return 1;
    default:
        return 0;
    }
}

/* commands that change the configuration: only from the link in control */
static int config_op(uint8_t op)
{
    switch (op) {
    case PV2_OP_PARAM_SET: case PV2_OP_PARAM_SAVE: case PV2_OP_PARAM_DEFAULTS:
    case PV2_OP_CAL_START: case PV2_OP_CAL_CAPTURE: case PV2_OP_CAL_SAVE:
    case PV2_OP_CAL_RESTORE: case PV2_OP_CAL_SET_REF:
    case PV2_OP_STREAM_RATES: case PV2_OP_SET_NAME:
    case PV2_OP_MOTOR_REVERSE: case PV2_OP_MOTOR_REMAP: case PV2_OP_FW_BEGIN: case PV2_OP_FW_APPLY:
        return 1;
    default:                     /* CAL_ABORT from any link: stopping is always allowed */
        return 0;
    }
}

static uint8_t other_link(uint8_t link) { return s_owner != LINK_NONE && s_owner != link; }

static void usb_commands(uint32_t now)
{
    appl_cmd_t c;
    while (log_task_usb_app_take(&c)) {
        if (c.len < 2u) continue;
        const uint8_t op = c.b[0], seq = c.b[1];
        const uint8_t plen = (uint8_t)(c.len - 2u);
        uint8_t res, why;
        const uint8_t st = ackc_begin(ack_key(LINK_USB, op), seq, &res, &why);
        if (st == ACKC_DONE) { ack_link(LINK_USB, op, seq, res, why); continue; }
        if (st == ACKC_PENDING) continue;
        if (!usb_allowed(op)) {
            ack_link(LINK_USB, op, seq, op < 0x10u ? PV2_ACK_UNSUPPORTED : PV2_ACK_REJECTED,
                     op < 0x10u ? PV2_R_NONE : PV2_R_NOT_OVER_USB);
            continue;
        }
        if (config_op(op) && other_link(LINK_USB)) { ack_link(LINK_USB, op, seq, PV2_ACK_REJECTED, PV2_R_OTHER_LINK); continue; }
        if (fw_blocks(op)) { ack_link(LINK_USB, op, seq, PV2_ACK_REJECTED, PV2_R_FW_UPDATE); continue; }
        s_link = LINK_USB;
        if (is_fw_op(op)) fw_cmd(op, seq, &c.b[2], plen, now);
        else local_cmd(op, seq, &c.b[2], plen, now);
        s_link = LINK_BLE;
    }
}

static void commands(uint32_t now)
{
    /* results of the flight core first: they free the pipeline */
    fc_res_t r;
    while (fc_take_result(&r)) {
        ack(r.op, r.seq, r.result, r.reason);
        if (s_pend && r.op == s_pend_op && r.seq == s_pend_seq) s_pend = 0u;
    }
    if (s_pend && (now - s_pend_t) > CORE_PENDING_MS) s_pend = 0u;   /* cannot happen: the IWDG would reset first */

    appl_cmd_t c;
    while (!s_pend && appl_pop(&c)) {
        if (c.len < 2u) continue;
        const uint8_t op = c.b[0], seq = c.b[1];
        const uint8_t plen = (uint8_t)(c.len - 2u);
        uint8_t res, why;
        const uint8_t st = ackc_begin(op, seq, &res, &why);
        if (st == ACKC_DONE) { ack_link(LINK_BLE, op, seq, res, why); continue; }
        if (st == ACKC_PENDING) continue;                 /* its ACK is on the way */

        if (op == PV2_OP_LOG_LIST || op == PV2_OP_LOG_READ || op == PV2_OP_LOG_ERASE || op == PV2_OP_SET_TIME) {
            /* the LogTask owns the log and the wall clock: it answers (ACK after the data) through log_ble_out() */
            log_cmd_t lc;
            memset(&lc, 0, sizeof lc);
            lc.op = op; lc.seq = seq;
            lc.len = (uint8_t)(plen > sizeof lc.p ? sizeof lc.p : plen);
            memcpy(lc.p, &c.b[2], lc.len);
            if (log_task_ble_cmd(&lc) != 0) ack(op, seq, PV2_ACK_BUSY, PV2_R_NONE);
            continue;
        }
        if (fw_blocks(op)) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_FW_UPDATE); continue; }
        if (config_op(op) && other_link(LINK_BLE)) { ack(op, seq, PV2_ACK_REJECTED, PV2_R_OTHER_LINK); continue; }
        if (fc_is_core_op(op)) {
            fc_cmd_t fc;
            memset(&fc, 0, sizeof fc);
            fc.op = op; fc.seq = seq;
            fc.len = (uint8_t)(plen > sizeof fc.p ? sizeof fc.p : plen);
            memcpy(fc.p, &c.b[2], fc.len);
            if (fc_post(&fc) != 0) { ack(op, seq, PV2_ACK_BUSY, PV2_R_NONE); continue; }
            s_pend = 1u; s_pend_op = op; s_pend_seq = seq; s_pend_t = now;
        } else {
            /* any other command stops a running motor test (§10.7) */
            const fc_cmd_t stop = { FC_OP_MOTOR_STOP, 0u, 0u, { 0 } };
            (void)fc_post(&stop);
            if (is_fw_op(op)) fw_cmd(op, seq, &c.b[2], plen, now);
            else local_cmd(op, seq, &c.b[2], plen, now);
        }
    }
}

/* answers of the LogTask to BLE log commands -> HI ring (dropped when no app
 * is subscribed: the app asks again) */
static void log_ble_out(void)
{
    for (;;) {
        if (!s_have_logmsg) {
            if (!log_task_ble_take(&s_logmsg)) return;
            s_have_logmsg = 1u;
        }
        const log_msg_t *m = &s_logmsg;
        if (m->type == PV2_FT_ACK && m->len >= 4u) {
            ack(m->p[0], m->p[1], m->p[2], m->p[3]);     /* through the ACK cache */
        } else {
            /* the HI ring takes log frames up to 60 % full (tlm_ble.c), so ACKs and
             * events always find room; a frame that does not fit waits here */
            const size_t n = pv2_frame(m->type, m->p, m->len, s_big, sizeof s_big);
            if (tlm_ble_state() == TLM_BLE_STREAMING && n) {
                if (tlm_ble_hi_free() < (TLM_BLE_RING_SIZE * 40u) / 100u + n) return;   /* no room yet */
                (void)tlm_ble_push_hi(s_big, (uint16_t)n);
            }
        }
        s_have_logmsg = 0u;
    }
}

/* ------------------------------------------------------------------ periodic */
static int due(uint32_t now, uint32_t *t, uint32_t period_ms)
{
    if ((int32_t)(now - *t) < 0) return 0;
    *t = now + period_ms;
    return 1;
}

static void events(uint32_t now)
{
    fc_event_t e;
    while (fc_take_event(&e)) send_event(e.level, e.code, e.arg, now);

    const uint8_t failed = cal_take_failed();
    if (failed) send_event(PV2_EV_ERROR, PV2_E_CALIB_FAILED, failed, now);

    fsh_est_t s;
    memset(&s, 0, sizeof s);
    fsh_est_read(&s);
    if (s.running && (s_sensors & (PV2_S_MAG_FC | PV2_S_MAG_GPS)) && s.mag_interf_pct > 30.0f &&
        (!s_have_ev_mag || (now - s_t_ev_mag) > EV_RATE_MS)) {
        send_event(PV2_EV_WARN, PV2_E_MAG_INTERFERENCE, (int32_t)(s.mag_interf_pct + 0.5f), now);
        s_t_ev_mag = now; s_have_ev_mag = 1u;
    }
    if (armed_now() && s.vib_mg > VIB_WARN_MG && (!s_have_ev_vib || (now - s_t_ev_vib) > EV_RATE_MS)) {
        send_event(PV2_EV_WARN, PV2_E_HIGH_VIBRATION, (int32_t)s.vib_mg, now);
        s_t_ev_vib = now; s_have_ev_vib = 1u;
    }
}

static void calibration(uint32_t now)
{
    cal_sample_t smp;
    while (fsh_cal_pop(&smp)) cal_feed(&smp, now);
    cal_tick(now);
    /* lost app link: abort, the previous values are kept (§10) */
    if (cal_active() && (s_cal_link == LINK_USB ? !s_usb_now
                                                : appl_silence_ms(now, FC_FS_SHORT_MS + 1u) > CAL_LINK_ABORT_MS)) {
        uint8_t why;
        (void)cal_abort(&why);
    }
    g_fsh_cal_want = cal_wants_samples();
    if (cal_take_changed()) { send_calib(); s_t_calib = now + 100u; }
    else if (cal_active() && due(now, &s_t_calib, 100u)) send_calib();
}

static void streams(uint32_t now, uint8_t armed)
{
    if (tlm_ble_state() != TLM_BLE_STREAMING && !s_usb_now) return;
    if (due(now, &s_t_flight, 1000u / s_hz_flight)) send_flight();
    if (due(now, &s_t_nav,    1000u / s_hz_nav))    send_nav();
    if (due(now, &s_t_motors, 1000u / s_hz_motors)) send_motors();
    if (due(now, &s_t_system, 1000u / s_hz_system)) send_system();
    if (due(now, &s_t_checks, armed ? 2000u : 500u)) send_checks(0u);
    if (due(now, &s_t_caps, 5000u)) send_caps();
    if (s_cfg.batt_monitor && due(now, &s_t_power, 1000u / s_hz_power)) send_power();
}

/* ------------------------------------------------------------------ entry points */
const cal_set_t *app_task_boot(const float mag_hi_default[3])
{
    memset(&s_img, 0, sizeof s_img);
    cal_set_defaults(&s_img.cal, mag_hi_default);
    cal_set_defaults(&s_img.bak, mag_hi_default);
    params_defaults();
    memcpy(s_img.name, "ACwing #1", 9);
    s_img.batt_used_scale_i = 1.0f;
    /* straight into s_img: the image (~1.4 KB) is not put on the boot stack, which the interrupts use later;
     * cfg_load() leaves it untouched (the defaults above) when no valid image is found */
    if (cfg_load(&s_img) == 0) {
        float v[PARAM_COUNT];
        cfg_params_get(&s_img, v);
        params_load(v, PARAM_COUNT);
        s_img.name[15] = '\0';
    }
    params_mark_saved();
    s_cal = s_img.cal;
    fsh_reset();
    /* the ImuTask takes these before starting the estimator */
    (void)fsh_apply_post(PV2_CAL_GYRO, &s_cal);
    (void)fsh_apply_post(PV2_CAL_ACCEL, &s_cal);
    (void)fsh_apply_post(PV2_CAL_COMPASS, &s_cal);
    (void)fsh_apply_post(PV2_CAL_LEVEL, &s_cal);
    sticks_apply(&s_cal.sticks);                    /* invalid (never calibrated) = the default scale */
    return &s_cal;
}

void app_init(const app_task_cfg_t *cfg)
{
    s_cfg = *cfg;
    if (s_cfg.n_motors == 0u || s_cfg.n_motors > PV2_MOTORS_MAX) s_cfg.n_motors = 4u;
    s_esc_tlm = 0u;
    s_sensors = sensors_now();
    fc_set_sensors(s_sensors);
    ackc_reset();
    const cal_config_t cc = { s_sensors, s_cfg.motors_built, cal_apply,
                              s_cfg.batt_monitor ? cal_batt : NULL, cal_rc, cal_test_motor };
    cal_init(&cc, &s_cal);
    s_pend = 0u; s_list_next = -1;
    memset(s_rep, 0, sizeof s_rep);
    s_fl_count = 0u;
    s_have_logmsg = 0u;
    s_owner = LINK_NONE; s_dest = DEST_ALL; s_link = LINK_BLE;
    s_usb_was = s_usb_now = 0u; s_cal_link = LINK_BLE;
    s_chk_have = 0u; s_chk_n = 0u;
    rates_default();
    bc_init(&s_bc);
}

/* MCUboot: confirm the running firmware once it has been healthy for a minute (boot_confirm.h) */
static void boot_confirm_step(uint32_t now)
{
    if (!s_cfg.boot_confirm) return;
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    const bc_in_t in = { e.imu_ok, e.running, armed_now() };
    if (!bc_step(&s_bc, &in, now) || fw_busy() || fc_flash_begin() != 0) return;
    bc_result(&s_bc, s_cfg.boot_confirm(), now);
    fc_flash_end();
}

/* the previous run ended with a fault, a watchdog reset or armed: told at every connection until the first ARM */
static uint8_t s_flown;
static void send_restart(uint32_t now)
{
    if (s_cfg.restart && !s_flown) send_event(PV2_EV_ERROR, PV2_E_FC_RESTARTED, (int32_t)s_cfg.restart, now);
}

void app_step(uint32_t now)
{
    s_now = now;
    fc_app_alive(now);
    if (armed_now()) s_flown = 1u;
    boot_confirm_step(now);
    /* sensors found later (expansion board plugged in while disarmed) */
    const uint16_t sn = sensors_now();
    if (sn != s_sensors && !armed_now()) {
        s_sensors = sn;
        fc_set_sensors(sn);
        cal_set_sensors(sn);
        if (tlm_ble_state() == TLM_BLE_STREAMING) send_caps();
    }

    /* links: who is open, who has control of the configuration */
    s_usb_now = usbl_open(now);
    {
        /* BLE counts as open while the app talks (heartbeat 5 Hz), as USB while a program holds DTR or sent a
         * command in the last 3 s. Windows can keep the radio link of an app that pressed "Disconnect" open, so
         * STREAMING alone kept the control on BLE and a PC opened later never got it (#37, bench 24/11). */
        const uint8_t ble = (uint8_t)(tlm_ble_state() == TLM_BLE_STREAMING &&
                                      appl_silence_ms(now, 0u) < APP_BLE_OPEN_MS);
        if (s_owner == LINK_BLE && !ble) s_owner = LINK_NONE;
        if (s_owner == LINK_USB && !s_usb_now) s_owner = LINK_NONE;
        if (s_owner == LINK_NONE) s_owner = ble ? LINK_BLE : (s_usb_now ? LINK_USB : LINK_NONE);
    }
    /* a program opened the USB port: CAPS, INIT, CHECKS to it, as to a BLE subscriber */
    if (s_usb_now && !s_usb_was) {
        ackc_reset_ops(0x80u, 0x80u);                    /* new USB session: forget its old ACKs only */
        s_dest = LINK_USB;
        send_caps(); send_init(); send_checks(1u);
        s_dest = DEST_ALL;
        if (tlm_ble_state() != TLM_BLE_STREAMING) {
            rates_default();
            s_t_flight = s_t_nav = s_t_motors = s_t_system = s_t_power = now;
            s_t_checks = now + 500u; s_t_caps = now + 5000u;
        }
    }
    s_usb_was = s_usb_now;

    /* new subscriber: CAPS, INIT, CHECKS first, then the periodic streams (§2) */
    if (tlm_ble_take_subscribe()) {
        ackc_reset_ops(0x80u, 0x00u);                    /* BLE entries only: the USB link keeps its cache */
        s_list_next = -1;
        rates_default();
        s_dest = LINK_BLE;
        send_caps();
        send_init();
        send_checks(1u);
        send_restart(now);
        s_dest = DEST_ALL;
        tlm_ble_open_streams();
        s_t_flight = s_t_nav = s_t_motors = s_t_system = s_t_power = now;
        s_t_checks = now + 500u; s_t_caps = now + 5000u;
    }

    commands(now);
    usb_commands(now);
    events(now);
    repeats(now);
    calibration(now);
    fw_step(now);

    /* ground information for ARM (10 Hz) */
    if (due(now, &s_t_ground, 100u)) {
        refresh_checks(0u);
        fc_set_ground_info(s_ready, s_batt_fail, cal_running());
    }

    battery_flight();
    log_ble_out();
    streams(now, armed_now());
    list_pace();
}

/* ------------------------------------------------------------------ RTOS shell */
#ifndef HOST_TEST
#include "cmsis_os2.h"

volatile uint8_t g_dbg_app_stop;             /* bench (Live Expressions, props off): 1 = this task stops */
static void AppTask(void *arg)
{
    (void)arg;
    for (;;) {
        while (g_dbg_app_stop) osDelay(5u);
        app_step(osKernelGetTickCount());
        osDelay(5);
    }
}

int app_task_start(const app_task_cfg_t *cfg)
{
    app_init(cfg);
    /* 832 B peak measured under load (issue #61: calibrations, PARAM_SAVE, USB log, motor test, arming) */
    static const osThreadAttr_t a = { .name = "app", .priority = osPriorityBelowNormal,
                                      .stack_size = 2048 };
    return osThreadNew(AppTask, NULL, &a) ? 0 : -1;
}
#endif
