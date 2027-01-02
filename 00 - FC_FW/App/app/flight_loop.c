/**
 * @file  flight_loop.c
 * @brief See flight_loop.h. Everything here runs in the ImuTask.
 */
#include "flight_loop.h"
#include "alt_est.h"
#include "batt_task.h"
#include "board_temp.h"
#include "compass_sel.h"
#include "app_config.h"
#include "control_hooks.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flow_tof.h"
#include "gnss_pos.h"
#include "iis2mdc.h"
#include "imu_watch.h"
#include "log_feed.h"
#include "log_nav.h"
#include "log_queue.h"
#include "params.h"
#include "proto_v2.h"
#include "sample_clock.h"
#include <math.h>
#include <string.h>

#define RAD2DEG     57.29578f
#define G0          9.80665f
#define WAIT_MS     5u                       /* longest wait for an interrupt; also after an empty FIFO */
#define ACC_SAT_WINDOWS 3u                   /* a saturated sample is in this accelerometer window or one of the next */
#define MORE_EVENTS 2u                       /* compass and barometer */
#define GPS_EVENTS  1u                       /* compass of the GPS board */
#define SPARE_RETRY_MS 5000u
#define PUBLISH_MS  20u                      /* 50 Hz */

volatile uint8_t g_dbg_imu_off;

static floop_board_t s_board;
static floop_cfg_t   s_cfg;
static est_t          s_est;
static est_config_t   s_ec;                  /* estimator config (restart after a calibration) */
static alt_est_t      s_alt;
static flow_tof_t     s_ft;
static gnss_pos_t     s_gp;
static csel_t         s_cs;                  /* which compass gives the heading */
static float          s_fc_map[9], s_fc_latency[2];   /* compass of the flight controller: axes; age and its spread, s */
static const float    s_gps_map[9] = APP_GPS_MAG_MAP;
static sample_clock_t s_clk;
static imw_t          s_imw;                 /* IMU stall watch (#106) */
static isp_t          s_isp;                 /* second IMU */
static cal_set_t      s_calset;              /* calibration in effect, applied at event level */
static uint8_t        s_fifo[IMU_FIFO_MAX_WORDS * IMU_FIFO_WORD_BYTES];
static imu_event_t    s_ev[IMU_FIFO_MAX_WORDS + MORE_EVENTS + GPS_EVENTS];
static volatile floop_diag_t s_diag;

/* state of the loop, cleared by floop_init */
static struct {
    uint32_t wait_ms;                        /* next wait for the interrupt, 0 = read again at once */
    uint32_t svc_ms;                         /* last flight_service */
    uint32_t gyro_ms;                        /* last FIFO read with gyro samples */
    uint8_t  feed;                           /* the watchdog may be fed (imw_feed_wdg) */
    uint8_t  imu_up, imu_ok;                 /* imu_init done; imw_ok() */
    uint16_t sensors;                        /* PV2_S_*: the IMU, and what more_events has given */
    /* from the accelerometer windows */
    float    vib2;                           /* EMA of (|a| - 1 g)^2, g^2 */
    float    a_up_lp;                        /* vertical acceleration, ~10 Hz low-pass (hover estimate) */
    float    f_g;                            /* specific force of the last window, g */
    float    a_w[3];                         /* world acceleration without gravity, m/s^2 */
    uint8_t  cal_div;
    /* from the events */
    uint16_t acc_clip;                       /* SYSTEM.accClip: since arm */
    uint8_t  acc_sat;                        /* accelerometer windows that may hold a saturated sample */
    uint8_t  gyro_sat;                       /* a gyro axis saturated since the last fc_service (launch) */
    btemp_t  temp;                           /* IMUs and barometer (board_temp.h) */
    uint8_t  was_armed;
    float    gps_mag[3];                     /* last sample of the GPS compass, uT, axes of the sensor */
    uint8_t  gps_mag_new;                    /* it still has to go to the estimator */
    /* statistics, 1 s windows */
    uint32_t cpu_cyc, stat_ms, stat_win;
    uint32_t stat_cyc, idle_cyc;             /* counters at the start of the window */
    float    loop_hz, cpu_pct;
    uint8_t  backlog;                        /* the second IMU took over: old samples in its FIFO */
    uint32_t spare_ms;                       /* last restart of the second IMU */
    uint32_t pub_ms, log50_ms, log20_ms, log10_ms, log1s_ms;
} s;

const volatile floop_diag_t *floop_diag(void) { return &s_diag; }
const est_t *floop_est(void)               { return &s_est; }
const isp_t *floop_spare(void)             { return &s_isp; }

void floop_wdg_feed(void)
{
    if (s.feed) s_board.wdg_feed();
}

/* ================================================================ accelerometer windows (est_process, FLOOP_ACC_HZ) */
/* specific force magnitude (g) and world acceleration without gravity (m/s^2, NWU) of an acc window */
static void world_accel(const float q[4], const float f[3], float nom)
{
    const float w = q[0], x = q[1], y = q[2], z = q[3];
    const float fw[3] = {
        (1.0f - 2.0f * (y*y + z*z)) * f[0] + 2.0f * (x*y - w*z) * f[1] + 2.0f * (x*z + w*y) * f[2],
        2.0f * (x*y + w*z) * f[0] + (1.0f - 2.0f * (x*x + z*z)) * f[1] + 2.0f * (y*z - w*x) * f[2],
        2.0f * (x*z - w*y) * f[0] + 2.0f * (y*z + w*x) * f[1] + (1.0f - 2.0f * (x*x + y*y)) * f[2] };
    s.f_g = sqrtf(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]) / nom;
    s.a_w[0] = fw[0] / nom * G0;
    s.a_w[1] = fw[1] / nom * G0;
    s.a_w[2] = (fw[2] / nom - 1.0f) * G0;
}

static void vibration(const float a[3], float nom)
{
    const float am = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    const float d = am - nom;
    s.vib2 += 0.004f * (d*d - s.vib2);            /* ~1 s at 240 Hz */
}

static float scale_or_1(float k) { return (k > 0.0f) ? k : 1.0f; }

/* the compass in use as the estimator took it, the other one as it came; both without calibration */
static void cal_compasses(const est_t *e, cal_sample_t *c)
{
    memcpy(c->mag, s_cs.d[CSEL_FC].raw, sizeof c->mag);
    memcpy(c->mag_gps, s_cs.d[CSEL_GPS].raw, sizeof c->mag_gps);
    c->mag_new = s_cs.d[CSEL_FC].fresh;
    c->mag_gps_new = s_cs.d[CSEL_GPS].fresh;
    s_cs.d[CSEL_FC].fresh = s_cs.d[CSEL_GPS].fresh = 0u;
    if (s_cs.src != CSEL_FC) return;
    for (int i = 0; i < 3; ++i) c->mag[i] = e->mag[i] / scale_or_1(s_calset.compass.scale[i]) + s_calset.compass.hi[i];
    c->mag_new = (uint8_t)((e->flags & EST_F_MAG_NEW) != 0u);
}

/* raw samples (calibration in effect removed) for a calibration in progress, ~48 Hz */
static void cal_sample(const est_t *e, const float q[4])
{
    if (s_isp.used || !g_fsh_cal_want || (++s.cal_div % 5u) != 0u) return;
    cal_sample_t c;
    for (int i = 0; i < 3; ++i) {
        c.acc[i]  = e->acc_mean[i] / scale_or_1(s_calset.accel.scale[i]) + s_calset.accel.off[i];
        c.gyro[i] = e->gyro_mean[i] + s_calset.gyro.bias[i];
    }
    cal_compasses(e, &c);
    memcpy(c.q, q, sizeof c.q);
    c.running = e->running;
    c.temp_c = btemp_shown(&s.temp);
    (void)fsh_cal_push(&c);
}

static void on_state(const est_t *e, void *user)
{
    (void)user;
    float q[4];
    iekf_get_quat(&e->f, q);
    const float a_up = alt_est_accel_up(q, e->acc_mean, e->f.nom_acc);
    alt_est_predict(&s_alt, a_up, e->win_s);
    if (s.acc_sat) { s.acc_sat--; alt_est_saturated(&s_alt, a_up); }
    s.a_up_lp += 0.207f * (a_up - s.a_up_lp);     /* 240 Hz, fc ~ 10 Hz: alpha = dt / (1/(2 pi 10) + dt) */
    const float nom = (e->f.nom_acc > 0.5f ? e->f.nom_acc : 1.0f);
    vibration(e->acc_mean, nom);
    world_accel(q, e->acc_mean, nom);             /* specific force and world acceleration (hand launch) */
    gp_predict(&s_gp, s.a_w, e->win_s);
    cal_sample(e, q);
    if (s_board.on_state) s_board.on_state(e);
}

static void on_init(const est_t *e, void *user)
{
    (void)user;
    if (s_board.on_init) s_board.on_init(e);
}

static void est_restart(void)
{
    est_init(&s_est, &s_ec, on_state, on_init, NULL);
    s_est.trace_enable = s_cfg.trace;
    gp_heading_restart(&s_gp);
}

static void alt_restart(void)
{
    alt_est_cfg_t ac;
    alt_est_default_cfg(&ac);
    alt_est_init(&s_alt, &ac);
}

/* a filter that is not a number stays so: no flight on it, and disarmed it starts again */
static uint8_t est_finite(const float q[4], uint8_t armed)
{
    if (isfinite(q[0] + q[1] + q[2] + q[3]) && isfinite(alt_est_h(&s_alt) + alt_est_vz(&s_alt))) return 1u;
    if (!armed) { alt_restart(); est_restart(); }
    return 0u;
}

/* ================================================================ calibrations */
static void correct_gyro(float v[3])
{
    for (int i = 0; i < 3; ++i) {
        if (fabsf(v[i]) > IMU_GYRO_SAT_RADS) s.gyro_sat = 1u;
    }
    if (s_isp.flying) isp_correct(&s_isp, 0u, v);
    else for (int i = 0; i < 3; ++i) v[i] -= s_calset.gyro.bias[i];
}

static void correct_acc(float v[3])
{
    const float top = s_isp.flying ? IMU_ACC_SAT_32G : IMU_ACC_SAT_G;
    if (fabsf(v[0]) > top || fabsf(v[1]) > top || fabsf(v[2]) > top) {
        if (s.acc_clip < 0xFFFFu) s.acc_clip++;
        s.acc_sat = ACC_SAT_WINDOWS;
    }
    if (s_isp.flying) { isp_correct(&s_isp, 1u, v); return; }
    for (int i = 0; i < 3; ++i) v[i] = scale_or_1(s_calset.accel.scale[i]) * (v[i] - s_calset.accel.off[i]);
}

static void to_body(const float *m, float v[3])
{
    const float x = v[0], y = v[1], z = v[2];
    for (int i = 0; i < 3; ++i) v[i] = m[3*i] * x + m[3*i + 1] * y + m[3*i + 2] * z;
}

/* gyro and accelerometer from the axes of the sensor to the ones of the body, before anything uses them */
static void imu_to_body(const float *map, imu_event_t *ev, size_t n)
{
    if (!map) return;
    for (size_t j = 0; j < n; ++j) if (ev[j].type == IMU_EV_GYRO || ev[j].type == IMU_EV_ACC) to_body(map, ev[j].v);
}

static size_t more_events(imu_event_t *ev)
{
    if (!s_board.more_events) return 0u;
    const size_t n = s_board.more_events(ev, MORE_EVENTS);
    for (size_t j = 0; j < n; ++j) {
        if (ev[j].type == IMU_EV_BARO) s.sensors |= PV2_S_BARO;
        if (ev[j].type == IMU_EV_MAG && !s_cs.optional) s.sensors |= PV2_S_MAG_FC;
    }
    return n;
}

/* Calibration in effect, applied to the raw events before the estimator: gyro bias, accelerometer offset/scale (the
 * compass is applied by the estimator: hard iron + scale). Also counts accelerometer clipping and takes the baro. */
static void correct_events(imu_event_t *ev, size_t n)
{
    for (size_t j = 0; j < n; ++j) {
        switch (ev[j].type) {
        case IMU_EV_GYRO: correct_gyro(ev[j].v); break;
        case IMU_EV_ACC:  correct_acc(ev[j].v);  break;
        case IMU_EV_BARO: alt_est_baro(&s_alt, btemp_baro(&s.temp, ev[j].v[0], ev[j].v[1], PARAM(P_BARO_TEMP_CO))); break;
        default: break;
        }
    }
}

/* ================================================================ compasses (compass_sel.h) */
/* the axes, the calibration and the latency of the compass in use. None: the board without a compass, or one that waits
 * for its own */
static void compass_to(est_config_t *cfg)
{
    const uint8_t gps = (uint8_t)(s_cs.src == CSEL_GPS);
    const cal_compass_t *const cal = gps ? &s_calset.compass_gps : &s_calset.compass;
    const est_compass_t c = {
        .map = gps ? s_gps_map : s_fc_map, .hard_iron = cal->hi, .scale = cal->scale,
        .latency_s = gps ? APP_GPS_MAG_LATENCY_S : s_fc_latency[0],
        .latency_std_s = gps ? APP_GPS_MAG_LATENCY_STD_S : s_fc_latency[1]
    };
    est_set_compass(cfg, &c);
}

static void compass_to_est(void)
{
    s_ec.no_mag = (uint8_t)(s_cs.src == CSEL_NONE && s_cs.optional);
    compass_to(&s_ec);
}

static void compass_calibrations(void)
{
    csel_set_cal(&s_cs, CSEL_FC, &s_calset.compass, (uint8_t)((s_calset.compass_done & CAL_COMPASS_FC) != 0u));
    csel_set_cal(&s_cs, CSEL_GPS, &s_calset.compass_gps, (uint8_t)((s_calset.compass_done & CAL_COMPASS_GPS) != 0u));
}

static float spin(void)
{
    const float *w = s_est.omega;
    return sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
}

/* a sample of the GPS board, from the queue of the ExtTask */
static void gps_compass(const ext_sample_t *x, uint32_t now)
{
    for (int i = 0; i < 3; ++i) s.gps_mag[i] = (float)x->mag[i] * (0.1f * IIS2MDC_MG_PER_LSB);     /* 1 mG = 0.1 uT */
    s.gps_mag_new = 1u;
    csel_sample(&s_cs, CSEL_GPS, s.gps_mag, now);
    if (s_est.running) csel_compare(&s_cs, spin(), now);
}

/* The estimator takes the samples of one compass: the ones of the flight controller become empty events when it is not the
 * one, the last one of the GPS board is added when it is. Returns the events. */
static size_t compass_events(imu_event_t *ev, size_t n)
{
    const uint32_t now = s_board.now_ms();
    for (size_t j = 0; j < n; ++j) {
        if (ev[j].type != IMU_EV_MAG || s_cs.optional) continue;
        csel_sample(&s_cs, CSEL_FC, ev[j].v, now);
        if (s_cs.src != CSEL_FC) ev[j].type = IMU_EV_NONE;
    }
    if (s.gps_mag_new && s_cs.src == CSEL_GPS) {
        memset(&ev[n], 0, sizeof ev[n]);
        ev[n].type = IMU_EV_MAG;
        memcpy(ev[n].v, s.gps_mag, sizeof s.gps_mag);
        n++;
    }
    s.gps_mag_new = 0u;
    for (size_t j = 0; j < n; ++j) if (ev[j].type == IMU_EV_MAG) s_diag.n_mag++;
    return n;
}

/* one calibration takes effect; returns 1 if the estimator must start again */
static uint8_t apply_calibration(const fsh_apply_t *a)
{
    switch (a->type) {
    case PV2_CAL_GYRO:
        /* the corrected gyro changes by -delta: move the IEKF bias with it */
        for (int i = 0; i < 3; ++i) s_est.f.b[i] -= a->set.gyro.bias[i] - s_calset.gyro.bias[i];
        s_calset.gyro = a->set.gyro;
        return 0u;
    case PV2_CAL_ACCEL:
        s_calset.accel = a->set.accel;
        return 1u;                               /* gravity reference changes */
    case PV2_CAL_COMPASS:
        cal_copy_type(&s_calset, &a->set, PV2_CAL_COMPASS);
        compass_calibrations();
        compass_to_est();
        return 1u;                               /* magnetic reference changes */
    case PV2_CAL_LEVEL:
        s_calset.level = a->set.level;
        ctrl_set_level_trim(a->set.level.roll_deg, a->set.level.pitch_deg);
        return 0u;
    default:
        cal_copy_type(&s_calset, &a->set, a->type);
        return 0u;
    }
}

/* A calibration from the AppTask (DONE or RESTORE): takes effect here. The estimator restart is only reachable while
 * disarmed (calibrations are refused when armed). */
static void take_calibrations(void)
{
    uint8_t restart = 0u;
    fsh_apply_t a;
    while (fsh_apply_take(&a)) { restart |= apply_calibration(&a); isp_forget(&s_isp); }
    if (restart) est_restart();
}

static void saved_calibrations(void)
{
    fsh_apply_t a;
    while (fsh_apply_take(&a)) cal_copy_type(&s_calset, &a.set, a.type);
    ctrl_set_level_trim(s_calset.level.roll_deg, s_calset.level.pitch_deg);
    compass_calibrations();
    compass_to_est();
}

/* The heading of the drone comes from another compass, or from none. Not while a calibration takes samples (it would stop
 * the estimator that gives them) and not indoors in flight, where no compass is used. */
static void compass_choice(uint32_t now, uint8_t armed)
{
    if (g_fsh_cal_want || fc_mag_hold()) return;
    switch (csel_step(&s_cs, (uint8_t)(PARAM(P_COMPASS_PRIMARY) > 0.5f), armed, now)) {
    case CSEL_RESTART:
        compass_to_est();
        est_restart();
        break;
    case CSEL_FALLBACK:
        compass_to(&s_est.cfg);
        est_align_mag(&s_est, s_cs.yaw, s_cs.gain);
        fc_raise_event(PV2_EV_WARN, PV2_E_COMPASS, PV2_COMPASS_OTHER);
        break;
    case CSEL_LOST: fc_raise_event(PV2_EV_ERROR, PV2_E_COMPASS, PV2_COMPASS_NONE); break;
    case CSEL_BACK: fc_raise_event(PV2_EV_INFO, PV2_E_COMPASS, PV2_COMPASS_BACK);  break;
    default: break;
    }
}

/* ================================================================ published estimate and flight log */
static float att_unc_deg(void)                   /* 1 sigma, largest axis */
{
    const float *P = s_est.f.P;
    float m = P[0];
    if (P[IEKF_NX + 1] > m) m = P[IEKF_NX + 1];
    if (P[2 * IEKF_NX + 2] > m) m = P[2 * IEKF_NX + 2];
    return sqrtf(m > 0.0f ? m : 0.0f) * RAD2DEG;
}

static float    vib_mg(void)         { return sqrtf(s.vib2) * 1000.0f; }
static float    mag_interf_pct(void) { return fabsf(s_est.f.last_mag_dev) * 100.0f; }
static uint32_t baro_pa(void)        { return s_alt.baro_ok ? (uint32_t)(s_alt.pressure + 0.5f) : 0u; }

static float cpu_pct(uint32_t dt_ms)             /* all tasks and interrupts, or the loop alone where the board cannot say */
{
    if (!s_board.idle_cycles) return (float)s.cpu_cyc * 100.0f / ((float)s_cfg.cycles_hz * (float)dt_ms * 1e-3f);
    const uint32_t t = s_board.cycles(), idle = s_board.idle_cycles();
    const float free_part = (float)(idle - s.idle_cyc) / (float)(t - s.stat_cyc);
    s.stat_cyc = t; s.idle_cyc = idle;
    return free_part < 1.0f ? 100.0f * (1.0f - free_part) : 0.0f;
}

static void read_temperature(uint8_t which, imu_t *imu, uint8_t up)
{
    float c = 0.0f;
    const uint8_t ok = (uint8_t)(up && imu_temperature(imu, &c) == IMU_OK);
    btemp_imu(&s.temp, which, ok, c);
}

/* a sensor that failed is not asked: each try could cost a time-out to the loop */
static void temperatures(void)
{
    read_temperature(0u, s_cfg.imu, (uint8_t)(s.imu_ok && !s_isp.flying));
    if (s_cfg.spare) read_temperature(1u, s_cfg.spare->imu, s_isp.up);
}

/* loop rate, CPU and temperatures over 1 s windows */
static void statistics(uint32_t now)
{
    if ((now - s.stat_ms) < 1000u) return;
    const uint32_t dtw = now - s.stat_ms;
    const uint32_t from = (s_est.win_count < s.stat_win) ? 0u : s.stat_win;      /* the estimator restarted: it counts from 0 */
    s.loop_hz = (float)(s_est.win_count - from) * 1000.0f / (float)dtw;
    s.cpu_pct = cpu_pct(dtw);
    temperatures();
    s.stat_win = s_est.win_count; s.stat_ms = now; s.cpu_cyc = 0u;
}

static void publish_attitude(fsh_est_t *o)
{
    o->imu_ok = (uint8_t)(s.imu_up && s.imu_ok);     /* CHECKS item IMU: also a stalled sensor (#106) */
    o->imu_note = isp_note(&s_isp);
    o->running = s_est.running;
    o->acc_gated = (uint8_t)(s_est.f.acc_infl > 2.0f);
    o->mag_gated = (uint8_t)(s_est.f.mag_infl > 2.0f);
    iekf_get_quat(&s_est.f, o->q);
    o->att_unc_deg = s_est.running ? att_unc_deg() : 180.0f;
    o->mag_interf_pct = mag_interf_pct();
    o->mag_src = s_cs.src;
    const uint32_t now = s_board.now_ms();
    const uint8_t both = (uint8_t)(csel_measures(&s_cs, CSEL_FC, now) && csel_measures(&s_cs, CSEL_GPS, now));
    o->mag_lost = (uint8_t)(!s_ec.no_mag && !csel_measures(&s_cs, s_cs.src, now));
    o->mag_differ = (uint8_t)(both && csel_differ(&s_cs));      /* a board that was unplugged is no reason for a warning */
    o->mag_compared = (uint8_t)(csel_diff_deg(&s_cs, &o->mag_diff_deg) && both);
    o->vib_mg = vib_mg();
    o->acc_clip = s.acc_clip;
    o->loop_hz = s.loop_hz;
    o->jitter_us = s_clk.jitter_us;
    o->cpu_pct = s.cpu_pct;
    o->imu_temp_c = btemp_shown(&s.temp);
}

static void publish_vertical(fsh_est_t *o)
{
    o->alt_valid = s_alt.valid;
    o->tof_valid = s_alt.tof_valid;
    o->tof_ground = s_alt.tof_ground;
    o->h = alt_est_h(&s_alt);
    o->vz = alt_est_vz(&s_alt);
    o->tof_h = s_alt.tof_h;
    o->tof_mm = s_ft.tof_mm;
    o->flow_q = s_ft.flow_q;
    o->flow_ok = s_ft.flow_ok;
    o->flow_usable = s_ft.flow_usable;
    o->vel_body[0] = s_ft.v[0]; o->vel_body[1] = s_ft.v[1];
    o->baro_pa = baro_pa();
    o->decl = s_gp.e.decl;
    o->gnss_usable = (uint8_t)(s_gp.e.ok && s_gp.heading_ok && !s_gp.w.bad);
    o->pos_sd = pe_sigma(&s_gp.e);
    o->gnss_speed = sqrtf(s_gp.e.v[0] * s_gp.e.v[0] + s_gp.e.v[1] * s_gp.e.v[1]);
}

static void publish_est(uint32_t now)
{
    if ((now - s.pub_ms) < PUBLISH_MS) return;
    s.pub_ms = now;
    statistics(now);
    fsh_est_t o;
    memset(&o, 0, sizeof o);
    publish_attitude(&o);
    publish_vertical(&o);
    o.sensors = s.sensors;
    fsh_est_write(&o);
}

static void log_motors(uint32_t now)
{
    fc_motors_t m;
    if (fc_motors(&m)) logf_motors(now, &m, (uint8_t)(PARAM(P_MOTOR_POLES) + 0.5f));
}

/* flight log: 50 Hz attitude and vertical, 20 Hz motors, 1 Hz temperatures, 10 Hz flight state and estimator (records are queued only while a log is
 * open, see log_feed.h) */
static void log_records(uint32_t now, const float q[4], const fc_vert_t *v, const fc_setpoint_t *sp)
{
    if (!log_q_active()) return;
    if (logf_due(&s.log50_ms, now, 20u)) {
        logf_att(now, q, s_est.omega, s_est.acc_mean);
        logf_vert(now, v, sp, s_ft.tof_mm, baro_pa());
    }
    if (logf_due(&s.log1s_ms, now, 1000u)) logf_temp(now, &s.temp);
    if (logf_due(&s.log20_ms, now, 50u)) log_motors(now);
    if (logf_due(&s.log10_ms, now, 100u)) {
        logf_nav(now, &s_gp, v);
        fc_state_t f;
        memset(&f, 0, sizeof f);
        fc_snapshot(&f);
        logf_flight(now, &f);
        logf_est(now, s_est.f.b, att_unc_deg(), vib_mg(), s.loop_hz, s_clk.jitter_us, s.cpu_pct, mag_interf_pct());
    }
}

/* ================================================================ flight core, ~250 Hz */
static float cell_voltage(void)                  /* sagged, V; 0 = unknown */
{
    batt_state_t b;
    batt_read(&b);
    return (b.present && b.cells) ? b.cell_v : 0.0f;
}

/* the state the flight core works on; the validity flags are read here, at every service */
static void vertical_state(fc_vert_t *v, uint8_t est_ok, const float q[4], float cos_tilt)
{
    const float *w = s_est.omega;
    memset(v, 0, sizeof *v);
    v->valid = s_alt.valid && est_ok;
    v->h = alt_est_h(&s_alt);
    v->vz = alt_est_vz(&s_alt);
    v->tof_valid = s_alt.tof_valid;
    v->tof_ground = s_alt.tof_ground;
    v->tof_h = s_alt.tof_h;
    v->cos_tilt = cos_tilt;
    v->flow_q = s_ft.flow_q;
    v->flow_usable = s_ft.flow_usable;
    v->a_up = s.a_up_lp - s_alt.x[3];                /* accelerometer bias of the altitude filter removed */
    v->vel_b[0] = s_ft.v[0]; v->vel_b[1] = s_ft.v[1];    /* flow ground speed, body axes (0 when not usable) */
    v->yaw = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    v->f_g = s.f_g;
    v->a_w[0] = s.a_w[0]; v->a_w[1] = s.a_w[1]; v->a_w[2] = s.a_w[2];
    v->w = sqrtf(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
    v->gyro_sat = s.gyro_sat; s.gyro_sat = 0u;
    memcpy(v->w_b, w, sizeof v->w_b);
    v->v_cell = cell_voltage();
}

/* the queue of the ExtTask: height and flow, compass of the GPS board */
static void expansion_samples(uint32_t now, float cos_tilt)
{
    ext_sample_t x;
    while (ext_take(&x)) {
        if (x.kind == EXT_MAG) gps_compass(&x, now);
        else ftof_sample(&s_ft, &s_alt, &x, now, cos_tilt, s_est.omega);
    }
    ftof_silence(&s_ft, now);
}

/* the heading comes from a calibrated compass that measures: without it a position cannot be held */
static uint8_t heading_known(uint32_t now)
{
    return (uint8_t)(s_cs.src != CSEL_NONE && s_cs.d[s_cs.src].calibrated && csel_measures(&s_cs, s_cs.src, now));
}

static void flight_service(void)
{
    const uint32_t now = s_board.now_ms();
    if ((now - s.svc_ms) < s_cfg.service_ms) return;
    s.svc_ms = now;

    take_calibrations();

    float q[4];
    iekf_get_quat(&s_est.f, q);
    const float ct = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);         /* R33 */
    expansion_samples(now, ct);

    /* a stalled IMU (bus error, sensor reset) makes the estimate unusable at once */
    const uint8_t est_ok = (uint8_t)(est_finite(q, s.was_armed) && s_est.running && (now - s.gyro_ms) < FLOOP_IMU_STALE_MS);
    fc_vert_t v;
    vertical_state(&v, est_ok, q, ct);
    gp_service(&s_gp, &v, s.was_armed, (uint8_t)(est_ok && heading_known(now)), now);
    fc_service(now, est_ok, &v);
    s_est.vector_hold = fc_vector_hold();            /* flip: gyro only until level again (ADR 0012) */
    est_mag_hold(&s_est, fc_mag_hold());             /* indoors: heading on the gyro while armed (F9) */
    (void)ctrl_service(now);                         /* rate loop stalled while armed: motors off */

    fc_setpoint_t sp;
    fc_setpoint(&sp);
    if (sp.armed && !s.was_armed) s.acc_clip = 0u;   /* SYSTEM.accClip counts since arm */
    s.was_armed = sp.armed;
    est_flight(&s_est, sp.armed);                    /* the accelerometer shows the thrust, not the vertical */
    s_alt.flying = sp.in_air;
    compass_choice(now, sp.armed);
    log_records(now, q, &v, &sp);                    /* the attitude / rate loops read sp in ctrl_loop.c */
    publish_est(now);
}

/* ================================================================ IMU stall watch and watchdog */
/* The control loop is alive. Not when the IMU has been lost for IMW_RESET_MS while disarmed: then the watchdog resets
 * the MCU as a last resort (#106) */
static void watchdog(void)
{
    fc_setpoint_t sp;
    fc_setpoint(&sp);
    s.feed = imw_feed_wdg(&s_imw, s_board.now_ms(), sp.armed);
    floop_wdg_feed();
}

static void bench_imu_off(void)
{
    if (!g_dbg_imu_off) return;
    g_dbg_imu_off = 0u;
    (void)lsm6dsv16x_xl_data_rate_set(&s_cfg.imu->ctx, LSM6DSV16X_ODR_OFF);
    (void)lsm6dsv16x_gy_data_rate_set(&s_cfg.imu->ctx, LSM6DSV16X_ODR_OFF);
}

/* On success the estimator restarts: the attitude across the gap is unknown, and it needs its static start (~2 s
 * still). */
static void imu_recover(void)
{
    isp_leave(&s_isp);                               /* the spare was flying and stopped too: back to the first */
    s.imu_up = (uint8_t)(s_board.imu_restart() == IMU_OK);
    if (s.imu_up) est_restart();
    sclk_restart(&s_clk);
    s.wait_ms = 0u;                                  /* read the FIFO at once */
}

/* no gyro for IMW_STALL_MS -> event, disarm if armed, bus recovery + re-init (#106). 1 = a recovery ran */
static uint8_t imu_watch(void)
{
    imw_out_t wo;
    imw_step(&s_imw, s_board.now_ms(), &wo);
    s.imu_ok = imw_ok(&s_imw);
    if (wo.event) {
        fc_raise_event(wo.level, wo.code, wo.arg);
        if (wo.code == PV2_E_IMU_LOST) fc_imu_lost();
    }
    if (wo.recover) imu_recover();
    return wo.recover;
}

/* ================================================================ samples */
/* INT1 is a LEVEL ("FIFO level >= watermark") while the EXTI fires on its RISING EDGE. If one read falls behind
 * (start-up of the BLE stack, a bus retry, ...), the FIFO stays above the watermark after the read, INT1 never goes low
 * again and no further edge arrives: the task would live on the 5 ms timeout, read big chunks, hit the DMA timeout and
 * lose samples (seen with BLE: 0 IRQ/s, ~39 % of the gyro samples, ~50 bus errors/s).
 * Hence: after a read that found much more than the watermark, or after a wake-up by timeout, read again at once; the
 * FIFO drops below the watermark, INT1 goes low and the next sample produces an edge again. */
static void next_wait(uint16_t words, uint8_t by_irq)
{
    if (words >= 2u * s_cfg.watermark_words || (!by_irq && s.wait_ms != 0u)) {
        s.wait_ms = 0u;                              /* drain now: let INT1 fall */
        s_diag.drain_reads++;
    } else {
        s.wait_ms = WAIT_MS;
    }
}

/* the IMU in use */
static imu_t       *now_imu(void)     { return s_isp.flying ? s_cfg.spare->imu : s_cfg.imu; }
static const float *now_imu_map(void) { return s_isp.flying ? s_cfg.spare->imu_map : s_cfg.imu_map; }

/* one burst of an IMU -> s_fifo, and to the raw record */
static int32_t burst(uint8_t imu, uint16_t words)
{
    const uint32_t cyc = s_board.cycles();
    if ((imu ? s_cfg.spare->fifo_read : s_board.fifo_read)(s_fifo, (uint16_t)(words * IMU_FIFO_WORD_BYTES)) != 0) return -1;
    if (s_board.raw) s_board.raw(imu, s_fifo, words, cyc);
    return 0;
}

/* FIFO of the IMU in use -> s_fifo; returns the words read, 0 = none */
static uint16_t read_fifo(uint8_t by_irq)
{
    uint16_t words = 0;
    if (imu_fifo_level(now_imu(), &words) != IMU_OK) { s_diag.bus_err++; s.wait_ms = WAIT_MS; return 0u; }
    if (words == 0u) { s.wait_ms = WAIT_MS; return 0u; }
    if (words > IMU_FIFO_MAX_WORDS) { words = IMU_FIFO_MAX_WORDS; s_diag.fifo_ovr++; }
    if (burst(s_isp.flying, words) != 0) { s_diag.bus_err++; s.wait_ms = 1u; return 0u; }
    next_wait(words, by_irq);
    return words;
}

static void count_words(const imu_parse_stats_t *ps)
{
    s_diag.n_gyro += ps->gyro;  s_diag.n_acc += ps->acc;
}

/* ---- the second IMU (imu_spare.h) */
static void compare_with(uint8_t src, size_t n)
{
    const uint32_t now = s_board.now_ms();
    for (size_t j = 0; j < n; ++j) {
        if (s_ev[j].type == IMU_EV_GYRO) isp_sample(&s_isp, src, 0u, s_ev[j].v, now);
        if (s_ev[j].type == IMU_EV_ACC)  isp_sample(&s_isp, src, 1u, s_ev[j].v, now);
    }
}

static void spare_read(void)
{
    const floop_spare_t *const p = s_cfg.spare;
    uint16_t words = 0u;
    if (imu_fifo_level(p->imu, &words) != IMU_OK) { s_diag.spare_err++; return; }
    if (words > IMU_FIFO_MAX_WORDS) words = IMU_FIFO_MAX_WORDS;
    if (!words) return;
    if (burst(1u, words) != 0) { s_diag.spare_err++; return; }
    imu_parse_stats_t ps = { 0 };
    const size_t n = imu_fifo_parse(p->imu, s_fifo, words, s_ev, IMU_FIFO_MAX_WORDS, &ps);
    imu_to_body(p->imu_map, s_ev, n);
    compare_with(1u, n);
    s_diag.n_spare += ps.gyro;
}

/* The samples that wait in its FIFO are the ones the first did not give: the loop reads them next, and the attitude has no
 * gap. The estimator goes on. */
static void spare_takes_over(void)
{
    uint16_t words = 0u;
    if (imu_fifo_level(s_cfg.spare->imu, &words) != IMU_OK || !words) return;
    isp_take(&s_isp);
    sclk_init(&s_clk, s_cfg.spare->imu->odr_hz, s_cfg.cycles_hz, s_cfg.watermark_words / 2u);
    s.wait_ms = 0u;
    s.backlog = 1u;
    fc_raise_event(PV2_EV_CRITICAL, PV2_E_IMU_SPARE, PV2_IMU2_FLYING);
}

/* It takes some 20 ms if the sensor answers, nothing if it does not: only on the ground */
static void spare_restart(uint32_t now)
{
    if (s_isp.up || (uint32_t)(now - s.spare_ms) < SPARE_RETRY_MS) return;
    s.spare_ms = now;
    (void)s_cfg.spare->imu_restart();
}

/* after the control has had its samples. While the first is silent, the ones of the spare stay in its FIFO */
static void spare(uint8_t first_read)
{
    static const uint8_t level[] = { [PV2_IMU2_STOPPED] = PV2_EV_WARN, [PV2_IMU2_DIFFER] = PV2_EV_ERROR, [PV2_IMU2_GOOD] = PV2_EV_INFO };
    if (!s_cfg.spare || s_isp.used) return;
    fc_setpoint_t sp;
    fc_setpoint(&sp);
    const uint32_t now = s_board.now_ms();
    if (isp_wanted(&s_isp, now, sp.armed)) { spare_takes_over(); return; }
    if (!first_read) return;
    spare_read();
    const uint8_t news = isp_step(&s_isp, s_board.now_ms(), sp.armed);
    if (news) fc_raise_event(level[news], PV2_E_IMU_SPARE, news);
    if (!sp.armed) spare_restart(now);
}

/* s_fifo -> s_ev, corrected; returns the events */
static size_t decode(uint16_t words, uint32_t edge_cyc)
{
    imu_parse_stats_t ps = { 0 };
    size_t n = imu_fifo_parse(now_imu(), s_fifo, words, s_ev, IMU_FIFO_MAX_WORDS, &ps);
    imu_to_body(now_imu_map(), s_ev, n);
    n += more_events(&s_ev[n]);
    correct_events(s_ev, n);
    if (s_cfg.spare && !s_isp.flying) compare_with(0u, n);
    n = compass_events(s_ev, n);
    /* After a restart that failed, samples can come back by themselves (a cable touching again). They do not count: the
     * attitude across the gap is unknown, so the watch must go on until a restart succeeds and the estimator starts again. */
    if (ps.gyro && s.imu_up) { s.gyro_ms = s_board.now_ms(); imw_sample(&s_imw, s.gyro_ms); }
    count_words(&ps);
    if (!s.backlog) sclk_read(&s_clk, edge_cyc, ps.gyro);
    else { sclk_skip(&s_clk, edge_cyc); s.backlog = (uint8_t)(words > s_cfg.watermark_words); }
    s_diag.odr_hz = s_clk.odr_hz;
    return n;
}

/* propagation, control and motors (see on_state and ctrl_loop.c) */
static void estimate(size_t n, uint16_t words)
{
    const uint32_t c0 = s_board.cycles();
    est_process(&s_est, s_ev, n, s_clk.period);
    const uint32_t cyc = s_board.cycles() - c0;
    s_diag.proc_cyc_last = cyc;
    s.cpu_cyc += cyc;
    if (cyc > s_diag.proc_cyc_max) s_diag.proc_cyc_max = cyc;
    if (words > s_diag.words_max) s_diag.words_max = words;
}

/* ================================================================ */
void floop_init(const floop_board_t *board, const floop_cfg_t *cfg)
{
    s_board = *board;
    s_cfg = *cfg;
    s_ec = *cfg->est;
    memcpy(s_fc_map, s_ec.mag_map, sizeof s_fc_map);
    s_fc_latency[0] = s_ec.mag_latency_s;
    s_fc_latency[1] = s_ec.mag_latency_std_s;
    csel_init(&s_cs, s_fc_map, s_gps_map, s_ec.no_mag);
    memset(&s, 0, sizeof s);
    btemp_init(&s.temp);
    isp_init(&s_isp, 0u, 0u, 0u);
    memset(&s_calset, 0, sizeof s_calset);
    s.wait_ms = WAIT_MS;
    s.feed = 1u; s.imu_up = 1u; s.imu_ok = 1u;
    s.f_g = 1.0f;
    s.sensors = PV2_S_IMU;
    alt_restart();
    ftof_init(&s_ft);
    gp_init(&s_gp);
    saved_calibrations();
    est_restart();
    ctrl_init();
    sclk_init(&s_clk, cfg->imu->odr_hz, cfg->cycles_hz, cfg->watermark_words / 2u);
    s_diag.odr_hz = s_clk.odr_hz;
}

void floop_start(void)
{
    s.svc_ms = s_board.now_ms();
    imw_init(&s_imw, s.svc_ms);
    s.gyro_ms = s.svc_ms;
    s.spare_ms = s.svc_ms;
    isp_init(&s_isp, (uint8_t)(s_cfg.spare != NULL), (uint8_t)(s_cfg.spare && s_cfg.spare->up), s.svc_ms);
}

void floop_step(void)
{
    watchdog();
    flight_service();
    bench_imu_off();
    if (imu_watch()) return;

    uint32_t edge_cyc = 0u;
    const uint8_t by_irq = (s_isp.flying ? s_cfg.spare->wait_samples : s_board.wait_samples)(s.wait_ms, &edge_cyc);
    const uint16_t words = read_fifo(by_irq);
    if (words) {
        const size_t n = decode(words, edge_cyc);
        estimate(n, words);
    }
    spare((uint8_t)(words != 0u));
}
