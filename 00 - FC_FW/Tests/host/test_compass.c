/**
 * @file  test_compass.c
 * @brief The two compasses (ADR 0019): choice, comparison and fallback in the real flight loop with the real estimator,
 *        on a simulated drone; and the calibration of both with one movement (calib_mgr.c, cal_compass.c).
 *
 * Simulated: IMU at 960 Hz, compass of the flight controller at 100 Hz in the FIFO, compass of the GPS board at 50 Hz in the
 * queue of the ExtTask, each with its axes. The true attitude is known. The flight core is a stub: armed and indoors are given.
 */
#include "calib_mgr.h"
#include "compass_sel.h"
#include "app_config.h"
#include "est_config.h"
#include "batt_task.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flight_loop.h"
#include "iis2mdc.h"
#include "params.h"
#include "proto_v2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_pass, s_fail;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define D2R 0.017453292519943295
#define DT  (1.0 / 960.0)

static uint64_t s_rng = 88172645463325252ull;
static double urand(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static double grand(void) { double s = 0; for (int i = 0; i < 4; ++i) s += urand(); return (s - 2.0) * 1.732; }

/* ================================================================ the drone */
typedef struct {
    uint8_t on;
    double  turn;                /* rad: mounted turned to the left, the compass reads this much more      */
    double  gain;                /* error of the field strength                                         */
    double  iron[3];             /* uT, body: disturbance                                               */
    double  dip;                 /* uT, added downwards                                                  */
} mag_sim_t;
static struct {
    double  t, R[9], w[3], next_fc, next_gps;
    double  old[8][9];           /* attitude in the last 8 steps: what a compass gives is 8 ms old */
    unsigned k;
    uint8_t armed, indoor, fly;
    mag_sim_t fc, gps;
} d;
static const double k_earth[3] = { 25.4, 0.0, -40.7 };       /* uT, north west up */

static void turn_by(const double w[3])
{
    const double a[3] = { w[0]*DT, w[1]*DT, w[2]*DT };
    const double E[9] = { 1 - 0.5*(a[1]*a[1] + a[2]*a[2]), 0.5*a[0]*a[1] - a[2], 0.5*a[0]*a[2] + a[1],
                          0.5*a[0]*a[1] + a[2], 1 - 0.5*(a[0]*a[0] + a[2]*a[2]), 0.5*a[1]*a[2] - a[0],
                          0.5*a[0]*a[2] - a[1], 0.5*a[1]*a[2] + a[0], 1 - 0.5*(a[0]*a[0] + a[1]*a[1]) };
    double N[9];
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { N[3*r+c] = 0; for (int k = 0; k < 3; ++k) N[3*r+c] += d.R[3*r+k] * E[3*k+c]; }
    /* rows: orthonormal again */
    double n = sqrt(N[0]*N[0] + N[1]*N[1] + N[2]*N[2]);
    for (int i = 0; i < 3; ++i) N[i] /= n;
    double p = N[0]*N[3] + N[1]*N[4] + N[2]*N[5];
    for (int i = 0; i < 3; ++i) N[3+i] -= p * N[i];
    n = sqrt(N[3]*N[3] + N[4]*N[4] + N[5]*N[5]);
    for (int i = 0; i < 3; ++i) N[3+i] /= n;
    N[6] = N[1]*N[5] - N[2]*N[4]; N[7] = N[2]*N[3] - N[0]*N[5]; N[8] = N[0]*N[4] - N[1]*N[3];
    memcpy(d.R, N, sizeof N);
}

/* what a compass measures, body axes */
static void field(const mag_sim_t *m, double b[3])
{
    /* a compass turned to the left by a sees the field turned to the right: the heading it gives is a more */
    const double w[3] = { k_earth[0], k_earth[1], k_earth[2] - m->dip };
    const double *const R = d.old[d.k % 8u];                   /* the oldest */
    double v[3];
    for (int i = 0; i < 3; ++i) v[i] = m->gain * (R[i]*w[0] + R[3+i]*w[1] + R[6+i]*w[2]);
    const double c = cos(m->turn), s = sin(m->turn);
    b[0] = c*v[0] + s*v[1] + m->iron[0]; b[1] = -s*v[0] + c*v[1] + m->iron[1]; b[2] = v[2] + m->iron[2];
    for (int i = 0; i < 3; ++i) b[i] += 0.3 * grand();
}

/* ================================================================ stubs of the board */
static ext_sample_t s_q[32];
static uint32_t s_qw, s_qr;
uint16_t ext_sensors(void) { return 0u; }
int ext_gnss_read(ext_gnss_t *g) { (void)g; return 0; }
int ext_take(ext_sample_t *x) { if (s_qr == s_qw) return 0; *x = s_q[s_qr++ % 32u]; return 1; }

static uint32_t now_ms(void) { return (uint32_t)(d.t * 1e3); }
static uint32_t cycles(void) { return (uint32_t)(uint64_t)(d.t * 64e6); }
static imu_event_t s_e[4];
static size_t s_en;

/* two gyro steps per read, as with the watermark of the board */
static void one_step(void)
{
    double w[3] = { d.w[0], d.w[1], d.w[2] };
    if (d.fly) {                                               /* manoeuvres within about 25 deg, turning slowly */
        w[0] = 1.0 * sin(3.1 * d.t) - 1.5 * d.R[7];
        w[1] = 0.9 * sin(2.3 * d.t + 1.0) + 1.5 * d.R[6];
        w[2] = 0.5 * sin(0.3 * d.t);
    }
    const double noise = d.fly ? 0.03 : 0.002;
    s_e[0] = (imu_event_t){ .type = IMU_EV_GYRO, .v = { (float)(w[0] + 0.003*grand()), (float)(w[1] + 0.003*grand()), (float)(w[2] + 0.003*grand()) } };
    s_e[1] = (imu_event_t){ .type = IMU_EV_ACC, .v = { (float)(d.R[6] + noise*grand()), (float)(d.R[7] + noise*grand()), (float)(d.R[8] + noise*grand()) } };
    s_en = 2u;
    if (d.t >= d.next_fc) {
        d.next_fc += 0.01;
        if (d.fc.on) {                                         /* LIS2MDL of the bench: left-handed, x backward, y left, z up */
            double b[3]; field(&d.fc, b);
            s_e[s_en++] = (imu_event_t){ .type = IMU_EV_MAG, .v = { (float)-b[0], (float)b[1], (float)b[2] } };
        }
    }
    if (d.t >= d.next_gps) {
        d.next_gps += 0.02;
        if (d.gps.on) {                                        /* bottom side of the GPS board: x right, y front, z down (left-handed) */
            double b[3]; field(&d.gps, b);
            const double sens[3] = { -b[1], b[0], -b[2] };
            ext_sample_t x; memset(&x, 0, sizeof x);
            x.kind = EXT_MAG; x.t_ms = now_ms();
            for (int i = 0; i < 3; ++i) x.mag[i] = (int16_t)lround(sens[i] * 10.0 / IIS2MDC_MG_PER_LSB);
            s_q[s_qw++ % 32u] = x;
        }
    }
    memcpy(d.old[d.k++ % 8u], d.R, sizeof d.R);
    turn_by(w);
    d.t += DT;
}
int32_t imu_fifo_level(imu_t *i, uint16_t *n) { (void)i; *n = 2u; return IMU_OK; }
int32_t imu_temperature(imu_t *i, float *c) { (void)i; *c = 25.0f; return IMU_OK; }
size_t imu_fifo_parse(imu_t *i, const uint8_t *raw, uint16_t words, imu_event_t *ev, size_t cap, imu_parse_stats_t *st)
{
    (void)i; (void)raw; (void)words; (void)cap;
    memcpy(ev, s_e, s_en * sizeof *ev);
    st->gyro = 1u; st->acc = 1u;
    return s_en;
}
static uint8_t wait_samples(uint32_t ms, uint32_t *edge) { (void)ms; one_step(); *edge = cycles(); return 1u; }
static int32_t fifo_read(uint8_t *raw, uint16_t n) { (void)raw; (void)n; return 0; }
static int32_t imu_restart(void) { return IMU_OK; }
static uint32_t s_starts;                                      /* static calibrations finished */
static void on_init(const est_t *e) { (void)e; s_starts++; }
static void feed(void) { }
int32_t lsm6dsv16x_xl_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r) { (void)c; (void)r; return 0; }
int32_t lsm6dsv16x_gy_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r) { (void)c; (void)r; return 0; }

/* flight core */
static struct { uint8_t level; int32_t arg; } s_ev[32];
static unsigned s_nev;
void fc_service(uint32_t now, uint8_t run, const fc_vert_t *v) { (void)now; (void)run; (void)v; }
void fc_setpoint(fc_setpoint_t *o) { memset(o, 0, sizeof *o); o->armed = d.armed; }
void fc_snapshot(fc_state_t *o) { memset(o, 0, sizeof *o); }
uint8_t fc_motors(fc_motors_t *m) { (void)m; return 0u; }
uint8_t fc_vector_hold(void) { return 0u; }
uint8_t fc_mag_hold(void) { return (uint8_t)(d.armed && d.indoor); }
void fc_imu_lost(void) { }
void fc_raise_event(uint8_t level, uint16_t code, int32_t arg)
{
    if (code == PV2_E_COMPASS && s_nev < 32u) { s_ev[s_nev].level = level; s_ev[s_nev].arg = arg; s_nev++; }
}
void batt_read(batt_state_t *b) { (void)b; }

/* ================================================================ driving it */
static void power_on(uint8_t no_fc)
{
    static imu_t imu;
    static const floop_board_t board = { .now_ms = now_ms, .cycles = cycles, .wait_samples = wait_samples, .fifo_read = fifo_read,
                                         .imu_restart = imu_restart, .wdg_feed = feed, .on_init = on_init };
    static const float fc_map[9] = { -1.0f, 0.0f, 0.0f,   0.0f, 1.0f, 0.0f,   0.0f, 0.0f, 1.0f };
    est_config_t ec;
    app_est_config(&ec);
    ec.gyro_per_step = 1u;
    ec.no_mag = no_fc;
    memcpy(ec.mag_map, fc_map, sizeof fc_map);
    imu.odr_hz = 960.0f; imu.g_per_lsb = 0.488e-3f;
    const floop_cfg_t cfg = { .imu = &imu, .est = &ec, .step_hz = 960u, .watermark_words = 2u, .cycles_hz = 64000000u, .service_ms = 4u };
    floop_init(&board, &cfg);
    floop_start();
}

static void calibrated(uint8_t mask)
{
    static const float zero[3];
    cal_set_t c;
    cal_set_defaults(&c, zero);
    c.compass_done = mask;
    (void)fsh_apply_post(PV2_CAL_COMPASS, &c);
}

/* on the ground, turned by yaw, both compasses there and calibrated */
static void set_up(double yaw_deg)
{
    memset(&d, 0, sizeof d);
    s_qw = s_qr = 0u; s_nev = 0u; s_starts = 0u;
    const double c = cos(yaw_deg * D2R), s = sin(yaw_deg * D2R);
    const double R[9] = { c, -s, 0, s, c, 0, 0, 0, 1 };
    memcpy(d.R, R, sizeof R);
    for (int i = 0; i < 8; ++i) memcpy(d.old[i], R, sizeof R);
    d.fc.on = d.gps.on = 1u; d.fc.gain = d.gps.gain = 1.0;
    params_defaults();
    fsh_reset();
    calibrated(CAL_COMPASS_FC | CAL_COMPASS_GPS);
}

static void primary(float v) { uint8_t why; CHECK(params_set(60u, v, &why) == PV2_ACK_OK, "compassPrimary"); }
static fsh_est_t pub(void) { static fsh_est_t e; fsh_est_read(&e); return e; }

/* heading of the estimate - true one, deg to the left */
static double heading_error(void)
{
    const float *R = floop_est()->f.R;
    double a = 0, b = 0;
    for (int k = 0; k < 3; ++k) { a += (double)R[3+k]*d.R[k] - (double)R[k]*d.R[3+k]; b += (double)R[k]*d.R[k] + (double)R[3+k]*d.R[3+k]; }
    return atan2(a, b) / D2R;
}

/* returns the largest heading error while it runs */
static double run(double s)
{
    double worst = 0.0;
    for (const double end = d.t + s; d.t < end; ) {
        floop_step();
        if (floop_est()->running && fabs(heading_error()) > worst) worst = fabs(heading_error());
    }
    return worst;
}

static void take_off(void) { d.armed = 1u; run(1.0); d.fly = 1u; }
static void land(void)
{
    d.fly = 0u;                                                /* level again */
    const double yaw = atan2(d.R[3], d.R[0]), c = cos(yaw), s = sin(yaw);
    const double R[9] = { c, -s, 0, s, c, 0, 0, 0, 1 };
    memcpy(d.R, R, sizeof R);
    run(1.0);
    d.armed = 0u;
}

/* ================================================================ choice on the ground */
static void test_choice(void)
{
    set_up(40.0);
    d.fc.turn = 8.0 * D2R;                                     /* the FC compass reads 8 deg more to the left */
    power_on(0);
    run(6.0);
    fsh_est_t e = pub();
    CHECK(e.mag_src == CSEL_GPS && e.running && !e.mag_lost && s_nev == 0u, "GPS first, src %u running %u", e.mag_src, e.running);
    CHECK(fabs(heading_error()) < 0.5, "heading of the GPS compass, axes included: %.2f", heading_error());
    CHECK(e.mag_compared && !e.mag_differ && fabsf(e.mag_diff_deg - 8.0f) < 0.6f, "difference %.2f", (double)e.mag_diff_deg);
    CHECK(e.mag_interf_pct < 3.0f, "field as at the start: %.1f %%", (double)e.mag_interf_pct);
    CHECK(s_starts <= 2u, "%u starts", (unsigned)s_starts);

    primary(0.0f);                       /* the user takes the other one */
    run(5.0);
    e = pub();
    CHECK(e.mag_src == CSEL_FC && e.running && fabs(heading_error() - 8.0) < 0.6, "FC first: src %u, heading %.2f", e.mag_src, heading_error());
    d.fc.on = 0u; run(5.0); e = pub();
    CHECK(e.mag_src == CSEL_GPS && e.running && fabs(heading_error()) < 0.5 && s_nev == 0u, "the FC one stops on the ground: src %u, %.2f", e.mag_src, heading_error());
    d.fc.on = 1u; run(0.9); CHECK(pub().mag_src == CSEL_GPS, "not at once");
    run(5.0); CHECK(pub().mag_src == CSEL_FC, "back when it is steady");

    set_up(-120.0);                                            /* calibrated before not calibrated */
    fsh_reset(); calibrated(CAL_COMPASS_FC);
    power_on(0); run(5.0);
    CHECK(pub().mag_src == CSEL_FC && s_starts == 1u, "GPS compass without calibration: src %u, %u starts", pub().mag_src, (unsigned)s_starts);
    calibrated(CAL_COMPASS_FC | CAL_COMPASS_GPS); run(4.0);
    CHECK(pub().mag_src == CSEL_GPS && fabs(heading_error()) < 0.5, "and once it is calibrated: src %u, %.2f", pub().mag_src, heading_error());

    set_up(0.0);
    fsh_reset(); calibrated(0u);
    power_on(0); run(5.0);
    CHECK(pub().mag_src == CSEL_GPS, "none calibrated: the preferred one");

    set_up(10.0);                                              /* no GPS board */
    d.gps.on = 0u;
    power_on(0); run(4.0);
    e = pub();
    CHECK(e.mag_src == CSEL_FC && e.running && !e.mag_compared && !e.mag_lost && s_starts == 1u, "FC alone: src %u, %u starts", e.mag_src, (unsigned)s_starts);
    d.fc.on = 0u; run(2.0); e = pub();
    CHECK(e.mag_lost && e.mag_src == CSEL_FC && e.running, "said when it stops, lost %u", e.mag_lost);

    set_up(75.0);                                              /* the FC compass is broken: starts with the other one */
    d.fc.on = 0u;
    power_on(0); run(5.0);
    CHECK(pub().mag_src == CSEL_GPS && pub().running && fabs(heading_error()) < 0.5, "FC compass dead: src %u, %.2f", pub().mag_src, heading_error());
}

/* the correction of each compass goes to its own samples, in the estimator and in the comparison */
static void test_calibrated(void)
{
    static const float zero[3];
    cal_set_t c;
    for (int fc_first = 0; fc_first < 2; ++fc_first) {
        set_up(65.0);
        d.fc.iron[0] = 14.0; d.fc.iron[1] = 9.0; d.gps.iron[0] = -11.0; d.gps.iron[1] = 16.0; d.gps.iron[2] = 5.0;
        cal_set_defaults(&c, zero);
        c.compass_done = CAL_COMPASS_FC | CAL_COMPASS_GPS;
        for (int i = 0; i < 3; ++i) { c.compass.hi[i] = (float)d.fc.iron[i]; c.compass_gps.hi[i] = (float)d.gps.iron[i]; }
        (void)fsh_apply_post(PV2_CAL_COMPASS, &c);
        if (fc_first) primary(0.0f);
        power_on(0); run(6.0);
        CHECK(pub().mag_src == (fc_first ? CSEL_FC : CSEL_GPS) && fabs(heading_error()) < 0.6, "src %u, heading %.2f", pub().mag_src, heading_error());
        CHECK(pub().mag_compared && fabsf(pub().mag_diff_deg) < 1.0f && !pub().mag_differ, "the two agree: %.2f", (double)pub().mag_diff_deg);
    }
}

static void test_board_without_compass(void)
{
    set_up(50.0);
    d.gps.on = 0u; d.fc.on = 0u;
    power_on(1); run(4.0);
    CHECK(pub().mag_src == CSEL_NONE && pub().running && !pub().mag_lost && fabs(heading_error() + 50.0) < 1.0, "zero where it points: %.2f", heading_error());
    d.gps.on = 1u; run(5.0);
    CHECK(pub().mag_src == CSEL_GPS && fabs(heading_error()) < 0.5, "GPS board plugged in: src %u, %.2f", pub().mag_src, heading_error());
    d.gps.on = 0u; run(5.0);
    CHECK(pub().mag_src == CSEL_NONE && pub().running && s_starts == 3u && s_nev == 0u, "unplugged: src %u, %u starts", pub().mag_src, (unsigned)s_starts);
}

/* a calibration takes samples: no restart of the estimator that gives them */
static void test_calibration_running(void)
{
    set_up(0.0);
    power_on(0); run(5.0);
    g_fsh_cal_want = 1u;
    d.gps.on = 0u; run(3.0);
    CHECK(pub().mag_src == CSEL_GPS && pub().mag_lost, "no change during a calibration");
    cal_sample_t c;
    unsigned fc = 0u, gps = 0u;
    d.gps.on = 1u; d.fc.turn = 90.0 * D2R; run(0.1);
    while (fsh_cal_pop(&c)) { }
    for (int k = 0; k < 50; ++k) {
        run(0.02);
        while (fsh_cal_pop(&c)) {
            if (c.mag_new) { fc++; CHECK(fabsf(c.mag[1] + 25.4f) < 2.0f && fabsf(c.mag[2] + 40.7f) < 2.0f, "FC sample %.1f %.1f", (double)c.mag[1], (double)c.mag[2]); }
            if (c.mag_gps_new) { gps++; CHECK(fabsf(c.mag_gps[0] - 25.4f) < 2.0f && fabsf(c.mag_gps[2] + 40.7f) < 2.0f, "GPS sample %.1f %.1f", (double)c.mag_gps[0], (double)c.mag_gps[2]); }
        }
    }
    CHECK(fc > 35u && fc < 52u && gps > 35u && gps < 52u, "samples of both in 1 s: %u, %u", fc, gps);
    d.gps.on = 0u; run(0.1);
    while (fsh_cal_pop(&c)) { }
    run(0.5);
    for (gps = 0u; fsh_cal_pop(&c); ) gps += c.mag_gps_new;
    CHECK(gps == 0u, "an old sample is not given again, %u", gps);
    g_fsh_cal_want = 0u;
}

/* ================================================================ in flight */
static void test_fallback(void)
{
    set_up(30.0);
    d.fc.turn = 8.0 * D2R; d.fc.gain = 0.9;
    power_on(0); run(6.0);
    const uint32_t starts = s_starts;
    take_off(); run(10.0);
    CHECK(pub().mag_src == CSEL_GPS && s_nev == 0u, "nothing to say in a normal flight");
    d.gps.on = 0u;
    double w = run(30.0);
    fsh_est_t e = pub();
    CHECK(e.mag_src == CSEL_FC && s_nev == 1u && s_ev[0].arg == PV2_COMPASS_OTHER && s_ev[0].level == PV2_EV_WARN, "the other one: src %u, %u events", e.mag_src, s_nev);
    CHECK(w < 2.0, "no jump of the heading, 8 deg between the two: worst %.2f", w);
    CHECK(e.mag_interf_pct < 5.0f, "field strength brought to the one of the start: %.1f %%", (double)e.mag_interf_pct);
    d.gps.on = 1u; run(5.0);
    CHECK(pub().mag_src == CSEL_FC && s_nev == 1u, "no change back in flight");
    d.fc.on = 0u; w = run(20.0);
    CHECK(pub().mag_src == CSEL_NONE && pub().mag_lost && s_nev == 2u && s_ev[1].arg == PV2_COMPASS_NONE && w < 6.0, "both lost: gyro, src %u, worst %.2f", pub().mag_src, w);
    d.fc.on = 1u; w = run(10.0);
    CHECK(pub().mag_src == CSEL_FC && s_nev == 3u && s_ev[2].arg == PV2_COMPASS_BACK && w < 6.0, "back to the one it had, still turned: src %u, worst %.2f", pub().mag_src, w);
    CHECK(s_starts == starts && floop_est()->running, "never a restart in flight");
    land(); run(5.0);
    CHECK(pub().mag_src == CSEL_GPS && s_starts == starts + 1u && fabs(heading_error()) < 0.5, "after the landing the preferred one: src %u, %.2f", pub().mag_src, heading_error());

    /* the other way round */
    set_up(-60.0);
    d.gps.turn = -9.0 * D2R; d.gps.gain = 1.1;
    primary(0.0f);
    power_on(0); run(6.0); take_off(); run(5.0);
    d.fc.on = 0u; w = run(20.0);
    CHECK(pub().mag_src == CSEL_GPS && w < 2.0 && pub().mag_interf_pct < 5.0f, "FC first, GPS as fallback: src %u, worst %.2f, %.1f %%", pub().mag_src, w, (double)pub().mag_interf_pct);
    land(); run(5.0);
    CHECK(pub().mag_src == CSEL_GPS && fabs(heading_error() + 9.0) < 0.6, "on the ground it starts again, not turned: %.2f", heading_error());
}

/* a minute on the gyro: the filter gives 1 sigma of about 6 deg */
static void lost_with(const char *what, double limit)
{
    d.gps.on = 0u;
    const double w = run(60.0);
    CHECK(pub().mag_src == CSEL_NONE && s_nev == 1u && s_ev[0].arg == PV2_COMPASS_NONE && s_ev[0].level == PV2_EV_ERROR, "%s: src %u, %u events", what, pub().mag_src, s_nev);
    CHECK(w < limit, "%s: gyro for a minute, worst %.2f", what, w);
    d.gps.on = 1u; run(0.8);
    CHECK(pub().mag_src == CSEL_NONE, "%s: not at once", what);
    run(4.0);
    CHECK(pub().mag_src == CSEL_GPS && s_nev == 2u && s_ev[1].arg == PV2_COMPASS_BACK && s_ev[1].level == PV2_EV_INFO && fabs(heading_error()) < 1.0,
          "%s: back, %.2f", what, heading_error());
}

/* the FC compass cannot be trusted: none is better */
static void test_no_fallback(void)
{
    set_up(20.0);                                              /* currents of the ESC */
    power_on(0); run(6.0); take_off(); run(3.0);
    CHECK(!pub().mag_differ, "agree before");
    d.fc.iron[0] = 15.0; d.fc.iron[1] = -20.0; run(5.0);
    CHECK(pub().mag_differ && s_nev == 0u && fabs(heading_error()) < 1.0, "seen, and no effect on the heading: %.2f", heading_error());
    lost_with("disturbed", 10.0);

    set_up(20.0);                                              /* same direction, wrong strength */
    d.fc.gain = 1.4;
    power_on(0); run(6.0); CHECK(pub().mag_differ, "wrong strength");
    d.gps.on = 0u; run(2.0); CHECK(!pub().mag_differ && !pub().mag_compared, "one alone: nothing to compare");
    d.gps.on = 1u; run(4.0); CHECK(pub().mag_differ && pub().mag_src == CSEL_GPS, "both again");
    take_off(); run(2.0);
    lost_with("strength", 10.0);

    set_up(20.0);                                              /* not calibrated */
    fsh_reset(); calibrated(CAL_COMPASS_GPS);
    power_on(0); run(6.0); CHECK(!pub().mag_differ, "agree, by chance");
    take_off(); run(2.0);
    lost_with("not calibrated", 10.0);
}

/* indoors the heading comes from the gyro anyway */
static void test_indoors(void)
{
    set_up(0.0);
    power_on(0); run(6.0);
    d.indoor = 1u; take_off(); d.gps.on = 0u; run(5.0);
    CHECK(s_nev == 0u && pub().mag_src == CSEL_GPS, "no change and nothing to say, %u", s_nev);
    d.indoor = 0u; run(2.0);
    CHECK(s_nev == 1u && pub().mag_src == CSEL_FC, "until it goes outdoors: %u, src %u", s_nev, pub().mag_src);
}

/* ================================================================ the module alone */
static void test_module(void)
{
    static const float I[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    static const cal_compass_t none = { { 0, 0, 0 }, { 1, 1, 1 } };
    const float north[3] = { 25, 0, -40 }, zero[3] = { 0, 0, 0 }, nan3[3] = { NAN, 0, 0 };
    const float a10[3] = { 25.0f * cosf(0.1745f), 25.0f * sinf(0.1745f), -40 };          /* 10 deg to the left */
    const float a14[3] = { 25.0f * cosf(0.2443f), 25.0f * sinf(0.2443f), -40 }, a16[3] = { 25.0f * cosf(0.2793f), 25.0f * sinf(0.2793f), -40 };
    const float pole[3] = { 0, 3, -47 };
    float deg;
    csel_t c;
    csel_init(&c, I, I, 0);
    csel_set_cal(&c, CSEL_FC, &none, 1); csel_set_cal(&c, CSEL_GPS, &none, 1);
    for (uint32_t t = 0; t < 3000u; t += 20u) { csel_sample(&c, CSEL_FC, north, t); csel_sample(&c, CSEL_GPS, zero, t); csel_sample(&c, CSEL_GPS, nan3, t); (void)csel_step(&c, 1, 0, t); }
    CHECK(c.src == CSEL_FC && !csel_measures(&c, CSEL_GPS, 2980u), "a sensor that answers zeros is not one");
#define FEED(g, n, spin) do { for (int k = 0; k < (n); ++k, t += 20u) { csel_sample(&c, CSEL_FC, north, t); csel_sample(&c, CSEL_GPS, g, t); csel_compare(&c, spin, t); } } while (0)
    uint32_t t = 5000u;
    FEED(a10, 99, 0.0f);
    CHECK(!csel_diff_deg(&c, &deg) && deg == 0.0f && !csel_differ(&c), "not compared before 2 s");
    FEED(a10, 1, 0.0f);
    CHECK(csel_diff_deg(&c, &deg) && fabsf(deg - 10.0f) < 0.1f && !csel_differ(&c), "10 deg agree: %.2f", (double)deg);
    FEED(a14, 500, 0.0f); CHECK(!csel_differ(&c), "14 deg after an agreement: still");
    FEED(a16, 500, 0.0f); CHECK(csel_differ(&c), "16 deg: no more");
    FEED(a14, 500, 0.0f); CHECK(csel_differ(&c), "14 deg: not again");
    FEED(a10, 500, 0.0f); CHECK(!csel_differ(&c), "10 deg: again");
    FEED(a16, 500, 1.2f); CHECK(!csel_differ(&c), "not compared while it spins");
    FEED(pole, 500, 0.0f); CHECK(!csel_differ(&c), "nor with a field that has no direction");
    for (int k = 0; k < 500; ++k, t += 20u) { csel_sample(&c, CSEL_GPS, a16, t); csel_compare(&c, 0.0f, t); }
    CHECK(!csel_differ(&c), "nor with an old sample of the other one");
    csel_set_cal(&c, CSEL_GPS, &none, 1); CHECK(!csel_diff_deg(&c, &deg), "a calibration starts the comparison again");
    const float strong[3] = { 25 * 1.3f, 0, -40 * 1.3f }, weak[3] = { 25 / 1.3f, 0, -40 / 1.3f }, near[3] = { 25 * 1.2f, 0, -40 * 1.2f };
    FEED(near, 100, 0.0f); CHECK(csel_diff_deg(&c, &deg) && !csel_differ(&c), "20 %% stronger: agree");
    FEED(strong, 500, 0.0f); CHECK(csel_differ(&c), "30 %% stronger");
    FEED(north, 500, 0.0f); CHECK(!csel_differ(&c), "again");
    FEED(weak, 500, 0.0f); CHECK(csel_differ(&c), "30 %% weaker");
#undef FEED
    /* the loop stops for a while (the IMU starts again): no change for that */
    csel_init(&c, I, I, 0);
    csel_set_cal(&c, CSEL_FC, &none, 1); csel_set_cal(&c, CSEL_GPS, &none, 1);
    for (t = 0; t < 3000u; t += 20u) { csel_sample(&c, CSEL_FC, north, t); csel_sample(&c, CSEL_GPS, north, t); }
    t += 600u; csel_sample(&c, CSEL_FC, north, t);
    csel_sample(&c, CSEL_GPS, north, t); c.d[CSEL_GPS].since = 0u;         /* as if this one had never stopped */
    CHECK(csel_step(&c, 0, 0, t) == CSEL_KEEP && c.src == CSEL_FC, "still the FC one");
    /* the clock wraps */
    csel_init(&c, I, I, 0);
    csel_set_cal(&c, CSEL_FC, &none, 1); csel_set_cal(&c, CSEL_GPS, &none, 1);
    unsigned restarts = 0u;
    for (uint32_t k = 0; k < 400u; ++k) { const uint32_t w = 0xFFFFF000u + 20u * k; csel_sample(&c, CSEL_GPS, north, w); restarts += csel_step(&c, 1, 0, w) == CSEL_RESTART; }
    CHECK(c.src == CSEL_GPS && restarts == 1u, "one change across the wrap of the clock, %u", restarts);
}

/* ================================================================ calibration of both */
static cal_set_t s_active;
static uint8_t s_applied;
static void applied(uint8_t t, const cal_set_t *c) { (void)c; s_applied = t; }

static double s_noise[2] = { 0.2, 0.2 };                      /* uT */
static const float k_hi[2][3] = { { 12, -9, 5 }, { -7, 4, 11 } }, k_sc[2][3] = { { 1.05f, 0.97f, 0.98f }, { 0.96f, 1.06f, 0.99f } };

/* the field in one direction for each of three rings; which: bit 0 FC, bit 1 GPS */
static void rotate_drone(uint32_t *t, uint8_t which, int from, int to)
{
    for (int k = from; k < to && cal_wants_samples(); ++k, *t += 20u) {
        const double a = k * 0.05;
        const double u[3][3] = { { cos(a), sin(a), 0.1 }, { cos(a), 0.1, sin(a) }, { 0.1, cos(a), sin(a) } };
        const double *v = u[k % 3];
        cal_sample_t s; memset(&s, 0, sizeof s);
        s.running = 1u; s.mag_new = which & 1u; s.mag_gps_new = (which >> 1) & 1u;
        for (int i = 0; i < 3; ++i) {
            s.mag[i]     = (float)(48.0 * v[i] / k_sc[0][i] + k_hi[0][i] + s_noise[0] * grand());
            s.mag_gps[i] = (float)(47.0 * v[i] / k_sc[1][i] + k_hi[1][i] + s_noise[1] * grand());
        }
        cal_feed(&s, *t);
    }
}

static pv2_cal_compass_t cal_msg(pv2_calib_hdr_t *h)
{
    uint8_t f[64]; pv2_cal_compass_t c;
    CHECK(cal_frame(f, sizeof f) == 6u + sizeof *h + sizeof c, "CALIB frame");
    memcpy(h, f + 4, sizeof *h); memcpy(&c, f + 4 + sizeof *h, sizeof c);
    return c;
}

static int right(const cal_compass_t *c, int k)
{
    const float m = (k_sc[k][0] + k_sc[k][1] + k_sc[k][2]) / 3.0f;
    for (int i = 0; i < 3; ++i) if (fabsf(c->hi[i] - k_hi[k][i]) > 0.5f || fabsf(c->scale[i] * m - k_sc[k][i]) > 0.02f) return 0;
    return 1;
}
static int untouched(const cal_compass_t *c) { return c->hi[0] == 0.0f && c->scale[0] == 1.0f && c->scale[1] == 1.0f; }

static uint8_t cal_begin(uint16_t sensors, uint8_t option, uint8_t *why)
{
    static const float zero[3];
    const cal_config_t cc = { .sensors = sensors, .apply = applied };
    cal_set_defaults(&s_active, zero);
    s_applied = 0u;
    cal_init(&cc, &s_active);
    return cal_start(PV2_CAL_COMPASS, option, 0, 0, why);
}

static void test_calibration(void)
{
    const uint16_t both = PV2_S_IMU | PV2_S_MAG_FC | PV2_S_MAG_GPS;
    static const struct { uint16_t sensors; uint8_t option, sel; } t[] = {
        { PV2_S_IMU | PV2_S_MAG_FC | PV2_S_MAG_GPS, 0, 3 }, { PV2_S_IMU | PV2_S_MAG_FC | PV2_S_MAG_GPS, 1, 1 },
        { PV2_S_IMU | PV2_S_MAG_FC | PV2_S_MAG_GPS, 2, 2 }, { PV2_S_IMU | PV2_S_MAG_FC, 0, 1 }, { PV2_S_IMU | PV2_S_MAG_FC, 2, 0 },
        { PV2_S_IMU | PV2_S_MAG_GPS, 0, 2 }, { PV2_S_IMU | PV2_S_MAG_GPS, 1, 0 }, { PV2_S_IMU, 0, 0 }, { PV2_S_IMU | PV2_S_MAG_FC, 3, 0 },
    };
    uint8_t why;
    pv2_calib_hdr_t h;
    for (unsigned k = 0; k < sizeof t / sizeof t[0]; ++k) {
        const uint8_t a = cal_begin(t[k].sensors, t[k].option, &why);
        if (!t[k].sel) { CHECK(a == PV2_ACK_REJECTED && why == PV2_R_SENSOR_MISSING, "case %u: %u %u", k, a, why); continue; }
        CHECK(a == PV2_ACK_OK, "case %u: %u", k, a);
        uint32_t ms = 0u;
        rotate_drone(&ms, 3u, 0, 2000);
        const pv2_cal_compass_t c = cal_msg(&h);
        CHECK(h.state == PV2_CS_DONE && h.progress == 100u && s_applied == PV2_CAL_COMPASS, "case %u: state %u", k, h.state);
        CHECK(s_active.compass_done == t[k].sel, "case %u: done %u", k, s_active.compass_done);
        CHECK((t[k].sel & 1u) ? right(&s_active.compass, 0) : untouched(&s_active.compass), "case %u: FC %.2f %.3f", k, (double)s_active.compass.hi[0], (double)s_active.compass.scale[0]);
        CHECK((t[k].sel & 2u) ? right(&s_active.compass_gps, 1) : untouched(&s_active.compass_gps), "case %u: GPS %.2f %.3f", k, (double)s_active.compass_gps.hi[0], (double)s_active.compass_gps.scale[0]);
        CHECK((c.quality_fc != 0xFFu) == (t[k].sel & 1u) && (c.quality_gps != 0xFFu) == ((t[k].sel >> 1) & 1u) && (c.interf_gps != 0xFFu) == ((t[k].sel >> 1) & 1u),
              "case %u: quality %u %u, %u", k, c.quality_fc, c.quality_gps, c.interf_gps);
        CHECK(h.quality >= 90u && (!(t[k].sel & 1u) || h.quality <= c.quality_fc) && (!(t[k].sel & 2u) || h.quality <= c.quality_gps), "case %u: the worse of the two, %u", k, h.quality);
    }
    for (int noisy = 0; noisy < 2; ++noisy) {
        s_noise[noisy] = 1.0;
        CHECK(cal_begin(both, 0, &why) == PV2_ACK_OK, "start");
        uint32_t ms = 0u;
        rotate_drone(&ms, 3u, 0, 2000);
        const pv2_cal_compass_t c = cal_msg(&h);
        const uint8_t bad = noisy ? c.quality_gps : c.quality_fc, good = noisy ? c.quality_fc : c.quality_gps;
        CHECK(h.state == PV2_CS_DONE && bad + 10 < good && h.quality == bad, "the worse of the two: %u, not %u: %u", bad, good, h.quality);
        s_noise[noisy] = 0.2;
    }
    /* a sector counts when both have seen it, and it ends when both are complete */
    CHECK(cal_begin(both, 0, &why) == PV2_ACK_OK, "start");
    uint32_t ms = 0u;
    rotate_drone(&ms, 1u, 0, 2000);
    pv2_cal_compass_t c = cal_msg(&h);
    CHECK(h.state == PV2_CS_RUNNING && h.progress == 0u && c.coverage[0] == 0u && c.coverage[4] == 0u, "the GPS one has seen nothing: %u %%", h.progress);
    rotate_drone(&ms, 2u, 0, 100);
    c = cal_msg(&h);
    CHECK(h.state == PV2_CS_RUNNING && h.progress > 10u && h.progress < 100u && !(c.coverage[4] & 0xF0u), "partly: %u %%", h.progress);
    rotate_drone(&ms, 2u, 100, 2000);
    (void)cal_msg(&h);
    CHECK(h.state == PV2_CS_DONE && right(&s_active.compass, 0) && right(&s_active.compass_gps, 1), "both");
    CHECK(cal_begin(both, 0, &why) == PV2_ACK_OK, "start");
    rotate_drone(&ms, 2u, 0, 2000);
    CHECK(cal_msg(&h).coverage[0] == 0u && h.state == PV2_CS_RUNNING, "and the other way round");
    rotate_drone(&ms, 1u, 0, 2000);
    CHECK(cal_msg(&h).coverage[0] == 0xFFu && h.state == PV2_CS_DONE, "both");
    CHECK(cal_abort(&why) == PV2_ACK_OK && s_active.compass_done == 0u && untouched(&s_active.compass_gps) && untouched(&s_active.compass), "discarded: as before");
}

int main(void)
{
    test_module();
    test_calibration();
    test_choice();
    test_calibrated();
    test_board_without_compass();
    test_calibration_running();
    test_fallback();
    test_no_fallback();
    test_indoors();
    printf("compass: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
