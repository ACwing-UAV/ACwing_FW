/**
 * @file  test_imu.c
 * @brief The code of the H7 that is not hardware, on a simulated IMU: SPI framing -> driver of App/ -> flight loop ->
 *        attitude, with the faults of a cable and of a sensor; and the flight core that must not arm.
 */
#include "imu_app.h"
#include "test_frame.h"
#include "imu_model.h"
#include "app_link.h"
#include "drone_tlm.h"
#include "usb_link.h"
#include "telemetry.h"
#include "tlm_ble.h"
#include "ext_sens.h"
#include "no_arm.h"
#include "app_config.h"
#include "board_pins.h"
#include "calib_mgr.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "params.h"
#include "proto_v2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ================================================================ board */
static uint32_t s_feeds, s_resets, s_seen, s_lost, s_back;
static double   s_fed_us, s_gap_us;            /* longest time without a report to the watchdog */

/* no expansion board, as on the H7 today */
uint16_t ext_sensors(void) { return 0u; }
int      ext_take(ext_sample_t *s) { (void)s; return 0; }
int      ext_gnss_read(ext_gnss_t *g) { (void)g; return 0; }

static uint32_t now_ms(void) { return (uint32_t)(g_m.us / 1000.0); }
static uint32_t cycles(void) { return (uint32_t)(uint64_t)(g_m.us * 400.0); }
static uint32_t idle_cycles(void) { return (uint32_t)(uint64_t)(g_m.us * 300.0); }      /* load 25 % */
static void feed(void)
{
    s_feeds++;
    if (g_m.us - s_fed_us > s_gap_us) s_gap_us = g_m.us - s_fed_us;
    s_fed_us = g_m.us;
}
static void delay_ms(uint32_t ms)
{
    for (; ms > 50u; ms -= 50u) { feed(); imu_model_run(50000.0); }
    feed();
    imu_model_run(ms * 1000.0);
}
/* inside a recovery the loop feeds the watchdog, not the delay: this one only passes the time */
static uint8_t s_in_loop;
static void delay_any(uint32_t ms) { if (s_in_loop) imu_model_run(ms * 1000.0); else delay_ms(ms); }
static void bus_reset(void) { s_resets++; }

static uint8_t wait_samples(uint32_t ms, uint32_t *edge)
{
    const double end = g_m.us + ms * 1000.0;
    while (g_m.edges == s_seen && g_m.us < end) imu_model_run(5.0);
    const uint8_t came = (uint8_t)(g_m.edges != s_seen);
    s_seen = g_m.edges;
    *edge = (uint32_t)(uint64_t)(g_m.edge_us * 400.0);
    return came;
}

/* barometer and compass of the board, 50 Hz: values given by the test, in the axes of the sensors */
static struct { uint8_t on; float mag_ut[3], pa; uint32_t next_ms; } s_x;
static size_t more_events(imu_event_t *ev, size_t cap)
{
    if (!s_x.on || now_ms() < s_x.next_ms) return 0u;
    s_x.next_ms = now_ms() + 20u;
    CHECK(cap >= 2u, "room for two");
    ev[0] = (imu_event_t){ .type = IMU_EV_BARO, .v = { s_x.pa, 25.0f, 0.0f } };
    ev[1] = (imu_event_t){ .type = IMU_EV_MAG, .v = { s_x.mag_ut[0], s_x.mag_ut[1], s_x.mag_ut[2] } };
    return 2u;
}

static const float s_along[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };      /* sensors along the body axes, as on the bench */
static const float *s_imu_map = s_along, *s_mag_map = s_along;
static uint8_t s_no_mag = 1u;
static void set_up(void)
{
    const imu_app_board_t b = { imu_model_xfer, bus_reset, delay_any, now_ms, cycles, idle_cycles, wait_samples, feed, 400000000u, drone_tlm_state, drone_tlm_init_frame,
                                more_events, NULL, s_imu_map, s_mag_map, NULL, NULL, NULL, NULL };
    memset(&s_x, 0, sizeof s_x);
    static const float none[3];
    cal_set_t c;
    memset(&g_m, 0, sizeof g_m);
    g_m.odr_hz = IMU_ODR * 0.985;
    g_m.acc_g[2] = 1.0f;
    s_feeds = s_resets = s_seen = s_lost = s_back = 0u;
    s_fed_us = s_gap_us = 0.0;
    s_in_loop = 0u;
    imu_model_power_on();
    imu_model_run(50000.0);
    params_defaults();
    fsh_reset();
    cal_set_defaults(&c, none);
    (void)fsh_apply_post(PV2_CAL_GYRO, &c);
    (void)fsh_apply_post(PV2_CAL_ACCEL, &c);
    no_arm_init(NULL, NULL);
    imu_app_init(&b);
}

static void loop_begin(void)
{
    CHECK(imu_app_start() == IMU_LINK_OK, "start");
    CHECK((imu_model_ctrl8() >> 5) == (IMU_ODR == 1920 ? 5u : 4u), "accelerometer LPF2: 9.6 Hz at every rate");
    imu_app_loop_init(s_no_mag);
    s_in_loop = 1u;
    floop_start();
    s_fed_us = g_m.us; s_gap_us = 0.0;
}

static void loop_for(double s)
{
    const double end = g_m.us + s * 1e6;
    fc_event_t e;
    while (g_m.us < end) {
        floop_step();
        CHECK(no_arm_ok(), "armed");
        while (fc_take_event(&e)) { s_lost += (e.code == PV2_E_IMU_LOST); s_back += (e.code == PV2_E_IMU_RECOVERED); }
    }
}

/* ================================================================ start */
static void test_framing(void)
{
    set_up();
    uint8_t d[4] = { 0 };
    const imu_spi_t spi = { imu_model_xfer };
    CHECK(imu_app_start() == IMU_LINK_OK, "start");
    CHECK(imu_spi_read(&spi, 0x0Fu, d, 1u) == 0 && d[0] == 0x70u, "WHO_AM_I %x", d[0]);
    CHECK(imu_spi_read(&spi, 0x0Fu, d, 0u) != 0 && imu_spi_read(&spi, 0x78u, d, IMU_SPI_MAX + 1u) != 0, "length limits");
    CHECK(g_m.bad_bytes == 0u, "%u commands with the wrong direction", (unsigned)g_m.bad_bytes);
    CHECK(imu_model_reg(LSM6DSV16X_IF_CFG) & 1u, "I2C of the sensor off");
    CHECK(imu_app_id() == 0x70u && s_resets == 1u, "id %x", imu_app_id());
}

static void test_start_faults(void)
{
    static const struct { imu_model_fault_t f; imu_link_t want; uint8_t id; const char *n; } t[] = {
        { M_UNPLUGGED, IMU_LINK_ABSENT, 0xFFu, "nothing connected" }, { M_WRONG_ID, IMU_LINK_ABSENT, 0x6Cu, "another sensor" },
        { M_BUS_ERROR, IMU_LINK_ABSENT, 0x00u, "SPI dead" },          { M_SILENT, IMU_LINK_SILENT, 0x70u, "no samples" },
    };
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; ++i) {
        set_up();
        g_m.fault = t[i].f;
        for (unsigned k = 0; k < 50u; ++k) {                         /* 10 s: the watchdog must stay fed */
            const imu_link_t l = imu_app_start();
            CHECK(l == t[i].want && imu_app_id() == t[i].id, "%s: link %d id %x", t[i].n, l, imu_app_id());
            delay_any(200u);
        }
        CHECK(s_gap_us < 60000.0, "%s: %.0f us without a report", t[i].n, s_gap_us);
        g_m.fault = M_OK;                                            /* connected later */
        CHECK(imu_app_start() == IMU_LINK_OK, "%s: then right", t[i].n);
    }
    set_up();
    g_m.fail_every = 7u;
    CHECK(imu_app_start() == IMU_LINK_ERROR, "a failed write is not a start");
}

/* ================================================================ flight loop */
static void euler(float *roll, float *pitch, float *yaw)
{
    fsh_est_t e;
    fsh_est_read(&e);
    const float *q = e.q, k = 57.29578f;
    *roll = k * atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
    *pitch = k * asinf(2.0f * (q[0]*q[2] - q[3]*q[1]));
    *yaw = k * atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
}

static void tilt(float roll_deg, float pitch_deg)      /* gravity seen by a board at rest, FLU */
{
    const float r = roll_deg / 57.29578f, p = pitch_deg / 57.29578f;
    g_m.acc_g[0] = -sinf(p); g_m.acc_g[1] = sinf(r) * cosf(p); g_m.acc_g[2] = cosf(r) * cosf(p);
}

static void check_attitude(float r, float p, const char *when)
{
    float roll, pitch, yaw;
    fsh_est_t e;
    fsh_est_read(&e);
    euler(&roll, &pitch, &yaw);
    CHECK(e.running && e.imu_ok, "%s: estimator running %u imu %u", when, e.running, e.imu_ok);
    CHECK(fabsf(roll - r) < 0.3f && fabsf(pitch - p) < 0.3f, "%s: roll %.2f pitch %.2f, want %.0f %.0f", when,
          (double)roll, (double)pitch, (double)r, (double)p);
}

static void test_loop(void)
{
    set_up();
    tilt(20.0f, -10.0f);
    loop_begin();
    loop_for(4.0);
    check_attitude(20.0f, -10.0f, "at rest");
    const volatile floop_diag_t *d = floop_diag();
    const uint32_t g0 = d->n_gyro, err0 = d->bus_err, ovr0 = d->fifo_ovr;
    g_m.temp_c = -3.5f;
    loop_for(5.0);
    fsh_est_t e;
    fsh_est_read(&e);
    CHECK(fabs((d->n_gyro - g0) / 5.0 - g_m.odr_hz) < 2.0, "gyro samples %.1f per s", (d->n_gyro - g0) / 5.0);
    CHECK(fabsf(d->odr_hz - (float)g_m.odr_hz) < 1.0f, "rate measured %.1f", (double)d->odr_hz);
    CHECK(fabsf(e.cpu_pct - 25.0f) < 0.1f, "CPU load of all the tasks %.2f", (double)e.cpu_pct);
    CHECK(fabsf(e.loop_hz - 240.0f * 0.985f) < 1.5f, "attitude loop %.1f Hz", (double)e.loop_hz);
    CHECK(fabsf(e.imu_temp_c + 3.5f) < 0.01f, "temperature of the IMU %.2f", (double)e.imu_temp_c);
    CHECK(d->bus_err == err0 && d->fifo_ovr == ovr0 && s_lost == 0u, "no errors");
    CHECK(s_gap_us < 10000.0, "%.0f us without a report", s_gap_us);
}

/* 90 deg/s for 1 s about the vertical: the rate loop step and the units of the whole chain */
static void test_turn(void)
{
    float roll, pitch, y0, y1;
    set_up();
    loop_begin();
    loop_for(4.0);
    euler(&roll, &pitch, &y0);
    CHECK(fabsf(y0) < 0.5f, "the start direction is the zero of the heading, %.2f", (double)y0);
    g_m.gyro_dps[2] = 90.0f;
    loop_for(1.0);
    g_m.gyro_dps[2] = 0.0f;
    loop_for(0.2);
    euler(&roll, &pitch, &y1);
    CHECK(fabsf(y1 - y0 - 90.0f) < 1.5f, "turned by %.2f deg", (double)(y1 - y0));
    CHECK(fabsf(roll) < 0.5f && fabsf(pitch) < 0.5f, "level: %.2f %.2f", (double)roll, (double)pitch);
}

/* ---- the flight board: attitude from the directions in which the parts are soldered. right, front, up: the board seen from
 * above; IMU1 has x right, y front, z up, the compass x right, y rear, z down (data sheets and layout), written here again
 * without the matrices of board_pins.h */
static void pose(double roll, double pitch, double yaw)     /* deg, body FLU over a level NWU ground */
{
    const double r = roll / 57.29578, p = pitch / 57.29578, y = yaw / 57.29578;
    const double fwd[3]  = { cos(y)*cos(p), sin(y)*cos(p), -sin(p) };
    const double left[3] = { cos(y)*sin(p)*sin(r) - sin(y)*cos(r), sin(y)*sin(p)*sin(r) + cos(y)*cos(r), cos(p)*sin(r) };
    const double up[3]   = { cos(y)*sin(p)*cos(r) + sin(y)*sin(r), sin(y)*sin(p)*cos(r) - cos(y)*sin(r), cos(p)*cos(r) };
    const double field[3] = { 22.0, 0.0, -42.0 };           /* uT: north and down */
    double m[3] = { 0, 0, 0 };
    for (int i = 0; i < 3; ++i) { m[0] += fwd[i]*field[i]; m[1] += left[i]*field[i]; m[2] += up[i]*field[i]; }
    g_m.acc_g[0] = (float)left[2]; g_m.acc_g[1] = (float)fwd[2]; g_m.acc_g[2] = (float)-up[2];      /* U5: left, forward, down */
    s_x.mag_ut[0] = (float)-m[1]; s_x.mag_ut[1] = (float)-m[0]; s_x.mag_ut[2] = (float)m[2];     /* U8: right, back, up */
}

static float det(const float m[9])
{
    return m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) + m[2] * (m[3] * m[7] - m[4] * m[6]);
}

/* the bench test of the hardware handover: what each IMU reads (g) with that side of the board up */
static void test_board_matrices(void)
{
    static const float imu[2][9] = { BOARD_IMU_MAP, BOARD_IMU2_MAP }, mag[9] = BOARD_MAG_MAP, gps[9] = APP_GPS_MAG_MAP;
    static const float read[2][3][3] = { { { 0, 0, -1 }, { 0, 1, 0 }, { -1, 0, 0 } }, { { 0, 0, -1 }, { 1, 0, 0 }, { 0, 1, 0 } } };
    static const float body[3][3] = { { 0, 0, 1 }, { 1, 0, 0 }, { 0, -1, 0 } };                /* flat, front up, right side up */
    for (unsigned u = 0; u < 2u; ++u) {
        CHECK(det(imu[u]) == 1.0f, "IMU%u: right-handed", u + 1u);
        for (unsigned p = 0; p < 3u; ++p) for (unsigned i = 0; i < 3u; ++i) {
            const float v = imu[u][3u*i] * read[u][p][0] + imu[u][3u*i + 1u] * read[u][p][1] + imu[u][3u*i + 2u] * read[u][p][2];
            CHECK(v == body[p][i], "IMU%u, position %u, axis %u: %.0f", u + 1u, p, i, (double)v);
        }
    }
    CHECK(det(mag) == -1.0f && det(gps) == -1.0f, "the axes of the compass are left-handed");
}

static void test_flight_board_axes(void)
{
    static const float im[9] = BOARD_IMU_MAP, mm[9] = BOARD_MAG_MAP;
    static const float t[][3] = { { 0, 0, 0 }, { 25, 0, 0 }, { 0, 20, 0 }, { 15, -10, 120 }, { -20, 12, -75 } };
    float roll, pitch, yaw;
    fsh_est_t e;
    s_imu_map = im; s_mag_map = mm; s_no_mag = 0u;
    for (unsigned i = 0; i < sizeof t / sizeof t[0]; ++i) {
        set_up();
        s_x.on = 1u; s_x.pa = 98000.0f;
        pose(t[i][0], t[i][1], t[i][2]);
        loop_begin();
        loop_for(5.0);
        check_attitude(t[i][0], t[i][1], "flight board");
        euler(&roll, &pitch, &yaw);
        CHECK(fabsf(yaw - t[i][2]) < 1.0f, "heading %.2f, want %.0f", (double)yaw, (double)t[i][2]);
        fsh_est_read(&e);
        CHECK(e.sensors == (PV2_S_IMU | PV2_S_MAG_FC | PV2_S_BARO) && e.baro_pa == 98000u, "sensors %x, %u Pa", e.sensors, (unsigned)e.baro_pa);
        CHECK(e.mag_interf_pct < 2.0f, "field not disturbed: %.1f %%", (double)e.mag_interf_pct);
    }
    /* nose up: a turn to the left about the right hand, minus sensor x. Compass still while it turns: gyro only */
    set_up();
    s_x.on = 1u; s_x.pa = 98000.0f;
    pose(0, 0, 0);
    loop_begin();
    loop_for(4.0);
    for (unsigned k = 0; k < 100u; ++k) { g_m.gyro_dps[0] = -30.0f; pose(0, -0.3 * k, 0); loop_for(0.01); }
    g_m.gyro_dps[0] = 0.0f;
    euler(&roll, &pitch, &yaw);
    CHECK(fabsf(pitch + 30.0f) < 1.5f && fabsf(roll) < 1.0f && fabsf(yaw) < 1.5f, "gyro axes: %.2f %.2f %.2f", (double)roll, (double)pitch, (double)yaw);
    /* no start without the compass, on this board; then it starts by itself */
    set_up();
    pose(0, 0, 40);
    loop_begin();
    loop_for(5.0);
    fsh_est_read(&e);
    CHECK(!e.running && e.sensors == PV2_S_IMU, "it must wait for the compass");
    s_x.on = 1u; s_x.pa = 98000.0f;
    loop_for(5.0);
    check_attitude(0.0f, 0.0f, "compass found later");
    /* the barometer stops: the altitude must not stay valid */
    fsh_est_read(&e);
    CHECK(e.alt_valid, "altitude from the barometer");
    s_x.on = 0u;
    loop_for(1.0);
    fsh_est_read(&e);
    CHECK(e.running && !e.alt_valid, "no barometer, no altitude");
    s_imu_map = s_mag_map = s_along; s_no_mag = 1u;
}

/* moving during the static calibration: no start */
static void test_moving_start(void)
{
    fsh_est_t e;
    set_up();
    g_m.gyro_dps[0] = 20.0f;
    loop_begin();
    loop_for(5.0);
    fsh_est_read(&e);
    CHECK(!e.running, "it must wait until the board is still");
    g_m.gyro_dps[0] = 0.0f;
    loop_for(4.0);
    check_attitude(0.0f, 0.0f, "then still");
}

static void test_unplugged(void)
{
    fsh_est_t e;
    set_up();
    tilt(5.0f, 15.0f);
    loop_begin();
    loop_for(4.0);
    g_m.fault = M_UNPLUGGED;
    const uint32_t n0 = g_m.transactions, b0 = floop_diag()->bus_err;
    loop_for(2.0);
    CHECK(floop_diag()->bus_err > b0 && g_m.transactions - n0 < 2000u, "no pause without the sensor: %u transactions",
          (unsigned)(g_m.transactions - n0));
    fsh_est_read(&e);
    CHECK(!e.imu_ok && s_lost == 1u && s_back == 0u && s_resets > 3u, "lost %u, restarts %u", (unsigned)s_lost, (unsigned)s_resets);
    CHECK(s_gap_us < 60000.0, "%.0f us without a report while it tries", s_gap_us);
    g_m.fault = M_OK;
    imu_model_power_on();
    loop_for(4.0);
    CHECK(s_back == 1u, "recovered %u", (unsigned)s_back);
    CHECK(imu_model_reg(LSM6DSV16X_IF_CFG) & 1u, "I2C off again");
    check_attitude(5.0f, 15.0f, "after the recovery");
}

/* the cable touches again between two restarts, with the sensor still configured, and the board has been turned meanwhile */
static void cable_back(double gone_s)
{
    set_up();
    loop_begin();
    loop_for(4.0);
    g_m.fault = M_UNPLUGGED;
    loop_for(gone_s);
    tilt(30.0f, 0.0f);
    g_m.fault = M_OK;
    loop_for(4.0);
    CHECK(s_lost == 1u && s_back == 1u, "lost %u back %u", (unsigned)s_lost, (unsigned)s_back);
    check_attitude(30.0f, 0.0f, "cable back");
}
static void test_cable_back(void) { for (unsigned i = 0; i < 6u; ++i) cable_back(1.0 + 0.05 * i); }   /* a restart every 0.25 s */

/* the sensor loses its supply for a moment: it answers, with empty registers */
static void test_brownout(void)
{
    set_up();
    loop_begin();
    loop_for(4.0);
    imu_model_power_on();
    loop_for(4.0);
    CHECK(s_lost == 1u && s_back == 1u, "lost %u back %u", (unsigned)s_lost, (unsigned)s_back);
    check_attitude(0.0f, 0.0f, "after the brown-out");
}

/* lost for good: the loop stops feeding after 5 s, the board resets, and the start of the new run waits for ever */
static void lost_for_good(imu_model_fault_t fault)
{
    set_up();
    loop_begin();
    loop_for(3.0);
    g_m.fault = fault;
    loop_for(4.5);
    const uint32_t f = s_feeds;
    loop_for(0.2);
    CHECK(s_feeds > f, "still fed after 4.7 s");
    loop_for(1.0);
    const uint32_t f1 = s_feeds;
    loop_for(2.0);
    CHECK(s_feeds == f1, "not fed any more after 5 s, not even by the restart");
}
/* silent: it answers and can be configured, so the delays of the restart run too */
static void test_lost_for_good(void) { lost_for_good(M_UNPLUGGED); lost_for_good(M_SILENT); }

static void test_bus_errors(void)
{
    set_up();
    loop_begin();
    loop_for(3.0);
    const uint32_t err0 = floop_diag()->bus_err;
    g_m.fail_every = 50u;
    loop_for(5.0);
    CHECK(floop_diag()->bus_err - err0 > 20u, "errors counted: %u", (unsigned)(floop_diag()->bus_err - err0));
    CHECK(s_lost == 0u, "single errors do not stop the loop");
    check_attitude(0.0f, 0.0f, "with bus errors");
}

static void test_no_int1(void)
{
    set_up();
    g_m.no_int1 = 1u;
    loop_begin();
    const uint32_t g0 = floop_diag()->n_gyro;
    loop_for(5.0);
    CHECK(fabs((floop_diag()->n_gyro - g0) / 5.0 - g_m.odr_hz) < 5.0, "all samples read without INT1");
    CHECK(s_lost == 0u, "lost %u", (unsigned)s_lost);
    check_attitude(0.0f, 0.0f, "without INT1");
}

/* ================================================================ telemetry */
static uint32_t s_type[4];
static tlm_status_t s_status;                        /* the last one */
static void take_frames(void)                        /* the LO queue gives whole frames, one per call or more */
{
    uint8_t d[2048];
    const uint16_t n = tlm_ble_peek(d, sizeof d);
    tlm_ble_consume(n);
    for (uint32_t i = 0; i + 6u <= n; i += d[i + 3u] + 6u) {
        CHECK(d[i] == TLM_SYNC0 && d[i + 1u] == TLM_SYNC1, "frame limit");
        if (d[i] != TLM_SYNC0) return;
        if (d[i + 2u] < 4u) s_type[d[i + 2u]]++;
        if (d[i + 2u] == TLM_TYPE_STATUS) memcpy(&s_status, &d[i + 4u], sizeof s_status);
    }
}
static void tlm_for(double s)
{
    const double end = g_m.us + s * 1e6;
    while (g_m.us < end) { floop_step(); drone_tlm_step(now_ms(), 0, 0u); take_frames(); }
}
static void test_telemetry(void)
{
    uint8_t f[TLM_FRAME_MAX];
    set_up();
    tlm_ble_reset();
    tlm_ble_set_state(TLM_BLE_STREAMING);
    tlm_ble_open_streams();
    loop_begin();
    tlm_for(4.0);
    memset(s_type, 0, sizeof s_type);
    tlm_for(10.0);
    CHECK(s_type[TLM_TYPE_STATE] > 570u && s_type[TLM_TYPE_STATE] < 620u, "STATE at 60 Hz: %u in 10 s", (unsigned)s_type[TLM_TYPE_STATE]);
    CHECK(s_type[TLM_TYPE_STATUS] >= 98u && s_type[TLM_TYPE_STATUS] <= 102u, "STATUS at 10 Hz: %u", (unsigned)s_type[TLM_TYPE_STATUS]);
    CHECK(s_status.n_gyro > 5000u && s_status.n_mag > 200u, "samples counted, compass included: %u, %u", (unsigned)s_status.n_gyro, (unsigned)s_status.n_mag);
    CHECK(s_type[TLM_TYPE_INIT] >= 9u && s_type[TLM_TYPE_INIT] <= 11u, "INIT at 1 Hz: %u", (unsigned)s_type[TLM_TYPE_INIT]);
    CHECK(tlm_ble_dropped() == 0u, "none refused");
    CHECK(drone_tlm_get_init(f, sizeof f) > 6u && f[2] == TLM_TYPE_INIT && drone_tlm_get_init(f, 5u) == 0u, "INIT for a new phone");
    tlm_ble_reset();
}

/* the same frames to a PC: all the STATE frames, and only while a program has the port open */
static uint32_t s_usb[4];
static uint16_t s_usb_seq;
static uint32_t s_usb_gaps;
static void take_usb(void)
{
    static uint8_t d[8192];
    static uint32_t n;
    uint32_t i = 0, k;
    while ((k = usbl_tx_peek(d + n, 64u)) > 0u) { usbl_tx_consume(k); n += k; }
    while (i + 6u <= n && i + d[i + 3u] + 6u <= n) {
        CHECK(d[i] == TLM_SYNC0 && d[i + 1u] == TLM_SYNC1, "USB frame limit");
        if (d[i] != TLM_SYNC0) { n = 0; return; }
        if (d[i + 2u] < 4u) s_usb[d[i + 2u]]++;
        if (d[i + 2u] == TLM_TYPE_STATE) {
            const uint16_t seq = (uint16_t)(d[i + 4u] | d[i + 5u] << 8);
            s_usb_gaps += (uint16_t)(seq - s_usb_seq) != 1u;
            s_usb_seq = seq;
        }
        i += d[i + 3u] + 6u;
    }
    memmove(d, d + i, n - i);
    n -= i;
}
static void usb_for(double s)
{
    const double end = g_m.us + s * 1e6;
    memset(s_usb, 0, sizeof s_usb);
    s_usb_gaps = 0;
    while (g_m.us < end) { floop_step(); drone_tlm_step(now_ms(), 0, 0u); take_usb(); }
}
static void test_telemetry_usb(void)
{
    set_up();
    tlm_ble_reset();
    usbl_reset();
    loop_begin();
    usb_for(15.0);                                   /* longer than test_telemetry(): the periods of drone_tlm.c go on from there */
    CHECK(s_usb[TLM_TYPE_STATE] + s_usb[TLM_TYPE_STATUS] + s_usb[TLM_TYPE_INIT] == 0u, "no PC, no frames");
    usbl_set_configured(1u);
    usb_for(2.0);
    CHECK(s_usb[TLM_TYPE_STATE] + s_usb[TLM_TYPE_STATUS] + s_usb[TLM_TYPE_INIT] == 0u, "port closed, no frames");
    usbl_set_dtr(1u);
    usb_for(5.0);
    CHECK(s_usb[TLM_TYPE_STATE] > 1180u && s_usb[TLM_TYPE_STATE] < 1220u && s_usb_gaps <= 1u, "STATE at 240 Hz: %u in 5 s, %u gaps",
          (unsigned)s_usb[TLM_TYPE_STATE], (unsigned)s_usb_gaps);
    CHECK(s_usb[TLM_TYPE_STATUS] >= 48u && s_usb[TLM_TYPE_STATUS] <= 52u, "STATUS at 10 Hz: %u", (unsigned)s_usb[TLM_TYPE_STATUS]);
    CHECK(s_usb[TLM_TYPE_INIT] >= 4u && s_usb[TLM_TYPE_INIT] <= 6u, "INIT at 1 Hz: %u", (unsigned)s_usb[TLM_TYPE_INIT]);
    CHECK(usbl_tx_dropped(USBL_SRC_TLM) == 0u, "none lost");
    usbl_set_configured(0u);
    usb_for(1.0);
    CHECK(s_usb[TLM_TYPE_STATE] <= 1u && s_usb[TLM_TYPE_STATUS] == 0u, "cable out, no frames");
    usbl_reset();
}

/* REPLAY=1 or 2: every call of the filter reaches the PC, no window missing, while the board turns and is shaken */
static void test_replay(const char *file)
{
    static const float im[9] = BOARD_IMU_MAP, mm[9] = BOARD_MAG_MAP;
    static uint8_t d[8192];
    uint32_t n = 0, k, count[5] = { 0 }, next = 0, gaps = 0, bad = 0, ops[3] = { 0 };
    FILE *fh = fopen(file, "wb");
    s_imu_map = im; s_mag_map = mm; s_no_mag = 0u;
    set_up();
    s_x.on = 1u; s_x.pa = 98000.0f;
    pose(0, 0, 0);
    usbl_reset(); usbl_set_configured(1u); usbl_set_dtr(1u);
    loop_begin();
    const double t0 = g_m.us, end = t0 + 24e6;
    while (g_m.us < end) {
        const double t = (g_m.us - t0) * 1e-6 - 4.0;                          /* still for 4 s, then the motion */
        if (t > 0.0) {
            const double a = 30.0 * sin(0.8 * t), da = 24.0 * cos(0.8 * t);  /* about the left axis: + sensor x of IMU1 */
            pose(0, a, 0);
            g_m.gyro_dps[0] = (float)da;
            if (t > 8.0 && t < 14.0) g_m.acc_g[0] += (float)(0.4 * sin(30.0 * t));    /* shaken sideways */
        }
        floop_step();
        drone_tlm_step(now_ms(), 0, 0u);
        while ((k = usbl_tx_peek(d + n, 64u)) > 0u) { if (fh) (void)fwrite(d + n, 1u, k, fh); usbl_tx_consume(k); n += k; }
        uint32_t i = 0;
        for (; i + 6u <= n && i + d[i + 3u] + 6u <= n; i += d[i + 3u] + 6u) {
            const uint8_t type = d[i + 2u], *p = &d[i + 4u];
            CHECK(d[i] == TLM_SYNC0 && type <= 4u, "frame limit");
            if (type <= 4u) count[type]++;
            if (type != TLM_TYPE_REPLAY) continue;
            uint32_t win;
            memcpy(&win, p, sizeof win);
            gaps += count[type] > 1u && win != next;
            next = win + 1u;
            bad += p[5] != 0u || (p[4] < 5u && count[type] > 1u);             /* overflow; 4 propagations and 1 acc, fewer in the first */
            for (uint32_t o = 6u; o < d[i + 3u] - (uint32_t)TLM_REPLAY_TAIL; ) {
                const uint8_t op = p[o];
                ops[0] += op == 'P'; ops[1] += op == 'A'; ops[2] += op == 'M';
                if (op != 'P' && op != 'A' && op != 'M') { bad++; break; }
                o += op == 'A' ? 14u : 17u;
            }
        }
        memmove(d, d + i, n - i);
        n -= i;
    }
    if (fh) fclose(fh);
    CHECK(count[4] > 21u * 230u, "REPLAY at 240 Hz: %u in 24 s, 2 s of them calibration", (unsigned)count[4]);
    CHECK(gaps == 0u && bad == 0u && usbl_tx_dropped(USBL_SRC_TLM) == 0u, "%u windows missing, %u wrong", (unsigned)gaps, (unsigned)bad);
    CHECK(ops[0] <= 4u * count[4] && ops[0] + 4u > 4u * count[4] && ops[1] == count[4] && ops[2] > 900u, "calls: %u %u %u", (unsigned)ops[0], (unsigned)ops[1], (unsigned)ops[2]);
    CHECK(count[TLM_TYPE_STATE] * 7u < count[4] && count[TLM_TYPE_STATE] * 9u > count[4], "STATE at 30 Hz: %u", (unsigned)count[TLM_TYPE_STATE]);
    CHECK(count[TLM_TYPE_INIT] >= 20u, "INIT: %u", (unsigned)count[TLM_TYPE_INIT]);
    usbl_reset();
}

/* ================================================================ no arming */
static uint8_t s_arm_calls;
static void motors_arm_cb(uint8_t on) { s_arm_calls = (uint8_t)(s_arm_calls + on); }

static void core_normal(uint8_t ready, uint8_t batt, uint8_t cal)
{
    fc_config_t c;
    memset(&c, 0, sizeof c);
    c.n_motors = 4u; c.motors_built = 1u; c.motors_arm = motors_arm_cb;
    c.sensors = 0xFFFFu;
    fc_init(&c);
    fc_set_ground_info(ready, batt, cal);
}

/* all the commands that can start the motors, in the best conditions; 1 = it armed */
static uint8_t try_to_arm(uint8_t locked, float area)
{
    static uint32_t t = 1000u;
    static const uint8_t op[] = { PV2_OP_ARM, PV2_OP_TAKEOFF, PV2_OP_LAUNCH, PV2_OP_MOTOR_TEST, PV2_OP_ARM };
    uint8_t armed = 0u;
    fc_setpoint_t sp;
    fc_vert_t v;
    memset(&v, 0, sizeof v);
    v.valid = v.tof_valid = v.tof_ground = v.flow_usable = 1u;
    v.flow_q = 100u; v.cos_tilt = 1.0f; v.f_g = 1.0f; v.v_cell = 4.1f;
    uint8_t why;
    CHECK(params_set(g_param_def[P_FLIGHT_AREA].id, area, &why) == PV2_ACK_OK, "flight area");
    for (unsigned i = 0; i < sizeof op; ++i) {
        fc_cmd_t c;
        memset(&c, 0, sizeof c);
        fc_set_sensors(0xFFFFu);                                     /* nothing refused for a missing sensor */
        const uint8_t beat[2] = { PV2_OP_HEARTBEAT, 0u };
        appl_on_cmd_write(beat, sizeof beat, t);                     /* a silent app disarms on the ground */
        c.op = op[i]; c.len = 2u; c.p[0] = PV2_ARM_MAGIC0; c.p[1] = PV2_ARM_MAGIC1;
        (void)fc_post(&c);
        for (unsigned k = 0; k < 50u; ++k) {
            fc_res_t r;
            t += 4u;
            fc_service(t, 1u, &v);
            while (fc_take_result(&r)) { }
            fc_setpoint(&sp);
            armed |= sp.armed;
            if (locked) CHECK(no_arm_ok(), "no_arm_ok");
        }
    }
    return armed;
}

static void test_no_arm(void)
{
    for (unsigned a = 0; a < 3u; ++a) {                              /* auto, indoor, outdoor */
        params_defaults(); test_frame();
        no_arm_init(NULL, NULL);
        CHECK(!try_to_arm(1u, (float)a), "armed with the lock, area %u", a);
    }
    /* the same commands arm a normal flight core: the test above looks at something */
    params_defaults(); test_frame();
    s_arm_calls = 0u;
    core_normal(1u, 0u, 0u);
    CHECK(try_to_arm(0u, 2.0f) && s_arm_calls > 0u, "a normal core must arm");
    CHECK(!no_arm_ok(), "no_arm_ok sees it");
    /* the same drone without a frame profile */
    params_defaults(); core_normal(1u, 0u, 0u); CHECK(!try_to_arm(0u, 2.0f), "no frame profile");
    /* each of the two reasons is enough alone */
    params_defaults(); test_frame(); core_normal(1u, 1u, 0u); CHECK(!try_to_arm(0u, 2.0f), "battery alone");
    params_defaults(); test_frame(); core_normal(1u, 0u, 1u); CHECK(!try_to_arm(0u, 2.0f), "calibration alone");
}

int main(int argc, char **argv)
{
    (void)argc;
    if (APP_TLM_REPLAY) {
        char file[256];
        snprintf(file, sizeof file, "%s.bin", argv[0]);
        test_replay(file);
        printf("replay%s: %d checks, %d failed\n", APP_COMPARE_ORIGINAL ? ", original filter" : "", s_checks, s_fail);
        return s_fail ? 1 : 0;
    }
    test_framing();
    test_start_faults();
    test_loop();
    test_turn();
    test_board_matrices();
    test_flight_board_axes();
    test_moving_start();
    test_unplugged();
    test_cable_back();
    test_brownout();
    test_lost_for_good();
    test_bus_errors();
    test_no_int1();
    test_telemetry();
    test_telemetry_usb();
    test_no_arm();
    printf("imu, %u Hz: %d checks, %d failed\n", (unsigned)IMU_ODR, s_checks, s_fail);
    return s_fail ? 1 : 0;
}
