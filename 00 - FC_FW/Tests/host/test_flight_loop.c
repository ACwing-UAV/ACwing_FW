/*
 * The flight loop on a simulated board (floop_board.c), with every module of the firmware behind it down to the commands of the
 * motors.
 *
 * Synthetic samples with a fixed seed drive 43 s: static calibration, calibrations applied, arming, take-off, position
 * hold with ToF and flow, RC sticks, saturated gyro, bus errors, an overrun, silent ToF, landing, the IMU lost while
 * armed and found again, the IMU lost for good. The sensors follow a prescribed motion, not the motors, so a rounding
 * difference does not grow.
 *
 * Every call of interest (link option --wrap) and every watchdog feed is recorded in order, with its simulated time.
 * The result is compared with flight_loop_ref.txt, one line per half second:
 *   - calls of each kind and the hash of the sequence (names, times, integer arguments): exact;
 *   - the STATUS frame at the end: exact;
 *   - the last estimate, vertical state, setpoint, published values and PWM compares: tolerance for the C library.
 *
 *   ./flight_loop_test                compare with flight_loop_ref.txt
 *   ./flight_loop_test --ref FILE     write a reference
 *   ./flight_loop_test --trace FILE   every record, floats in hexadecimal: two builds are the same if cmp says so
 *
 * Then two short runs of flight_loop.h alone, with the rates of a board at 960 and at 1920 gyro steps per second.
 *
 * After a change that alters the flight on purpose: ./flight_loop_test --ref flight_loop_ref.txt (03 - Docs/firmware/testing.md).
 */
#include "floop_board.h"
#include "app_config.h"
#include "app_link.h"
#include "battery.h"
#include "test_frame.h"
#include "est_pipeline.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "imu_watch.h"
#include "log_queue.h"
#include "log_format.h"
#include "motors.h"
#include "params.h"
#include "proto_v2.h"
#include "alt_est.h"
#include "control_hooks.h"
#include "crash_detect.h"
#include "est_config.h"
#include "flight_loop.h"
#include <math.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define PI      3.14159265358979323846
#define T_END   43.0
#define WIN_S   0.5

/* ================================================================ performance image (Tests/target/perf_fw.py) */
#ifdef FLOOP_PERF
#define SYST ((volatile uint32_t *)0xE000E010u)      /* QEMU counts 64 ns per instruction, SysTick 40 ns per tick */
typedef struct { uint64_t sum; uint32_t n, max, t0; } perf_t;
static perf_t s_perf_est, s_perf_fc;
static void perf_in(perf_t *p) { p->t0 = SYST[2]; }
static void perf_out(perf_t *p)
{
    const uint32_t d = (p->t0 - SYST[2]) & 0xFFFFFFu;
    p->sum += d; p->n++;
    if (d > p->max) p->max = d;
}
static void perf_print(const char *name, const perf_t *p)
{
    printf("PERF %s calls %u mean %u max %u\n", name, (unsigned)p->n, (unsigned)((p->sum * 5u / 8u) / (p->n ? p->n : 1u)),
           (unsigned)((uint64_t)p->max * 5u / 8u));
}
#define PERF(p, call) do { perf_in(p); call; perf_out(p); } while (0)
#else
#define PERF(p, call) call
#endif

/* ================================================================ record */
#define KINDS(X) X(feed) X(delay) X(led) X(irq) X(wait) X(level) X(dma) X(imu_init) X(i2c_recover) X(imu_off) \
    X(est_init) X(est) X(att_step) X(rate_step) X(pwm) X(alt_pred) X(alt_baro) X(alt_tof) X(fc) X(ctrl_srv) X(event) \
    X(imu_lost) X(publish) X(cal) X(frame) X(log)
enum {
#define X(n) K_##n,
    KINDS(X)
#undef X
    K_COUNT };
static const char *const s_kind[K_COUNT] = {
#define X(n) #n,
    KINDS(X)
#undef X
};

static double   s_us;                    /* simulated time */
static double   s_odr = 916.3;           /* Hz, the real ODR of the board's LSM6DSV16X */
static double   s_level_us = 250.0, s_word_us = 157.5, s_event_us = 40.0;   /* I2C at 400 kHz, 64 MHz core */
static FILE    *s_trace;
static uint32_t s_n[K_COUNT], s_total[K_COUNT], s_hash;

static void hash(const void *p, size_t n)
{
    const uint8_t *b = p;
    for (size_t i = 0; i < n; ++i) s_hash = (s_hash ^ b[i]) * 16777619u;
}

/* i: hashed (order, exact). f and bytes: only in the full trace */
static void feed_poll(void);
static void put(int kind, const int32_t *i, int ni, const float *f, int nf, const uint8_t *b, size_t nb)
{
    if (kind != K_feed) feed_poll();                 /* a feed before this call comes first */
    const uint32_t t = (uint32_t)s_us;
    s_n[kind]++; s_total[kind]++;
#ifdef FLOOP_PERF
    return;                                          /* the record must not count as firmware */
#endif
    hash(&kind, sizeof kind); hash(&t, sizeof t);
    hash(i, (size_t)ni * sizeof *i);
    if (!s_trace) return;
    fprintf(s_trace, "%u %s", (unsigned)t, s_kind[kind]);
    for (int k = 0; k < ni; ++k) fprintf(s_trace, " %d", (int)i[k]);
    for (int k = 0; k < nf; ++k) fprintf(s_trace, " %a", (double)f[k]);
    if (nb) fputc(' ', s_trace);
    for (size_t k = 0; k < nb; ++k) fprintf(s_trace, "%02x", b[k]);
    fputc('\n', s_trace);
}
#define INTS(...)   (const int32_t[]){ __VA_ARGS__ }, (int)(sizeof((const int32_t[]){ __VA_ARGS__ }) / 4)
#define REC(k, ...)            put(K_##k, INTS(__VA_ARGS__), NULL, 0, NULL, 0)
#define REC_F(k, f, nf, ...)   put(K_##k, INTS(__VA_ARGS__), f, nf, NULL, 0)
#define REC_B(k, b, nb, ...)   put(K_##k, INTS(__VA_ARGS__), NULL, 0, (const uint8_t *)(b), nb)

/* ================================================================ last values, for the reference */
static float      s_alt_dt, s_rate_dt;
static float      s_q[4], s_omega[3], s_pwm[BD_OUTPUTS];
static fc_vert_t  s_vert;
static fsh_est_t  s_pub;

static int snapshot(float *o)
{
    fc_setpoint_t sp;
    fc_setpoint(&sp);
    const float v[] = {
        s_q[0], s_q[1], s_q[2], s_q[3], s_omega[0], s_omega[1], s_omega[2],
        s_vert.valid, s_vert.h, s_vert.vz, s_vert.tof_valid, s_vert.tof_h, s_vert.cos_tilt, s_vert.flow_q,
        s_vert.flow_usable, s_vert.a_up, s_vert.vel_b[0], s_vert.vel_b[1], s_vert.yaw, s_vert.f_g,
        s_vert.a_w[0], s_vert.a_w[1], s_vert.a_w[2], s_vert.w, s_vert.gyro_sat, s_vert.v_cell,
        sp.armed, sp.mode, sp.autom, sp.thrust, sp.roll, sp.pitch, sp.yaw_rate, sp.h_sp, sp.vz_sp,
        s_pwm[0], s_pwm[1], s_pwm[2], s_pwm[3],
        s_pub.imu_ok, s_pub.running, s_pub.att_unc_deg, s_pub.mag_interf_pct, s_pub.vib_mg, s_pub.acc_clip,
        s_pub.loop_hz, s_pub.jitter_us, s_pub.cpu_pct, s_pub.imu_temp_c, s_pub.tof_mm, (float)s_pub.baro_pa,
        s_pub.sensors };
    memcpy(o, v, sizeof v);
    return (int)(sizeof v / sizeof v[0]);
}

/* ================================================================ reference file */
static FILE  *s_ref_out, *s_ref_in;
static double s_next_win = WIN_S * 1e6;

static void window_line(char *line, size_t cap)
{
    float v[80];
    const int nv = snapshot(v);
    size_t n = (size_t)snprintf(line, cap, "%.1f %08x", s_next_win * 1e-6, (unsigned)s_hash);
    for (int k = 0; k < K_COUNT; ++k) n += (size_t)snprintf(line + n, cap - n, " %u", (unsigned)s_n[k]);
    for (int k = 0; k < nv; ++k) n += (size_t)snprintf(line + n, cap - n, " %.7g", (double)v[k]);
}

static void compare_window(const char *got)
{
    char want[2048];
    do {
        if (!fgets(want, sizeof want, s_ref_in)) { CHECK(0, "reference too short at %.1f s", s_next_win * 1e-6); return; }
    } while (want[0] == '#');
    char *a = want, *ea, *b, *eb;
    char g[2048];
    snprintf(g, sizeof g, "%s", got);
    b = g;
    int bad = 0;
    for (int col = 0; ; ++col) {
        const double x = (col == 1) ? (double)strtoul(a, &ea, 16) : strtod(a, &ea);
        const double y = (col == 1) ? (double)strtoul(b, &eb, 16) : strtod(b, &eb);
        if (ea == a || eb == b) { if ((ea == a) != (eb == b)) bad++; break; }
        const double tol = (col < 2 + K_COUNT) ? 0.0 : 1e-4 + 2e-5 * fabs(x);
        if (fabs(x - y) > tol && bad++ == 0)
            printf("  %.1f s, column %d%s%s: %.9g instead of %.9g\n", s_next_win * 1e-6, col,
                   (col >= 2 && col < 2 + K_COUNT) ? " calls of " : "",
                   (col >= 2 && col < 2 + K_COUNT) ? s_kind[col - 2] : (col == 1 ? " (order)" : ""), y, x);
        a = ea; b = eb;
    }
    CHECK(bad == 0, "%.1f s: %d values differ from the reference", s_next_win * 1e-6, bad);
}

static void windows(void)
{
    while (s_us >= s_next_win) {
        char line[2048];
#ifndef FLOOP_PERF
        window_line(line, sizeof line);
#endif
        if (s_ref_out) fprintf(s_ref_out, "%s\n", line);
        if (s_ref_in)  compare_window(line);
        memset(s_n, 0, sizeof s_n);
        s_next_win += WIN_S * 1e6;
    }
}

/* ================================================================ motion and samples */
static uint64_t s_rng = 88172645463325252ull;
static double noise(void)                            /* uniform, -1..1 */
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return (double)(s_rng >> 11) * (2.0 / 9007199254740992.0) - 1.0;
}

static double ramp(double t, double t0, double t1)   /* 0..1, smooth */
{
    const double x = (t - t0) / (t1 - t0);
    return x <= 0.0 ? 0.0 : x >= 1.0 ? 1.0 : 0.5 - 0.5 * cos(PI * x);
}
static double height(double t) { return ramp(t, 10.0, 12.5) - ramp(t, 20.2, 23.0); }

static void rotation(double t, double R[9])          /* body -> world, NWU, Z-Y-X */
{
    const double k = ramp(t, 11.0, 12.0) - ramp(t, 19.0, 20.0);
    const double r = 0.15 * k * sin(2.0 * t), p = 0.10 * k * sin(3.1 * t), y = 0.4 + 0.5 * k * sin(0.7 * t);
    const double cr = cos(r), sr = sin(r), cp = cos(p), sp = sin(p), cy = cos(y), sy = sin(y);
    R[0] = cy*cp; R[1] = cy*sp*sr - sy*cr; R[2] = cy*sp*cr + sy*sr;
    R[3] = sy*cp; R[4] = sy*sp*sr + cy*cr; R[5] = sy*sp*cr - cy*sr;
    R[6] = -sp;   R[7] = cp*sr;            R[8] = cp*cr;
}
static void to_body(const double R[9], const double w[3], double b[3])
{
    for (int i = 0; i < 3; ++i) b[i] = R[i] * w[0] + R[3 + i] * w[1] + R[6 + i] * w[2];
}

static void put16(uint8_t *d, double v)
{
    const long l = lround(v < -32767.0 ? -32767.0 : v > 32767.0 ? 32767.0 : v);
    d[0] = (uint8_t)((unsigned long)l & 0xFFu); d[1] = (uint8_t)(((unsigned long)l >> 8) & 0xFFu);
}

#define FIFO_CAP 512u
static uint8_t  s_fifo[FIFO_CAP][IMU_FIFO_WORD_BYTES];
static uint32_t s_fifo_n;
static uint8_t  s_sensor_on, s_int1;
static double   s_next_sample, s_next_slow;

static uint8_t *word(uint8_t tag)
{
    static uint8_t drop[IMU_FIFO_WORD_BYTES];
    uint8_t *w = (s_fifo_n < FIFO_CAP) ? s_fifo[s_fifo_n++] : drop;
    memset(w, 0, IMU_FIFO_WORD_BYTES);
    w[0] = (uint8_t)(tag << 3);
    return w + 1;
}

static uint8_t in(double t, double a, double b) { return (uint8_t)(t >= a && t < b); }

static void sample_gyro(double t)
{
    const double h = 1e-4;
    double A[9], B[9], w[3] = { 0, 0, 0 };
    rotation(t - h, A); rotation(t + h, B);
    for (int k = 0; k < 3; ++k) {                    /* A' B = I + 2 h [w]x */
        w[0] += A[3*k + 2] * B[3*k + 1]; w[1] += A[3*k] * B[3*k + 2]; w[2] += A[3*k + 1] * B[3*k];
    }
    uint8_t *d = word(LSM6DSV16X_GY_NC_TAG);
    for (int i = 0; i < 3; ++i) {
        const double rate = w[i] / (2.0 * h) + 0.004 * (i + 1) + 0.003 * noise();
        put16(d + 2 * i, rate * 180.0 / PI / 0.140);
    }
    if (in(t, 15.0, 15.002)) put16(d, 32767.0);      /* saturated */
}

static void sample_acc(double t)
{
    const double h = 1e-3, az = (height(t + h) - 2.0 * height(t) + height(t - h)) / (h * h) / 9.80665;
    double R[9], f[3];
    rotation(t, R);
    to_body(R, (const double[3]){ 0.0, 0.0, 1.0 + az }, f);
    uint8_t *d = word(LSM6DSV16X_XL_NC_TAG);
    for (int i = 0; i < 3; ++i) put16(d + 2 * i, (f[i] + 0.004 * noise()) / 0.488e-3);
    if (in(t, 15.1, 15.104)) put16(d + 2, -32767.0); /* clipped */
}

/* compass (100 Hz) and barometer (50 Hz) on their own bus, read at 120 Hz: the last sample of each waits for the loop */
static struct { imu_event_t ev; double t; uint8_t fresh; } s_slow[2];
static void keep(unsigned k, uint8_t type, double t, float x, float y, float z)
{
    s_slow[k].ev = (imu_event_t){ .type = type, .v = { x, y, z } };
    s_slow[k].t = t; s_slow[k].fresh = 1u;
}
static float le16(const uint8_t *d) { return (float)(int16_t)((uint16_t)d[0] | ((uint16_t)d[1] << 8)); }

static void sample_slow(double t)
{
    static const double hard[3] = { -31.61, -16.44, 26.23 };       /* as in floop_board.c */
    uint8_t mag[6], temp[2];
    static double  tm = -1.0, tb = -1.0;
    if (t >= tm + 0.010) {
        double R[9], m[3];
        tm = t;
        rotation(t, R);
        to_body(R, (const double[3]){ 24.0, 0.0, -39.0 }, m);
        for (int i = 0; i < 3; ++i)                                /* body -> LIS2MDL: diag(-1, 1, 1) */
            put16(mag + 2 * i, (i ? 1.0 : -1.0) * (m[i] + hard[i] + 0.3 * noise()) / 0.15);
        keep(0u, IMU_EV_MAG, t, le16(mag) * 0.15f, le16(mag + 2) * 0.15f, le16(mag + 4) * 0.15f);
    }
    if (t >= tb + 0.020) {
        tb = t;
        const long p = lround(4096.0 * (1003.0 - 0.1201 * height(t) + 0.01 * noise()));
        put16(temp, 100.0 * (27.0 + 0.05 * t));
        keep(1u, IMU_EV_BARO, t, (float)p * (100.0f / 4096.0f), le16(temp) * 0.01f, 0.0f);
    }
}
size_t bd_events(imu_event_t *ev, size_t cap)        /* as sens_take(): one of each, not older than 50 ms */
{
    size_t n = 0;
    for (unsigned k = 0; k < 2u && n < cap; ++k) {
        if (s_slow[k].fresh && s_us * 1e-6 - s_slow[k].t < 0.050) ev[n++] = s_slow[k].ev;
        s_slow[k].fresh = 0u;
    }
    return n;
}

/* ================================================================ ToF and flow (the ExtTask of the board) */
static ext_sample_t s_ext[64];
static uint32_t     s_ext_w, s_ext_r;
extern uint16_t     g_ext_sensors;                   /* host_stubs.c */
void                host_flash_erase(void);

int ext_take(ext_sample_t *s)
{
    if (s_ext_r == s_ext_w) return 0;
    *s = s_ext[s_ext_r++ % 64u];
    return 1;
}

static void ext_samples(uint32_t ms)                 /* every 10 ms */
{
    const double t = ms * 1e-3;
    if (t < 1.0 || in(t, 17.5, 18.2)) return;        /* not there yet; the bridge silent */
    ext_sample_t x;
    memset(&x, 0, sizeof x);
    x.t_ms = ms;
    if ((ms / 10u) % 2u == 0u) {
        x.kind = EXT_TOF;
        x.tof_mm = (uint16_t)lround(height(t) * 1000.0 + 11.3 + 2.0 * noise());
        x.status = (uint8_t)(in(t, 14.0, 14.1) ? 4u : 0u);
        s_ext[s_ext_w++ % 64u] = x;
    }
    x.kind = ((ms / 10u) % 100u == 7u) ? EXT_MAG : EXT_FLOW;          /* one per second: a compass that is not used */
    x.mag[0] = 200;
    x.status = (uint8_t)(in(t, 14.5, 14.6) ? 0u : 1u);
    x.squal = 85u;
    x.dx = (int16_t)lround(4.0 * sin(1.3 * t)); x.dy = (int16_t)lround(5.0 * cos(1.1 * t));
    x.dt_s = ((ms / 10u) % 31u == 5u) ? 0.0f : 0.01f;
    s_ext[s_ext_w++ % 64u] = x;
}

/* ================================================================ the pilot and the AppTask */
static void cmd(uint8_t op, const void *p, uint8_t n)
{
    fc_cmd_t c;
    memset(&c, 0, sizeof c);
    c.op = op; c.len = n;
    if (n) memcpy(c.p, p, n);
    CHECK(fc_post(&c) == 0, "command %02x queued", op);
}

static void app_bytes(uint8_t op, const void *p, uint8_t n, uint32_t ms)
{
    uint8_t b[20] = { op, 0u };
    if (n) memcpy(b + 2, p, n);
    appl_on_cmd_write(b, (uint16_t)(2u + n), ms);
}

static void sticks(uint32_t ms)
{
    const double t = ms * 1e-3;
    const int16_t s[4] = { 0, (int16_t)lround(150.0 * sin(t)), (int16_t)lround(300.0 * sin(0.9 * t)),
                           (int16_t)lround(250.0 * cos(1.7 * t)) };
    uint8_t p[9];
    memcpy(p, s, sizeof s); p[8] = 0u;
    app_bytes(PV2_OP_RC, p, sizeof p, ms);
}

static void apply_cal(uint8_t type)
{
    cal_set_t c;
    memset(&c, 0, sizeof c);
    for (int i = 0; i < 3; ++i) {
        c.gyro.bias[i] = 0.004f * (float)(i + 1);
        c.accel.off[i] = 0.002f * (float)(i - 1); c.accel.scale[i] = 1.0f + 0.001f * (float)i;
        c.compass.scale[i] = 1.0f + 0.01f * (float)i;
    }
    c.compass.hi[0] = -31.0f; c.compass.hi[1] = -16.0f; c.compass.hi[2] = 26.0f;
    c.level.roll_deg = 0.5f; c.level.pitch_deg = -0.7f;
    CHECK(fsh_apply_post(type, &c) == 0, "calibration %u queued", type);
}

extern volatile uint8_t g_dbg_imu_off;             /* the bench hook of the loop */
static int s_take_long, s_level_err, s_dma_err, s_init_err = 2, s_recover_err;

static void script(uint32_t ms)
{
    static const uint8_t arm[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
    static const uint8_t mode = PV2_MODE_POS_HOLD;
    if (ms % 10u == 0u) ext_samples(ms);
    if (ms % 100u == 50u && ms > 7000u) {
        static const uint8_t centred[9];
        if (ms > 9500u && ms < 20000u && (ms < 13000u || ms > 16000u)) app_bytes(PV2_OP_RC, centred, sizeof centred, ms);
        else app_bytes(PV2_OP_HEARTBEAT, NULL, 0, ms);
    }
    if (ms % 40u == 0u && ms > 13000u && ms < 16000u) sticks(ms);
    switch (ms) {
    case 900: test_frame(); break;
    case 1000: g_ext_sensors = PV2_S_TOF | PV2_S_FLOW;
               fc_set_sensors(PV2_S_IMU | PV2_S_BARO | PV2_S_MAG_FC | PV2_S_TOF | PV2_S_FLOW);
               fc_set_ground_info(1, 0, 0); break;
    case 4000: apply_cal(PV2_CAL_LEVEL); apply_cal(PV2_CAL_GYRO); break;
    case 4500: apply_cal(PV2_CAL_COMPASS); break;
    case 7000: g_fsh_cal_want = 1u; break;
    case 7500: g_fsh_cal_want = 0u; break;
    case 8000: cmd(PV2_OP_ARM, arm, 2); break;
    case 9000: cmd(PV2_OP_TAKEOFF, NULL, 0); break;
    case 9500: log_q_set_active(1u); break;
    case 13000: cmd(PV2_OP_SET_MODE, &mode, 1); break;
    case 16000: s_dma_err = 3; break;
    case 16500: s_level_err = 2; break;
    case 17000: s_take_long = 1; break;                          /* the task held up: the FIFO overruns the buffer */
    case 19000: log_q_set_active(0u); break;
    case 20000: cmd(PV2_OP_LAND, NULL, 0); break;
    case 26000: apply_cal(PV2_CAL_ACCEL); break;
    case 26500: g_ext_sensors = PV2_S_TOF; break;                /* the flow bridge unplugged */
    case 29500: cmd(PV2_OP_ARM, arm, 2); break;
    case 30000: s_sensor_on = 0u; s_init_err = 2; s_recover_err = 1; break;   /* the IMU lost while armed */
    case 35000: g_dbg_imu_off = 1u; s_init_err = 1000000; break;              /* and for good */
    default: break;
    }
}

/* ================================================================ time */
static uint32_t  s_cyccnt;
static uint32_t  s_ms_done;
static jmp_buf   s_end;
static int       s_flag;

static uint32_t now_ms(void) { return (uint32_t)(s_us * 1e-3); }

static void set_time(double us)
{
    s_us = us;
    s_cyccnt = (uint32_t)(uint64_t)(us * 64.0) + 3000000000u;    /* wraps 20 s after the start */
}

static void int1_update(void)                        /* level: FIFO at the watermark; the EXTI sees the rising edge */
{
    const uint8_t lv = (uint8_t)(s_fifo_n >= 4u);
    if (lv && !s_int1) { REC(irq, 0); s_flag = 1; board_irq(); }
    s_int1 = lv;
}

static void advance(double us)
{
    const double end = s_us + us;
    for (;;) {
        const double t = s_next_sample < s_next_slow ? s_next_sample : s_next_slow;
        if (t > end) break;
        set_time(t);
        if (s_next_sample <= s_next_slow) {
            s_next_sample += 1e6 / s_odr;
            if (s_sensor_on) { sample_gyro(t * 1e-6); sample_acc(t * 1e-6); }
        } else {
            s_next_slow += 1e6 / 120.0;
            sample_slow(t * 1e-6);
        }
        int1_update();
    }
    set_time(end);
}

/* the other tasks: they run while the flight task waits */
static void others(void)
{
    while (s_ms_done < now_ms()) script(++s_ms_done);
    windows();
    if (s_us >= T_END * 1e6 && s_next_win < 1e17) longjmp(s_end, 1);
}

/* ================================================================ the hardware of floop_board.c */
uint32_t bd_now_ms(void) { return now_ms(); }
uint32_t bd_cycles(void) { return s_cyccnt; }                                /* also the idle time: load 0 % */
/* recorded at the next call: the register keeps the key until then */
static uint32_t s_feed;
static void feed_poll(void) { const uint32_t k = s_feed; s_feed = 0u; if (k) REC(feed, (int32_t)k); }
void     bd_watchdog(uint32_t key) { feed_poll(); s_feed = key; }
void     bd_led(void) { REC(led, 1); }
void     bd_frame(const uint8_t *b, uint16_t n) { REC_B(frame, b, n, n); }

uint8_t bd_wait_irq(uint32_t ms)
{
    feed_poll();
    others();
    const double end = s_us + ms * 1000.0;
    while (!s_flag && s_us < end) {
        const double nxt = s_next_sample < s_next_slow ? s_next_sample : s_next_slow;
        advance((nxt < end ? nxt : end) - s_us);
        others();
    }
    const int got = s_flag;
    s_flag = 0;
    REC(wait, (int32_t)ms, got);
    return (uint8_t)got;
}
void bd_delay(uint32_t ms)
{
    REC(delay, (int32_t)ms);
    advance(ms * 1000.0);
    others();
}
void bd_bus(sensor_bus_t *b)
{
    memset(b, 0, sizeof *b);
    b->delay_ms = bd_delay;
}
int bd_bus_recover(void) { const int e = s_recover_err > 0 ? s_recover_err-- : 0; REC(i2c_recover, e); return -e; }
int32_t bd_fifo_read(uint8_t *buf, uint16_t len, uint32_t ms)
{
    const uint32_t w = len / IMU_FIFO_WORD_BYTES;
    REC(dma, IMU_FIFO_REG, len, (int32_t)ms);
    if (s_dma_err > 0) { s_dma_err--; advance(400.0); return -1; }
    advance(s_word_us * w);
    for (uint32_t i = 0; i < w; ++i) memcpy(buf + i * IMU_FIFO_WORD_BYTES, s_fifo[i], IMU_FIFO_WORD_BYTES);
    s_fifo_n -= w;
    memmove(s_fifo, s_fifo + w, s_fifo_n * sizeof s_fifo[0]);
    int1_update();
    return 0;
}
void bd_out_start(void) { REC(pwm, -1); }
void bd_out(unsigned m, uint32_t cmp)
{
    const float f = (float)cmp;
    s_pwm[m] = f;
    REC_F(pwm, &f, 1, (int32_t)m);
}

/* ================================================================ calls recorded on their way (--wrap) */
int32_t __wrap_imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *c);
int32_t __wrap_imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *c)
{
    memset(imu, 0, sizeof *imu);
    imu->bus = *bus;
    imu->ctx.mdelay = bus->delay_ms;
    imu->odr_nom_hz = 960.0f; imu->odr_hz = 920.0f; imu->g_per_lsb = 0.488e-3f;
    for (int i = 0; i < 4; ++i) bus->delay_ms(10);
    const int32_t st = s_init_err > 0 ? (s_init_err--, IMU_ERR_BUS) : IMU_OK;
    REC(imu_init, st, c->odr, c->watermark_words);
    if (st == IMU_OK) { s_sensor_on = 1u; s_fifo_n = 0u; s_int1 = 0u; }
    return st;
}
int32_t __wrap_imu_fifo_level(imu_t *imu, uint16_t *w);
int32_t __wrap_imu_fifo_level(imu_t *imu, uint16_t *w)
{
    (void)imu;
    advance(s_level_us);
    if (s_level_err > 0) { s_level_err--; REC(level, -1); return IMU_ERR_BUS; }
    *w = (uint16_t)s_fifo_n;
    REC(level, *w);
    return IMU_OK;
}
int32_t __wrap_imu_temperature(imu_t *imu, float *degc);
int32_t __wrap_imu_temperature(imu_t *imu, float *degc) { (void)imu; *degc = 41.5f; return IMU_OK; }
int32_t __wrap_lsm6dsv16x_xl_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r);
int32_t __wrap_lsm6dsv16x_xl_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r) { (void)c; REC(imu_off, 0, r); return 0; }
int32_t __wrap_lsm6dsv16x_gy_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r);
int32_t __wrap_lsm6dsv16x_gy_data_rate_set(const stmdev_ctx_t *c, lsm6dsv16x_data_rate_t r)
{
    (void)c;
    REC(imu_off, 1, r);
    s_sensor_on = 0u;
    return 0;
}

void __real_est_init(est_t *e, const est_config_t *c, est_cb_t s, est_cb_t i, void *u);
void __wrap_est_init(est_t *e, const est_config_t *c, est_cb_t s, est_cb_t i, void *u);
void __wrap_est_init(est_t *e, const est_config_t *c, est_cb_t s, est_cb_t i, void *u)
{
    REC_F(est_init, c->mag_hard_iron, 6, c->gyro_per_step, c->steps_per_acc);
    __real_est_init(e, c, s, i, u);
}
void __real_est_process(est_t *e, const imu_event_t *ev, size_t n, float dt);
void __wrap_est_process(est_t *e, const imu_event_t *ev, size_t n, float dt);
void __wrap_est_process(est_t *e, const imu_event_t *ev, size_t n, float dt)
{
    const uint8_t hold = e->vector_hold;
    uint32_t types = 0;
    for (size_t i = 0; i < n; ++i) types = types * 5u + ev[i].type;
    PERF(&s_perf_est, __real_est_process(e, ev, n, dt));
    iekf_get_quat(&e->f, s_q);
    memcpy(s_omega, e->omega, sizeof s_omega);
    float f[1 + 4 + 3 + 3] = { dt };
    memcpy(f + 1, s_q, sizeof s_q); memcpy(f + 5, s_omega, sizeof s_omega); memcpy(f + 8, e->f.b, 12);
    REC_F(est, f, 11, (int32_t)n, (int32_t)types, e->running, hold, (int32_t)e->step, e->trace_enable);
    advance(s_take_long ? 32000.0 : s_event_us * (3.0 + (double)n));        /* CPU time of the estimator and the control */
    s_take_long = 0;
}
void __real_ctrl_attitude_step(const ctrl_att_in_t *in);
void __wrap_ctrl_attitude_step(const ctrl_att_in_t *in);
void __wrap_ctrl_attitude_step(const ctrl_att_in_t *in)
{
    REC_F(att_step, in->q, 4, (int32_t)in->step);
    __real_ctrl_attitude_step(in);
}
void __real_ctrl_rate_step(const ctrl_rate_in_t *in);
void __wrap_ctrl_rate_step(const ctrl_rate_in_t *in);
void __wrap_ctrl_rate_step(const ctrl_rate_in_t *in)
{
    REC_F(rate_step, in->gyro, 4, (int32_t)in->step);                 /* gyro and dt */
    s_rate_dt = in->dt;
    __real_ctrl_rate_step(in);
}
void __real_alt_est_predict(alt_est_t *e, float a, float dt);
void __wrap_alt_est_predict(alt_est_t *e, float a, float dt);
void __wrap_alt_est_predict(alt_est_t *e, float a, float dt)
{
    const float f[2] = { a, dt };
    REC_F(alt_pred, f, 2, 0);
    s_alt_dt = dt;
    __real_alt_est_predict(e, a, dt);
}
/* not in the reference: the loop it was taken from does not have it */
static uint32_t s_sat_calls;
void __real_alt_est_saturated(alt_est_t *e, float a);
void __wrap_alt_est_saturated(alt_est_t *e, float a);
void __wrap_alt_est_saturated(alt_est_t *e, float a) { s_sat_calls++; __real_alt_est_saturated(e, a); }
void __real_alt_est_baro(alt_est_t *e, float pa);
void __wrap_alt_est_baro(alt_est_t *e, float pa);
void __wrap_alt_est_baro(alt_est_t *e, float pa) { REC_F(alt_baro, &pa, 1, 0); __real_alt_est_baro(e, pa); }
void __real_alt_est_tof(alt_est_t *e, float r, uint8_t ok, float ct);
void __wrap_alt_est_tof(alt_est_t *e, float r, uint8_t ok, float ct);
void __wrap_alt_est_tof(alt_est_t *e, float r, uint8_t ok, float ct)
{
    const float f[2] = { r, ct };
    REC_F(alt_tof, f, 2, ok);
    __real_alt_est_tof(e, r, ok, ct);
}
void __real_fc_service(uint32_t now, uint8_t run, const fc_vert_t *v);
void __wrap_fc_service(uint32_t now, uint8_t run, const fc_vert_t *v);
void __wrap_fc_service(uint32_t now, uint8_t run, const fc_vert_t *v)
{
    if (v) {
        s_vert = *v;
        const float f[] = { v->h, v->vz, v->tof_h, v->cos_tilt, v->a_up, v->vel_b[0], v->vel_b[1], v->yaw, v->f_g,
                            v->a_w[0], v->a_w[1], v->a_w[2], v->w, v->v_cell, v->w_b[0], v->w_b[1], v->w_b[2] };
        REC_F(fc, f, 17, (int32_t)now, run, v->valid, v->tof_valid, v->tof_ground, v->flow_q, v->flow_usable, v->gyro_sat);
    } else REC(fc, (int32_t)now, run);
    PERF(&s_perf_fc, __real_fc_service(now, run, v));
}
/* a flip takes a flight of its own: here only the hand-over of its flag to the estimator */
uint8_t __wrap_fc_vector_hold(void);
uint8_t __wrap_fc_vector_hold(void) { return in(s_us * 1e-6, 12.6, 12.8); }
uint8_t __real_ctrl_service(uint32_t now);
uint8_t __wrap_ctrl_service(uint32_t now);
uint8_t __wrap_ctrl_service(uint32_t now) { const uint8_t r = __real_ctrl_service(now); REC(ctrl_srv, (int32_t)now, r); return r; }
void __real_fc_raise_event(uint8_t l, uint16_t c, int32_t a);
void __wrap_fc_raise_event(uint8_t l, uint16_t c, int32_t a);
void __wrap_fc_raise_event(uint8_t l, uint16_t c, int32_t a) { REC(event, l, c, a); __real_fc_raise_event(l, c, a); }
/* Crash detection: the prescribed motion does not answer the control, as a drone held in a hand, and the detector sees
 * it (rule 2 at 11.3 s). The flight must go on: its answer is dropped here and tested in closed loop (test_crash.c). */
uint8_t __real_cd_step(cd_t *c, const cd_in_t *in, uint32_t dt_ms);
uint8_t __wrap_cd_step(cd_t *c, const cd_in_t *in, uint32_t dt_ms) { (void)__real_cd_step(c, in, dt_ms); return CD_NONE; }

void __real_fc_imu_lost(void);
void __wrap_fc_imu_lost(void);
void __wrap_fc_imu_lost(void) { REC(imu_lost, 0); __real_fc_imu_lost(); }
void __real_fsh_est_write(const fsh_est_t *s);
void __wrap_fsh_est_write(const fsh_est_t *s);
/* the CPU load is left out, here and in the log: it is that of all the tasks
 * (tested in 04 - FC_H7_FW/Tests/test_imu.c). mag_lost: not in the reference */
void __wrap_fsh_est_write(const fsh_est_t *s) { s_pub = *s; s_pub.cpu_pct = 0.0f; s_pub.mag_lost = 0u; REC_B(publish, &s_pub, sizeof s_pub, 0); __real_fsh_est_write(s); }
int __wrap_fsh_cal_push(const cal_sample_t *c);
int __wrap_fsh_cal_push(const cal_sample_t *c)
{
    float f[13];
    memcpy(f, c->acc, 12); memcpy(f + 3, c->gyro, 12); memcpy(f + 6, c->mag, 12); memcpy(f + 9, c->q, 16);
    REC_F(cal, f, 13, c->mag_new, c->running);
    return 0;
}
void __wrap_batt_read(batt_state_t *b);
void __wrap_batt_read(batt_state_t *b)
{
    b->present = 1u; b->cells = 1u;
    b->cell_v = 4.1f - 0.005f * (float)(now_ms() / 1000u);
}
int __wrap_log_q_put(uint8_t src, uint8_t type, const void *p, uint8_t n);
int __wrap_log_q_put(uint8_t src, uint8_t type, const void *p, uint8_t n)
{
    uint8_t b[255];
    memcpy(b, p, n);
    if (type == LR_EST) b[offsetof(log_est_t, cpu_pct)] = 0u;
    REC_B(log, b, n, src, type, n);
    return 0;
}

/* ================================================================ the STATUS frame at the end (counters of the loop) */
static void check_status(void)
{
    uint8_t  frame[128];
    const int n = (int)board_status(frame, sizeof frame);
    char got[300] = "status ", want[2048] = "";
    for (int i = 0; i < n; ++i) sprintf(got + 7 + 2 * i, "%02x", frame[i]);
    if (s_trace)   fprintf(s_trace, "%s\n", got);
    if (s_ref_out) fprintf(s_ref_out, "%s\n", got);
    if (!s_ref_in) return;
    if (fgets(want, sizeof want, s_ref_in)) want[strcspn(want, "\n")] = 0;
    CHECK(n > 0 && strcmp(got, want) == 0, "STATUS\n  %s\n  %s", got, want);
}

/* ================================================================ rates of another board */
static uint8_t  b_wait(uint32_t ms, uint32_t *edge)
{
    static uint32_t last;
    const uint8_t got = bd_wait_irq(ms);
    if (got) last = s_cyccnt;
    *edge = last;
    return got;
}
static uint32_t s_raw_words[2], s_raw_late;
static void     b_raw(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc)
{
    s_raw_words[imu & 1u] += words;
    s_raw_late += (uint32_t)(fifo == NULL || (int32_t)(bd_cycles() - cyc) < 0);
}
static int32_t  b_read(uint8_t *raw, uint16_t n) { return bd_fifo_read(raw, n, 1); }
static int32_t  b_restart(void) { return IMU_OK; }
static uint32_t s_b_feeds;
static void     b_feed(void) { s_b_feeds++; }

/* gyro steps at step_hz, attitude loop and altitude prediction at 240 Hz, flight core at 250 Hz */
static void check_rates(uint32_t step_hz)
{
    static const floop_board_t board = { .now_ms = bd_now_ms, .cycles = bd_cycles, .wait_samples = b_wait,
                                         .fifo_read = b_read, .imu_restart = b_restart, .wdg_feed = b_feed,
                                         .more_events = bd_events, .raw = b_raw };
    static imu_t imu;
    memset(&imu, 0, sizeof imu);
    imu.odr_hz = (float)step_hz; imu.g_per_lsb = 0.488e-3f;
    est_config_t ec;
    app_est_config(&ec);
    ec.mag_map[0] = -1.0f; ec.mag_map[4] = ec.mag_map[8] = 1.0f;    /* as in floop_board.c */
    ec.gyro_per_step = 1u;
    ec.steps_per_acc = (uint8_t)(step_hz / FLOOP_ACC_HZ);
    const floop_cfg_t cfg = { .imu = &imu, .est = &ec, .step_hz = step_hz, .watermark_words = 4u,
                              .cycles_hz = 64000000u, .service_ms = 4u };
    s_odr = step_hz * 0.98;
    s_level_us = 5.0; s_word_us = 6.0; s_event_us = 10.0;           /* SPI, a faster core */
    s_sensor_on = 1u; s_fifo_n = 0u; s_int1 = 0u; s_flag = 0;
    s_next_sample = s_us + 1e6 / s_odr;
    floop_init(&board, &cfg);
    floop_start();
    const double t0 = s_us;
    while (s_us < t0 + 5e6) floop_step();                            /* static calibration, sample clock settled */
    uint32_t n0[K_COUNT];
    memcpy(n0, s_total, sizeof n0);
    const uint32_t feeds = s_b_feeds, raw0 = s_raw_words[0];
    const double t1 = s_us;
    while (s_us < t1 + 2e6) floop_step();
#define RATE(k) ((double)(s_total[K_##k] - n0[K_##k]) / ((s_us - t1) * 1e-6))
    CHECK(fabs(RATE(rate_step) - s_odr) < 4.0, "%u: rate loop %.1f Hz", (unsigned)step_hz, RATE(rate_step));
    CHECK(fabs(RATE(att_step) - 0.98 * FLOOP_ACC_HZ) < 1.0, "%u: attitude loop %.1f Hz", (unsigned)step_hz, RATE(att_step));
    CHECK(fabs(RATE(alt_pred) - 0.98 * FLOOP_ACC_HZ) < 1.0, "%u: altitude %.1f Hz", (unsigned)step_hz, RATE(alt_pred));
    CHECK(RATE(fc) > 190.0 && RATE(fc) < 251.0, "%u: flight core %.1f Hz", (unsigned)step_hz, RATE(fc));
    CHECK(s_b_feeds > feeds, "%u: watchdog fed", (unsigned)step_hz);
    CHECK(fabs((s_raw_words[0] - raw0) / ((s_us - t1) * 1e-6) - 2.0 * s_odr) < 10.0 && !s_raw_late && !s_raw_words[1],
          "%u: every word to the raw record: %.0f/s", (unsigned)step_hz, (s_raw_words[0] - raw0) / ((s_us - t1) * 1e-6));
    CHECK(fabs((double)s_alt_dt * 0.98 * FLOOP_ACC_HZ - 1.0) < 1e-3, "%u: altitude step %g s", (unsigned)step_hz, (double)s_alt_dt);
    CHECK(fabs((double)s_rate_dt * s_odr - 1.0) < 1e-3, "%u: rate step %g s", (unsigned)step_hz, (double)s_rate_dt);
    CHECK(floop_est()->running && fabsf(floop_diag()->odr_hz - (float)s_odr) < 1.0f, "%u: ODR measured %.1f", (unsigned)step_hz,
          (double)floop_diag()->odr_hz);
}

/* ================================================================ a filter that is not a number */
/* disarmed, it starts again by itself, and the height with it. Before, only a restart of the board helped */
static void check_nan(void)
{
    est_t *e = (est_t *)(uintptr_t)floop_est();
    CHECK(e->running, "the estimator runs");
    e->f.R[1] = NAN;
    const double t0 = s_us;
    while (s_us < t0 + 0.02e6) floop_step();
    CHECK(!e->running, "NaN: not used any more");
    while (s_us < t0 + 5e6) floop_step();
    CHECK(e->running && isfinite(e->f.R[1]) && isfinite(s_vert.h) && isfinite(s_vert.vz), "it starts again (running %u, h %f)",
          e->running, (double)s_vert.h);
}

/* ================================================================ main */
/* what the scenario must have reached, whatever the reference says */
static void check_scenario(void)
{
    CHECK(s_sat_calls >= 3u && s_sat_calls <= 6u, "the 4 ms with a saturated accelerometer reach the altitude filter (%u windows)", (unsigned)s_sat_calls);
    for (int k = 0; k < K_COUNT; ++k) CHECK(s_total[k] > 0u, "no %s in the whole run", s_kind[k]);
    CHECK(abs((int)s_total[K_rate_step] - 4 * (int)s_total[K_att_step]) <= 16,
          "4 rate steps per attitude step (%u, %u)", (unsigned)s_total[K_rate_step], (unsigned)s_total[K_att_step]);
}

int main(int argc, char **argv)
{
    const char *path = argc > 2 ? argv[2] : "flight_loop_ref.txt";
    if (argc > 2 && strcmp(argv[1], "--trace") == 0) s_trace = fopen(path, "w");
    else if (argc > 2)                               s_ref_out = fopen(path, "w");
    else                                             s_ref_in = fopen(path, "r");
#ifdef FLOOP_PERF
    if (s_ref_in) fclose(s_ref_in);
    s_ref_in = NULL;
#ifdef FLOOP_PROFILE
    SYST[1] = 1999u;     SYST[2] = 0u; SYST[0] = 7u;                 /* a sample every 1250 instructions */
#else
    SYST[1] = 0xFFFFFFu; SYST[2] = 0u; SYST[0] = 5u;
#endif
#else
    if (!s_trace && !s_ref_out && !s_ref_in) { printf("cannot open %s\n", path); return 1; }
#endif
    if (s_ref_out) {
        fprintf(s_ref_out, "# time, order hash, calls:");
        for (int k = 0; k < K_COUNT; ++k) fprintf(s_ref_out, " %s", s_kind[k]);
        fprintf(s_ref_out, ", then the values of snapshot() in test_flight_loop.c\n");
    }
    s_next_sample = 1e6 / s_odr; s_next_slow = 1e6 / 120.0;
    s_hash = 2166136261u;
    set_time(0.0);
    host_flash_erase();
    board_start();
    if (setjmp(s_end) == 0) board_loop();
    s_next_win = 1e18;                                               /* the compared part is over */
    check_scenario();
#ifdef FLOOP_PERF
    perf_print("est_process", &s_perf_est);          /* attitude filter, height filter, control loops and motors */
    perf_print("fc_service", &s_perf_fc);            /* flight core and outer loop */
    printf("PERF seconds %u failed %d\n", (unsigned)T_END, s_fail);
#ifdef FLOOP_PROFILE
    SYST[0] = 0u;
    extern uint16_t g_perf_bin[0x10000];
    for (unsigned i = 0; i < 0x10000u; ++i) if (g_perf_bin[i]) printf("BIN %x %u\n", i << 4, (unsigned)g_perf_bin[i]);
#endif
    exit(s_fail ? 1 : 0);
#endif
    check_status();
    if (s_trace) fclose(s_trace);
    if (s_ref_out) fclose(s_ref_out);
    if (s_ref_in) fclose(s_ref_in);
    s_trace = NULL;
    check_rates(960u);
    check_rates(1920u);
    check_nan();
    printf("flight loop: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
