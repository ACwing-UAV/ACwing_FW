/**
 * Heading without the magnetometer from ARM to DISARM (HANDOVER_INDOOR F9): the estimator pipeline with the production
 * configuration on simulated IMU data, and the position hold with a heading that is wrong.
 *
 * The field is turned by iron (the drone on a steel table, or flying past one) with an offset vector in the world.
 */
#include "est_pipeline.h"
#include "est_config.h"
#include "pos_ctrl.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define DT    (1.0 / 960.0)
#define D2R   0.017453292519943295
#define PI2   6.283185307179586

static uint64_t s_rng;
static double urand(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) / 9007199254740992.0; }
static double grand(void) { double s = 0; for (int i = 0; i < 4; ++i) s += urand(); return (s - 2.0) * 1.732; }

/* ------------------------------------------------------------ estimator in flight */
typedef struct {
    est_t  e;
    double R[9], t, next_mag;     /* body -> world, s                 */
    double bias[3], iron[3];      /* rad/s; uT, world                 */
    double wz;                    /* rad/s, extra slow turn at rest   */
} sim_t;

static void dexp(const double w[3], double R[9])
{
    const double th = sqrt(w[0]*w[0] + w[1]*w[1] + w[2]*w[2]);
    double a = 1.0, b = 0.5;
    if (th > 1e-9) { a = sin(th) / th; b = (1.0 - cos(th)) / (th * th); }
    const double K[9] = { 0, -w[2], w[1], w[2], 0, -w[0], -w[1], w[0], 0 };
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) {
        double s = 0; for (int k = 0; k < 3; ++k) s += K[3*r+k] * K[3*k+c];
        R[3*r+c] = (r == c) + a * K[3*r+c] + b * s;
    }
}
static void turn(sim_t *s, const double w[3])
{
    const double d[3] = { w[0]*DT, w[1]*DT, w[2]*DT };
    double E[9], N[9];
    dexp(d, E);
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { double x = 0; for (int k = 0; k < 3; ++k) x += s->R[3*r+k] * E[3*k+c]; N[3*r+c] = x; }
    memcpy(s->R, N, sizeof N);
}

static void run(sim_t *s, double T, int flying)
{
    for (const double te = s->t + T; s->t < te; s->t += DT) {
        double w[3] = { 0, 0, s->wz };
        if (flying) {                                       /* manoeuvres, tilt within about 30 deg */
            w[0] = 1.2 * sin(PI2 * 0.5 * s->t) - 1.5 * s->R[7];
            w[1] = 1.0 * sin(PI2 * 0.37 * s->t + 1.0) + 1.5 * s->R[6];
            w[2] = 0.8 * sin(PI2 * 0.05 * s->t);
        }
        imu_event_t ev[3]; int n = 0;
        ev[n].type = IMU_EV_GYRO; for (int i = 0; i < 3; ++i) ev[n].v[i] = (float)(w[i] + s->bias[i] + 0.003 * grand());
        n++;
        ev[n].type = IMU_EV_ACC;  for (int i = 0; i < 3; ++i) ev[n].v[i] = (float)(s->R[6+i] + (flying ? 0.03 : 0.002) * grand());
        n++;
        if (s->t >= s->next_mag) {
            s->next_mag += 0.01;
            const double m[3] = { 25.4 + s->iron[0], s->iron[1], -40.7 + s->iron[2] };
            ev[n].type = IMU_EV_MAG;
            for (int i = 0; i < 3; ++i) ev[n].v[i] = (float)(s->R[i]*m[0] + s->R[3+i]*m[1] + s->R[6+i]*m[2] + 0.15 * grand());
            n++;
        }
        est_process(&s->e, ev, (size_t)n, (float)DT);
        turn(s, w);
    }
}

static void start(sim_t *s)                                 /* powered on at rest, 20 s */
{
    memset(s, 0, sizeof *s); s_rng = 88172645463325252ull;
    est_config_t c; app_est_config(&c);
    const float I3[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    memcpy(c.mag_map, I3, sizeof I3);
    est_init(&s->e, &c, NULL, NULL, NULL);
    const double w[3] = { 0.03, -0.02, 0.5 };
    dexp(w, s->R);
    s->bias[0] = 0.5 * D2R; s->bias[1] = -0.3 * D2R; s->bias[2] = 0.4 * D2R;
    run(s, 20.0, 0);
    CHECK(s->e.running, "running");
}

static void iron(sim_t *s, int on) { s->iron[0] = on ? -20.0 : 0.0; s->iron[1] = on ? 20.0 : 0.0; }     /* heading off by 75 deg */

/* degrees: heading error, tilt error, 1 sigma of the heading; deg/s: gyro bias z error */
typedef struct { double yaw, tilt, sigma, bz; } err_t;
static err_t err(const sim_t *s)
{
    double E[9];
    for (int r = 0; r < 3; ++r) for (int c = 0; c < 3; ++c) { double x = 0; for (int k = 0; k < 3; ++k) x += (double)s->e.f.R[3*r+k] * s->R[3*c+k]; E[3*r+c] = x; }
    err_t o; double p = 0;
    for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) p += (double)s->e.f.R[6+i] * s->e.f.R[6+j] * s->e.f.P[IEKF_NX*i + j];
    o.yaw = atan2(E[3] - E[1], E[0] + E[4]) / D2R;
    o.tilt = atan2(sqrt(E[2]*E[2] + E[5]*E[5]), E[8]) / D2R;
    o.sigma = sqrt(p) / D2R;
    o.bz = (s->e.f.b[2] - s->bias[2]) / D2R;
    return o;
}
static void show(const char *n, err_t e) { printf("  %-44s heading %7.2f deg (sigma %5.2f), tilt %5.2f deg, gyro bias z %6.3f deg/s\n", n, e.yaw, e.sigma, e.tilt, e.bz); }

static void test_flight(void)
{
    static sim_t s;
    /* 10 min on the gyro with iron everywhere in flight, then DISARM */
    start(&s);
    est_mag_hold(&s.e, 1);
    iron(&s, 1); run(&s, 600.0, 1); iron(&s, 0);
    err_t e = err(&s); show("10 min armed, iron in flight", e);
    CHECK(fabs(e.yaw) < 30.0 && e.tilt < 1.0 && fabs(e.bz) < 0.1, "10 min: heading %.1f, tilt %.2f", e.yaw, e.tilt);
    CHECK(e.sigma > 5.0 && fabs(e.yaw) < 3.0 * e.sigma, "the covariance knows it (sigma %.1f deg)", e.sigma);
    CHECK(s.e.f.lockouts == 0, "no lockout");
    est_mag_hold(&s.e, 0);
    double worst = 0.0;
    for (int k = 0; k < 100; ++k) { run(&s, 0.01, 0); const double t = err(&s).tilt; if (t > worst) worst = t; }
    e = err(&s); show("1 s after DISARM", e);
    CHECK(fabs(e.yaw) < 1.0 && worst < 0.5 && fabs(e.bz) < 0.2 && e.sigma < 0.5, "heading of the compass again (%.2f deg), tilt kept (worst %.2f)", e.yaw, worst);

    /* the same iron with the magnetometer fused, as outdoors */
    start(&s); iron(&s, 1); run(&s, 60.0, 1);
    e = err(&s); show("1 min armed, iron, magnetometer fused", e);
    CHECK(fabs(e.yaw) > 45.0, "fused: the heading follows the iron (%.1f deg)", e.yaw);

    /* a real change of the bias in flight is not seen: 0.05 deg/s is 3 deg per minute */
    start(&s); est_mag_hold(&s.e, 1); s.bias[2] += 0.05 * D2R; run(&s, 60.0, 1);
    e = err(&s); CHECK(fabs(fabs(e.yaw) - 3.0) < 1.5, "bias drift goes into the heading (%.1f deg)", e.yaw);
}

static void test_arming(void)
{
    static sim_t s; err_t e, a;
    /* set down on a steel table t s before the arming: the wrong heading stays, but it does not turn */
    static const double t[] = { 2.0, 10.0, 60.0 };
    for (int k = 0; k < 3; ++k) {
        start(&s); iron(&s, 1); run(&s, t[k], 0);
        a = err(&s); show("on a steel table, at ARM", a);
        est_mag_hold(&s.e, 1); iron(&s, 0);
        CHECK(fabs(err(&s).bz) < 0.05, "ARM at rest: gyro bias measured (%.3f, was %.2f deg/s)", err(&s).bz, a.bz);
        run(&s, 60.0, 1); e = err(&s); show("  60 s later", e);
        CHECK(fabs(e.yaw - a.yaw) < 2.0 && e.tilt < 1.0, "the wrong heading is constant (%.1f -> %.1f deg)", a.yaw, e.yaw);
        est_mag_hold(&s.e, 0); run(&s, 1.0, 0);
        CHECK(fabs(err(&s).yaw) < 1.0, "right after DISARM (%.2f)", err(&s).yaw);
    }
    /* not at rest for 1 s: the bias of the filter is kept */
    start(&s); run(&s, 3.0, 1); run(&s, 0.9, 0);
    float b = s.e.f.b[2]; est_mag_hold(&s.e, 1); CHECK(s.e.f.b[2] == b, "0.9 s at rest: bias kept");
    start(&s); run(&s, 3.0, 1); run(&s, 1.2, 0);
    b = s.e.f.b[2]; est_mag_hold(&s.e, 1); CHECK(s.e.f.b[2] != b, "1.2 s at rest: bias measured");
    /* a second call changes nothing, and nothing happens before the filter runs */
    b = s.e.f.b[2]; s.bias[2] += 0.2 * D2R; run(&s, 5.0, 0); est_mag_hold(&s.e, 1); CHECK(fabsf(s.e.f.b[2] - b) < 5e-4f, "once per arming");
    /* held in the hand, turning back and forth by 1 deg/s: below the stillness limit, but not at rest */
    start(&s);
    for (int k = 0; k < 40; ++k) { s.wz = ((k / 2) & 1) ? 1.0 * D2R : -1.0 * D2R; run(&s, 0.25, 0); }
    b = s.e.f.b[2]; est_mag_hold(&s.e, 1); CHECK(s.e.f.b[2] == b, "in the hand: bias kept");
    /* the static calibration of the start does not depend on it */
    static est_t n; est_config_t c; app_est_config(&c); est_init(&n, &c, NULL, NULL, NULL);
    est_mag_hold(&n, 1);
    CHECK(!n.running && n.mag_hold, "before the start: only the flag");
}

/* ------------------------------------------------------------ position hold with a wrong heading */
/* the drone does not turn; the estimated heading is wrong by `off`, drifts by `drift` and swings by `swing` (what iron
 * does when the magnetometer is fused). Returns the worst distance from the point, m */
static double hold(double off, double drift, double swing, float stick, double p_end[2])
{
    pos_ctrl_t c; pc_gains_t g; pc_gains_default(&g); pc_init(&c, &g);
    double p[2] = { 0, 0 }, v[2] = { 0, 0 }, roll = 0, pitch = 0, worst = 0;
    const double wind[2] = { 0.3, 0.8 }, dt = 0.004;
    for (int k = 0; k < 10000; ++k) {
        const double t = k * dt;
        const double y = off + drift * t + ((t > 20.0) ? swing * 0.5 * (1.0 - cos(PI2 * 0.25 * (t - 20.0))) : 0.0);
        pc_in_t in; memset(&in, 0, sizeof in);
        in.vel_b[0] = (float)v[0]; in.vel_b[1] = (float)v[1]; in.yaw = (float)(y * D2R);
        in.stick_fwd = (t < 2.0) ? stick : 0.0f; in.v_max = 2.0f; in.tilt_max = 0.5f; in.dt = (float)dt;
        float r, q; pc_step(&c, &in, &r, &q);
        roll += (r - roll) * dt / 0.17; pitch += (q - pitch) * dt / 0.17;
        const double a[2] = { 9.80665 * tan(pitch), -9.80665 * tan(roll) };
        for (int i = 0; i < 2; ++i) { v[i] += (a[i] - 0.3 * v[i] + wind[i]) * dt; p[i] += v[i] * dt; }
        if (t > 15.0) { static double q0[2]; if (k == (int)(15.0 / dt) + 1) { q0[0] = p[0]; q0[1] = p[1]; } const double d = hypot(p[0] - q0[0], p[1] - q0[1]); if (d > worst) worst = d; }
    }
    p_end[0] = p[0]; p_end[1] = p[1];
    return worst;
}

static void test_position(void)
{
    double a[2], b[2];
    const double w0 = hold(0, 0, 0, 0.5f, a);
    for (int k = 1; k < 4; ++k) {
        const double w = hold(k * 75.0, 0, 0, 0.5f, b);
        CHECK(fabs(w - w0) < 0.01 && hypot(a[0] - b[0], a[1] - b[1]) < 0.02, "heading wrong by %d deg: the same flight (%.3f m apart)", k * 75, hypot(a[0] - b[0], a[1] - b[1]));
    }
    const double d = hold(75.0, 0.1, 0, 0.5f, b), f = hold(0, 0, 75.0, 0.5f, b);
    printf("  position hold in a wind: right heading %.3f m, wrong by 75 deg and drifting 0.1 deg/s %.3f m, swinging by 75 deg in 2 s (iron, magnetometer fused) %.3f m\n", w0, d, f);
    CHECK(d < 0.05, "drifting heading: holds (%.3f m)", d);
    CHECK(f > 5.0 * d, "a heading that swings moves the drone (%.3f m)", f);
}

int main(void)
{
    test_flight();
    test_arming();
    test_position();
    printf("heading: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
