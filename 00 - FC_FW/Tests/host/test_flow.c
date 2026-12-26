/**
 * Optical flow from the raw counts of the PMW3901 to the ground speed (app/flow_tof.c), and the position hold on top.
 *
 * The camera here is geometry only: the ground point on the optical axis at one sample is seen, one sample later, at an
 * angle; the angle divided by the true size of a count gives the counts. Nothing is shared with flow_tof.c, neither the
 * scale nor the signs of the rotation. Frames as in the firmware: body x forward, y left, z up.
 */
#include "flow_tof.h"
#include "ext_sens.h"
#include "params.h"
#include "pos_ctrl.h"
#include "proto_v2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define G0      9.80665f
#define DEG     0.0174533f
#define CF_RAD  (0.71674f / 35.0f * 0.1f)   /* rad per count as the Crazyflie firmware has it */

/* ---- the queue of the ExtTask */
static ext_sample_t s_q[8];
static int s_n;
int ext_take(ext_sample_t *x) { if (!s_n) return 0; *x = s_q[0]; memmove(s_q, s_q + 1, sizeof s_q[0] * (size_t)--s_n); return 1; }
uint16_t ext_sensors(void) { return PV2_S_TOF | PV2_S_FLOW; }

/* ---- a drone without yaw: position (x forward, y left), height, pitch + nose down, roll + right wing down */
typedef struct {
    double p[2], h, roll, pitch;
    double axis[2]; double p_old[2], h_old; int have;      /* ground point of the axis at the last sample */
    double rest[2], count_rad;                             /* counts not given yet, true size of a count   */
    float  om_old[2];
    uint32_t t;
    flow_tof_t f; alt_est_t alt;
} cam_t;

static void to_body(const cam_t *c, const double w[3], double b[3])        /* R = Ry(pitch) Rx(roll), transposed */
{
    const double cp = cos(c->pitch), sp = sin(c->pitch), cr = cos(c->roll), sr = sin(c->roll);
    const double x = cp * w[0] - sp * w[2], z = sp * w[0] + cp * w[2];
    b[0] = x; b[1] = cr * w[1] + sr * z; b[2] = -sr * w[1] + cr * z;
}
static void axis_on_ground(cam_t *c)
{
    const double cp = cos(c->pitch), sp = sin(c->pitch), cr = cos(c->roll), sr = sin(c->roll);
    const double d[3] = { -sp * cr, sr, -cp * cr };                       /* -z of the body in the world          */
    c->axis[0] = c->p[0] + d[0] * c->h / -d[2]; c->axis[1] = c->p[1] + d[1] * c->h / -d[2];
}
/* 10 ms later: the counts since the last sample, then the firmware */
static void sample(cam_t *c, const float omega[3])
{
    c->t += 10u;
    if (c->have) {
        const double w[3] = { c->axis[0] - c->p[0], c->axis[1] - c->p[1], -c->h };
        double b[3]; to_body(c, w, b);
        const double fwd = -atan2(b[0], -b[2]), left = -atan2(b[1], -b[2]);   /* the floor goes back when the drone goes on */
        c->rest[0] += fwd / c->count_rad; c->rest[1] += left / c->count_rad;
        ext_sample_t x; memset(&x, 0, sizeof x);
        x.kind = EXT_FLOW; x.status = 1u; x.squal = 90u; x.dt_s = 0.01f; x.t_ms = c->t;
        x.dy = (int16_t)lround(c->rest[0]); x.dx = (int16_t)lround(c->rest[1]);
        c->rest[0] -= x.dy; c->rest[1] -= x.dx;
        s_q[s_n++] = x;
    }
    if (c->t % 20u == 0u) {
        ext_sample_t x; memset(&x, 0, sizeof x);
        x.kind = EXT_TOF; x.t_ms = c->t;
        x.tof_mm = (uint16_t)lround(1000.0 * (c->h / (cos(c->pitch) * cos(c->roll)) + 0.0113));
        s_q[s_n++] = x;
    }
    axis_on_ground(c); c->have = 1;
    ext_sample_t q;
    while (ext_take(&q)) ftof_sample(&c->f, &c->alt, &q, c->t, (float)(cos(c->pitch) * cos(c->roll)), omega);
    ftof_silence(&c->f, c->t);
}
static void cam_init(cam_t *c, double h, double count_rad)
{
    memset(c, 0, sizeof *c); s_n = 0;
    c->h = h; c->count_rad = count_rad;
    alt_est_cfg_t cfg; alt_est_default_cfg(&cfg); alt_est_init(&c->alt, &cfg);
    ftof_init(&c->f);
    params_defaults();
}
static const float k_still[3] = { 0, 0, 0 };

/* ------------------------------------------------------------ the size of a count */
static void test_slide(void)
{
    static const double hs[] = { 0.3, 1.0, 2.0 };
    /* the smallest of the four is stable up to 1 m only: at 2 m it needs flowScale */
    for (int i = 0; i < 3; ++i) for (int ax = 0; ax < 2; ++ax) for (int s = -1; s < 2; s += 2) {
        cam_t c; cam_init(&c, hs[i], CF_RAD);
        for (int k = 0; k < 200; ++k) { if (k >= 100) c.p[ax] += s * 0.5 * 0.01; sample(&c, k_still); }
        CHECK(fabsf(c.f.v[ax] - (float)s * 0.5f) < 0.04f && fabsf(c.f.v[!ax]) < 0.02f, "h %.1f m, axis %d: 0.5 m/s read as %.2f / %.2f", hs[i], ax, c.f.v[0], c.f.v[1]);
        CHECK(fabsf(c.f.dist[ax] - (float)s * 0.5f) < 0.03f, "h %.1f m: slid 0.50 m, measured %.2f", hs[i], c.f.dist[ax]);
    }
    /* another sensor, a count 27 % larger (as PX4 has it): flowScale corrects it */
    cam_t c; cam_init(&c, 1.0, 1.0 / 385.0);
    uint8_t why; CHECK(params_set(109, (float)(1.0 / 385.0 / CF_RAD), &why) == PV2_ACK_OK, "flowScale");
    for (int k = 0; k < 200; ++k) { if (k >= 100) c.p[0] += 0.005; sample(&c, k_still); }
    CHECK(fabsf(c.f.dist[0] - 0.5f) < 0.03f, "flowScale: slid 0.50 m, measured %.2f", c.f.dist[0]);
    CHECK(params_set(109, 0.1f, &why) == PV2_ACK_INVALID, "range");
    params_defaults();
}

/* ------------------------------------------------------------ tilting in place is not a movement */
static void test_rock(void)
{
    for (int ax = 0; ax < 2; ++ax) {
        cam_t c; cam_init(&c, 1.0, CF_RAD);
        float worst = 0.0f, om_old = 0.0f;
        for (int k = 0; k < 400; ++k) {
            const double w = 6.2832, t = k * 0.01, a = 15.0 * DEG * sin(w * t);
            const float om = (float)(15.0 * DEG * w * cos(w * t));
            if (ax) c.roll = a; else c.pitch = a;
            const float o[3] = { ax ? om_old : 0.0f, ax ? 0.0f : om_old, 0.0f };   /* the gyro and the camera are 10 ms apart */
            sample(&c, o); om_old = om;
            if (k > 50) { worst = fmaxf(worst, fmaxf(fabsf(c.f.v[0]), fabsf(c.f.v[1]))); }
        }
        CHECK(worst < 0.25f, "%s +-15 deg at 1 Hz in place, 1 m high: %.2f m/s read", ax ? "roll" : "pitch", worst);
    }
}

/* ------------------------------------------------------------ position hold on the counts */
static void hold(double h, double count_rad, float gust)
{
    cam_t c; cam_init(&c, h, count_rad);
    pc_gains_t g; pc_gains_default(&g);
    pos_ctrl_t pc; pc_init(&pc, &g);
    double v[2] = { 0, 0 }; float far_ = 0.0f, late = 0.0f, tilt = 0.0f, r = 0, p = 0;
    const float tau = 0.17f;
    for (int k = 0; k < 3000; ++k) {                                      /* 5 ms steps, 15 s */
        const float dr = (r - (float)c.roll) / tau, dp = (p - (float)c.pitch) / tau;
        c.roll += dr * 0.005; c.pitch += dp * 0.005;
        const double wind = (k > 600 && k < 800) ? gust : 0.0;
        v[0] += (G0 * tan(c.pitch) - 0.3 * v[0] + wind) * 0.005;
        v[1] += (-G0 * tan(c.roll) - 0.3 * v[1] + 0.5 * wind) * 0.005;
        c.p[0] += v[0] * 0.005; c.p[1] += v[1] * 0.005;
        if (k % 2) { const float o[3] = { dr, dp, 0.0f }; sample(&c, o); }
        const pc_in_t in = { { c.f.v[0], c.f.v[1] }, 0.0f, 0.0f, 0.0f, 2.0f, 30.0f * DEG, 0.005f };
        pc_step(&pc, &in, &r, &p);
        const float d = (float)hypot(c.p[0], c.p[1]);
        if (d > far_) far_ = d;
        if (k > 2400) { late = fmaxf(late, (float)hypot(v[0], v[1])); tilt = fmaxf(tilt, hypotf(r, p)); }
    }
    printf("  hold at %.1f m, count %.5f rad: %.2f m away, at the end %.2f m/s, %.1f deg asked\n", h, count_rad, far_, late, tilt / DEG);
    CHECK(far_ < 1.0f && late < 0.1f && tilt < 4.0f * DEG, "hold at %.1f m, count %.5f rad: %.2f m, %.2f m/s, %.1f deg", h, count_rad, far_, late, tilt / DEG);
}

int main(void)
{
    static const double hs[] = { 0.5, 1.0, 2.0 };
    static const double rad[] = { 0.00166, CF_RAD, 0.0026, 0.00126 };     /* INAV, Crazyflie, PX4, ArduPilot */
    test_slide();
    test_rock();
    for (int i = 0; i < 3; ++i) for (int j = 0; j < ((i < 2) ? 4 : 3); ++j) hold(hs[i], rad[j], 1.0f);
    printf("flow: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
