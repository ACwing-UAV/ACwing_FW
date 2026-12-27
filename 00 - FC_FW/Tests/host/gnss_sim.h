/**
 * A receiver for the 6-DOF simulation of multi_sim.h (a quad): receiver, estimator, flight core, cascade law and control loop.
 * The drone starts at 41.9 N 12.5 E. The solution is late, its position wanders by about a metre, the accelerometer has a
 * small error, and the heading is the one of a compass: magnetic, and wrong if the test wants it.
 * test_gnss_pos.c (position held) and test_return.c (return to home, distance limit).
 *
 * ASSUMED: the plant, the wind drag, and the errors of the receiver.
 */
#ifndef GNSS_SIM_H
#define GNSS_SIM_H

#include "gnss_pos.h"
#include "multi_sim.h"

#define LAT0 419000000
#define LON0 125000000
#define DECL 0.0717f               /* rad, 4.11 deg: WMM 2025 at that place, middle of 2027 */
#define SENSORS (PV2_S_IMU | PV2_S_BARO | PV2_S_GNSS | PV2_S_MAG_GPS)

static struct {
    gnss_pos_t g;
    uint8_t  on, heading_ok, flow, floor_bad; /* the receiver answers; compass good; an optical flow is there; its quality is low */
    uint32_t late_ms;
    float    hacc, sacc, yaw_err, off[2], voff[2];
    float    walk[2], lean;               /* m; m/s^2 of gravity seen as an acceleration forward: attitude error */
    struct { uint32_t due; gnss_pvt_t s; } line[16];
    unsigned in, out;
    ext_gnss_t last;
    int      n[80], arg[80];
    fc_vert_t v;
} G;

int ext_gnss_read(ext_gnss_t *o) { if (!G.last.count) return 0; *o = G.last; return 1; }
static void on_event(const fc_event_t *e) { if (e->code < 80u) { G.n[e->code]++; G.arg[e->code] = e->arg; } }

static void receiver(void)
{
    if (S.t % 200u == 100u) {
        gnss_pvt_t s; memset(&s, 0, sizeof s);
        for (int k = 0; k < 2; ++k) G.walk[k] += 0.0067f * (17.0f * gauss() - G.walk[k]);     /* 1 m, 30 s */
        const double n = S.pl.p[0] + G.walk[0] + G.off[0], w = S.pl.p[1] + G.walk[1] + G.off[1];
        s.fix_type = GNSS_FIX_3D; s.flags = 1u; s.num_sv = 14u;
        s.lat_e7 = LAT0 + (int32_t)lround(n / 111071.0 * 1e7);           /* m per degree at 41.9 N, WGS84 */
        s.lon_e7 = LON0 - (int32_t)lround(w / 82966.0 * 1e7);
        s.vel_ned_mms[0] = (int32_t)(1000.0f * (S.pl.v[0] + G.voff[0] + 0.08f * gauss()));
        s.vel_ned_mms[1] = (int32_t)(-1000.0f * (S.pl.v[1] + G.voff[1] + 0.08f * gauss()));
        s.h_acc_mm = (uint32_t)(G.hacc * 1000.0f); s.s_acc_mms = (uint32_t)(G.sacc * 1000.0f);
        G.line[G.in % 16u].s = s; G.line[G.in % 16u].due = S.t + G.late_ms; G.in++;
    }
    while (G.out != G.in && G.line[G.out % 16u].due <= S.t) {
        if (G.on) { G.last.pvt = G.line[G.out % 16u].s; G.last.t_ms = S.t; G.last.count++; }
        G.out++;
    }
}

static void sensors(fc_vert_t *v)
{
    v->tof_valid = v->tof_ground = 0u; v->tof_h = 0.0f;
    if (!G.flow || S.pl.p[2] > 4.0f) { v->flow_usable = 0u; v->vel_b[0] = v->vel_b[1] = 0.0f; }
    if (G.floor_bad) v->flow_q = 5u;
    v->yaw += DECL + G.yaw_err;
    const float a = DECL + G.yaw_err, c = cosf(a), s = sinf(a);
    const float f[2] = { S.f[0] + 0.1f + 0.3f * gauss(), S.f[1] - 0.05f + 0.3f * gauss() };
    const float m[2] = { c * f[0] - s * f[1], s * f[0] + c * f[1] };
    const float m2[2] = { m[0] + G.lean * cosf(v->yaw), m[1] + G.lean * sinf(v->yaw) };
    gp_predict(&G.g, m2, 0.004f);
    gp_service(&G.g, v, state().armed, G.heading_ok, S.t);
    G.v = *v;
}

static float s_far, s_x, s_y;                     /* largest distance from (s_x, s_y) since mark() */
static float away(void) { return hypotf(S.pl.p[0] - s_x, S.pl.p[1] - s_y); }
static void mark(void) { s_x = S.pl.p[0]; s_y = S.pl.p[1]; s_far = 0.0f; }
static void go(uint32_t ms) { while (ms--) { if (s_batt) fc_batt_heartbeat(S.t); receiver(); step(); s_far = fmaxf(s_far, away()); } }
static inline float speed(void) { return hypotf(S.pl.v[0], S.pl.v[1]); }

static void start(float wind)
{
    init(ML_QUAD_X, NULL, 4.0f);
    memset(&G, 0, sizeof G); gp_init(&G.g);
    G.on = G.heading_ok = 1u; G.late_ms = 120u; G.hacc = 1.2f; G.sacc = 0.2f;
    s_sensors = sensors; s_on_event = on_event;
    fc_set_sensors(SENSORS);
    set(30, 60.0f);
    S.wind = wind;
    if (s_batt) { const fc_batt_sig_t b = { .present = 1u, .cell_mv = 3900u }; (void)fc_batt_signal(&b); }
    go(4000);
}
static void go_arm(void) { const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 }; cmd(PV2_OP_ARM, m, 2); go(100); CHECK(state().armed, "armed"); }
static void go_up(void)
{
    const uint16_t cm = 300u;
    go_arm(); cmd(PV2_OP_TAKEOFF, &cm, 2); go(9000);
    CHECK(state().in_air && state().autom == PV2_AUTO_NONE, "flying, %.1f m", (double)S.pl.p[2]);
}
static void stick(int fwd, int right) { sticks(0, 0, fwd, right); }

#endif /* GNSS_SIM_H */
