/**
 * Position from the GNSS, in the loop: receiver, estimator, flight core, cascade law and control loop on the 6-DOF plant
 * of multi_sim.h (a quad). The drone starts at 41.9 N 12.5 E. The solution is late, its position wanders by about a
 * metre, the accelerometer has a small error, and the heading is the one of a compass: magnetic, and wrong if the test
 * wants it. gnss_pos_test -v prints the runs.
 *
 * ASSUMED: the plant, the wind drag, and the errors of the receiver.
 */
#include "declination.h"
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
static void go(uint32_t ms) { while (ms--) { receiver(); step(); s_far = fmaxf(s_far, away()); } }
static float speed(void) { return hypotf(S.pl.v[0], S.pl.v[1]); }

static void start(float wind)
{
    init(ML_QUAD_X, NULL, 4.0f);
    memset(&G, 0, sizeof G); gp_init(&G.g);
    G.on = G.heading_ok = 1u; G.late_ms = 120u; G.hacc = 1.2f; G.sacc = 0.2f;
    s_sensors = sensors; s_on_event = on_event;
    fc_set_sensors(SENSORS);
    set(30, 60.0f);
    S.wind = wind;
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

/* ------------------------------------------------------------ the parts */
static void test_parts(void)
{
    CHECK(fabsf(declination(41.9f, 12.5f) - DECL) < 0.005f, "Rome %.4f", (double)declination(41.9f, 12.5f));
    CHECK(fabsf(declination(-33.9f, 151.2f) - 0.2243f) < 0.01f, "Sydney %.4f", (double)declination(-33.9f, 151.2f));
    CHECK(fabsf(declination(10.0f, 179.999f) - declination(10.0f, -179.999f)) < 1e-3f, "no step at 180 deg");
    CHECK(isfinite(declination(90.0f, 180.0f)) && isfinite(declination(-90.0f, -180.0f)), "poles");

    /* across 180 deg, both ways, and at the other side of the world */
    static const int32_t lon[][2] = { { 1799999000, -1799999000 }, { -1799999000, 1799999000 }, { 1000, -1000 }, { 1799999000, 1799998000 } };
    static const float west[] = { -22.264f, 22.264f, 22.264f, 11.132f };
    for (int i = 0; i < 4; ++i) {
        pos_est_t e; pe_init(&e); gnss_pvt_t s; memset(&s, 0, sizeof s);
        s.fix_type = GNSS_FIX_3D; s.flags = 1u; s.num_sv = 14u; s.h_acc_mm = 1000u; s.s_acc_mms = 200u;
        s.lon_e7 = lon[i][0]; pe_gnss(&e, &s, 0.0f, 1u); s.lon_e7 = lon[i][1]; pe_gnss(&e, &s, 0.0f, 1u);
        CHECK(fabsf(e.z[1] - west[i]) < 0.01f, "longitude %d: %.3f m", i, (double)e.z[1]);
    }

    /* a heading error, on a drone that changes its speed */
    static const float err[] = { 0.0f, 0.3f, -0.5f, 0.9f, -1.6f, 3.0f };
    for (int i = 0; i < 6; ++i) {
        heading_watch_t w; hw_reset(&w); uint8_t bad = 0;
        for (int k = 0; k < 60; ++k) {
            const float t = 0.2f * (float)k, z[2] = { 2.0f * sinf(t), 1.0f * sinf(0.7f * t) }, c = cosf(err[i]), s = sinf(err[i]);
            const float u[2] = { c * z[0] - s * z[1] + 0.1f * t, s * z[0] + c * z[1] };
            bad = hw_step(&w, z, u);
        }
        CHECK(fabsf(hw_error(&w) - err[i]) < 0.15f && bad == (fabsf(err[i]) > HW_LIMIT), "heading error %.1f seen as %.2f", (double)err[i], (double)hw_error(&w));
    }
    heading_watch_t w; hw_reset(&w);
    for (int k = 0; k < 3000; ++k) { const float z[2] = { 0.12f * gauss(), 0.12f * gauss() }, u[2] = { 0.05f * (float)k, 0.1f * gauss() }; (void)hw_step(&w, z, u); }
    CHECK(!w.bad && hw_error(&w) == 0.0f, "still: nothing to say");
}

/* ------------------------------------------------------------ the point is held */
static void test_hold(void)
{
    static const float wind[] = { 0.0f, 5.0f, 9.0f };
    for (int i = 0; i < 3; ++i) {
        start(wind[i]); CHECK(state().gnss_ok, "position before the arming");
        go_arm(); CHECK(state().home_set && G.n[PV2_E_HOME_SET] == 1, "home at the arming");
        mark(); go_up();
        CHECK(state().mode == PV2_MODE_POS_HOLD, "POS_HOLD after the take-off");
        const float up = s_far; mark(); go(40000);
        if (s_verbose) printf("  wind %.0f m/s: %.1f m away in the take-off, %.1f m in 40 s, tilt %.0f deg\n", (double)wind[i], (double)up, (double)s_far, (double)S.tilt_max);
        CHECK(up < 4.0f && s_far < 3.5f, "wind %.0f: %.1f m, %.1f m", (double)wind[i], (double)up, (double)s_far);
        CHECK(state().home_dist_m <= 5u, "home at %u m", state().home_dist_m);
        mark(); cmd(PV2_OP_LAND, NULL, 0); go(12000);
        CHECK(!state().in_air && s_far < 3.0f && G.n[PV2_E_LANDED] == 1, "landed %.1f m away", (double)s_far);
    }
}

static void test_pilot(void)
{
    start(4.0f); go_up(); stick(600, 0); go(8000);
    const float v = speed(); CHECK(v > 3.5f && v < 6.0f, "60 %% stick: %.1f m/s", (double)v);
    const uint16_t brg = state().home_bearing_cdeg, d = state().home_dist_m;
    CHECK(fabsf((float)d - hypotf(S.pl.p[0], S.pl.p[1])) < 4.0f, "home at %u m", d);
    CHECK(brg > 17500u && brg < 18900u, "home is behind, south: %u", brg);      /* the nose is at 0 true: DECL on the compass */
    mark(); stick(0, 0); go(3000); const float brake = s_far; mark(); go(15000);
    if (s_verbose) printf("  %.1f m/s, stopped in %.1f m, then %.1f m\n", (double)v, (double)brake, (double)s_far);
    CHECK(brake < 9.0f && s_far < 3.5f, "braked in %.1f m, then %.1f m", (double)brake, (double)s_far);
    stick(0, 800); go(3000); stick(0, 0); go(3000);
    CHECK(S.pl.p[1] < -4.0f, "right is east: %.1f", (double)S.pl.p[1]);
}

/* the app is gone: hover, then the landing, both on the point */
static void test_app_gone(void)
{
    start(6.0f); go_up(); mark();
    S.app_gone = 1u;
    for (int i = 0; i < 25000 && state().in_air; ++i) go(1);
    CHECK(!state().in_air && s_far < 3.5f, "silent app: landed %.1f m away", (double)s_far);
}

/* ------------------------------------------------------------ solutions that are late, wrong or missing */
static void test_bad_solutions(void)
{
    static const uint32_t late[] = { 20u, 120u, 250u, 400u };
    for (int i = 0; i < 4; ++i) {
        start(5.0f); G.late_ms = late[i]; go_up(); mark(); go(20000); stick(700, 0); go(5000); stick(0, 0); go(3000); const float a = s_far; mark(); go(12000);
        if (s_verbose) printf("  %3u ms late: %.1f m after the flight (%.1f)\n", (unsigned)late[i], (double)s_far, (double)a);
        CHECK(s_far < 4.0f && state().mode == PV2_MODE_POS_HOLD, "%u ms late: %.1f m", (unsigned)late[i], (double)s_far);
    }
    /* two wrong solutions; then the position stays 40 m away */
    start(3.0f); go_up(); mark(); G.off[0] = 40.0f; go(400); G.off[0] = 0.0f; go(5000);
    CHECK(s_far < 3.0f && !G.n[PV2_E_GPS_LOST], "two wrong solutions: %.1f m", (double)s_far);
    mark(); G.off[0] = 40.0f; go(20000);
    CHECK(s_far < 5.0f && state().mode == PV2_MODE_POS_HOLD, "position 40 m away for good: the drone moved %.1f m", (double)s_far);
    mark(); G.voff[1] = 6.0f; go(600); G.voff[1] = 0.0f; go(5000); CHECK(s_far < 5.0f, "wrong velocity for 0.6 s: %.1f m", (double)s_far);
}

static void test_lost(void)
{
    for (int act = 0; act < 3; ++act) for (int flow = 0; flow < 2; ++flow) {
        start(2.0f); set(13, (float)act); G.flow = (uint8_t)flow; if (flow) fc_set_sensors(SENSORS | PV2_S_FLOW);
        go_up(); CHECK(state().mode == PV2_MODE_POS_HOLD, "POS_HOLD"); mark();
        const uint32_t t = S.t; G.on = 0u; while (!G.n[PV2_E_GPS_LOST] && S.t < t + 5000u) go(1);
        CHECK(S.t - t < 2000u && (state().failsafe & PV2_FS_GPS), "seen after %u ms", (unsigned)(S.t - t));
        go(1000);
        const uint8_t want = (act == 0 && flow) ? PV2_MODE_POS_HOLD : PV2_MODE_ALT_HOLD;
        if (act == 2) CHECK(state().autom == PV2_AUTO_LAND, "lands");
        else CHECK(state().mode == want && state().autom == PV2_AUTO_NONE, "action %d, flow %d: mode %u", act, flow, state().mode);
        if (act == 0 && flow) { go(10000); CHECK(s_far < 2.5f, "on with the flow: %.1f m", (double)s_far); }
        if (act == 2) { go(15000); CHECK(S.record == FR_GPS || !S.disarmed, "reason"); go(8000); CHECK(S.disarmed && S.record == FR_GPS, "reason %d", S.record); continue; }
        G.on = 1u; go(3000); CHECK(!(state().failsafe & PV2_FS_GPS) && G.n[PV2_E_GPS_LOST] == 1 && state().gnss_ok, "back");
        fc_res_t a; while (fc_take_result(&a)) { }
        mode(PV2_MODE_POS_HOLD); go(100); CHECK(state().mode == PV2_MODE_POS_HOLD, "POS_HOLD again");
        mark(); go(15000); CHECK(s_far < 3.5f, "held again: %.1f m", (double)s_far);
    }
    /* bad accuracy is a loss too; a short one is not */
    start(0.0f); go_up(); G.hacc = 4.0f; go(5000); CHECK(state().gnss_ok, "4 m: still good in flight");
    G.sacc = 1.5f; go(800); G.sacc = 0.2f; G.hacc = 1.0f; go(3000); CHECK(!G.n[PV2_E_GPS_LOST], "0.8 s");
    G.hacc = 9.0f; go(3000); CHECK(G.n[PV2_E_GPS_LOST] == 1 && !state().gnss_ok && state().home_dist_m == 0xFFFFu, "9 m");
}

/* ------------------------------------------------------------ the compass is wrong */
static void test_heading(void)
{
    static const float deg[] = { 15, -25, 45, -60, 90, 135, 180 };
    for (int i = 0; i < 7; ++i) for (int w = 0; w < 2; ++w) {
        start(w ? 6.0f : 0.0f); G.yaw_err = deg[i] * DEG; go_up(); mark();
        const uint32_t t = S.t; while (!G.n[PV2_E_GPS_LOST] && S.t < t + 60000u) go(1);
        const int lost = G.n[PV2_E_GPS_LOST];
        if (s_verbose) printf("  compass %+4.0f deg, wind %d: %4.1f s, %5.1f m away, %4.1f m/s, lost %d (%d), error seen %.0f deg\n", (double)deg[i], w ? 6 : 0, (double)(S.t - t) * 1e-3, (double)s_far, (double)speed(), lost, G.arg[PV2_E_GPS_LOST], (double)(hw_error(&G.g.w) / DEG));
        if (fabsf(deg[i]) <= 25.0f) CHECK(!lost && s_far < 5.0f, "%.0f deg: held, %.1f m", (double)deg[i], (double)s_far);
        if (fabsf(deg[i]) >= 60.0f && lost) CHECK(G.arg[PV2_E_GPS_LOST] == PV2_GPS_LOST_HEADING && !state().gnss_ok, "%.0f deg: seen", (double)deg[i]);
    }
}

/* a good compass is never called wrong: hard flying, gusts, 1.5 deg of error in the attitude */
static void test_heading_good(void)
{
    for (int run = 0; run < 6; ++run) {
        start(3.0f); srand((unsigned)run + 20u); G.yaw_err = (run % 3 - 1) * 12.0f * DEG; G.lean = 0.26f; go_up();
        float worst = 0.0f;
        for (int i = 0; i < 80; ++i) {
            sticks(0, (rand() % 3 - 1) * 500, (rand() % 5 - 2) * 500, (rand() % 5 - 2) * 500); S.wind = 3.0f + 2.0f * gauss();
            go(300u + (uint32_t)(rand() % 1500)); worst = fmaxf(worst, fabsf(hw_error(&G.g.w)));
        }
        if (s_verbose) printf("  hard flying, compass %+3.0f deg: error seen up to %.0f deg\n", (double)(G.yaw_err / DEG), (double)(worst / DEG));
        CHECK(!G.n[PV2_E_GPS_LOST], "a good heading called wrong (%.0f deg)", (double)(worst / DEG));
        mark(); S.wind = 3.0f; stick(0, 0); go(3000); mark(); go(8000); CHECK(s_far < 4.0f, "then held: %.1f m", (double)s_far);
    }
}

/* ------------------------------------------------------------ home, arming, room */
static void test_home(void)
{
    /* no solution at the arming, then one before the lift-off */
    start(0.0f); G.on = 0u; go(3000); CHECK(!state().gnss_ok, "no position"); go_arm(); CHECK(!state().home_set, "no home");
    G.on = 1u; go(2000); CHECK(state().home_set, "home before the lift-off");
    /* in the air: none */
    start(0.0f); G.on = 0u; go(3000);
    go_up(); CHECK(state().mode == PV2_MODE_ALT_HOLD, "no position: ALT_HOLD"); G.on = 1u; go(4000);
    CHECK(state().gnss_ok && !state().home_set && state().home_dist_m == 0xFFFFu, "no home in the air");
    fc_res_t a; while (fc_take_result(&a)) { }
    cmd(PV2_OP_RTH, NULL, 0); go(10); CHECK(fc_take_result(&a) && a.reason == PV2_R_NO_HOME && state().autom == PV2_AUTO_NONE, "RTH: no home");
    /* with a home the return does not exist yet: refused, and never a landing on the spot */
    start(0.0f); go_up(); while (fc_take_result(&a)) { }
    cmd(PV2_OP_RTH, NULL, 0); go(10); CHECK(fc_take_result(&a) && a.result == PV2_ACK_UNSUPPORTED && state().autom == PV2_AUTO_NONE, "RTH refused");
    /* a compass that is not calibrated, or silent, at the arming: no position; silent later: it goes on with the gyro */
    start(0.0f); G.heading_ok = 0u; go(500); CHECK(!state().gnss_ok, "no compass"); go_arm(); G.heading_ok = 1u; go(1000); CHECK(!state().gnss_ok, "not before the next arming");
    start(0.0f); go_up(); G.heading_ok = 0u; go(3000); CHECK(state().gnss_ok, "compass silent in flight");
    /* indoors the GNSS is not used */
    start(0.0f); set(34, 1.0f); go(100); CHECK(!state().gnss_ok, "indoors");
    /* carried away while disarmed: a new origin, so the numbers stay small */
    start(0.0f); S.pl.p[0] = 5000.0f; go(4000); CHECK(state().gnss_ok && fabsf(G.g.e.p[0]) < 10.0f, "new origin: %.0f m", (double)G.g.e.p[0]);
    /* armed on the ground: the motors do not follow the wandering of the position */
    start(0.0f); go_arm(); mode(PV2_MODE_POS_HOLD); go(3000); fc_setpoint_t sp; fc_setpoint(&sp); CHECK(!sp.pos_hold && sp.roll == 0.0f && sp.pitch == 0.0f, "level on the ground");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    test_parts();
    test_hold();
    test_pilot();
    test_app_gone();
    test_bad_solutions();
    test_lost();
    test_heading();
    test_heading_good();
    test_home();
    printf("gnss position: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
