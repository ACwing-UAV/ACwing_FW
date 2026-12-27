/**
 * Return to home and largest distance from it, in the loop (gnss_sim.h). return_test -v prints the runs.
 */
#include "gnss_sim.h"
#include "rth.h"
#include "dist_fence.h"

static float home_m(void) { return hypotf(S.pl.p[0], S.pl.p[1]); }
static float s_top, s_far_home;
static void fly_on(uint32_t ms) { while (ms--) { go(1); s_top = fmaxf(s_top, S.pl.p[2]); s_far_home = fmaxf(s_far_home, home_m()); } }
static void until_down(uint32_t max_ms) { s_top = 0.0f; while (max_ms-- && state().in_air) fly_on(1); }

/* flying, at rest, `m` metres north of home */
static void at(float m, float wind)
{
    start(wind); set(40, 15.0f); go_up();
    stick(900, 0); while (S.pl.p[0] < m - 8.0f && S.t < 200000u) go(1);
    stick(0, 0); go(4000);
    s_far_home = 0.0f;
}
static uint8_t ask(uint8_t op) { fc_res_t a; while (fc_take_result(&a)) { } cmd(op, NULL, 0); go(8); return fc_take_result(&a) ? (uint8_t)(a.result << 4 | a.reason) : 0xFFu; }

/* ------------------------------------------------------------ the parts */
static void test_parts(void)
{
    rth_t r; rth_in_t in = { 0.004f, 1, 1, { 30.0f, 40.0f }, 0.0f, 3.0f, 0.0f, 60.0f, 15.0f, 8.0f, 2.0f, 5.0f };
    rth_start(&r, &in); rth_step(&r, &in);
    CHECK(r.phase == RTH_CLIMB && r.h_sp == 15.0f && r.vel[0] == 0.0f, "climbs first");
    in.h = 14.8f; rth_step(&r, &in); rth_step(&r, &in);
    CHECK(r.phase == RTH_FLY && fabsf(r.vel[0] - 3.0f) < 1e-3f && fabsf(r.vel[1] - 4.0f) < 1e-3f, "5 m/s towards home");
    in.h = 40.0f; rth_start(&r, &in); CHECK(r.h_go == 40.0f, "higher than rthAlt: stays there");
    in.h = 3.0f; in.h_top = 10.0f; rth_start(&r, &in); CHECK(r.h_go == 9.5f, "never above the limit");
    in.h = 12.0f; rth_start(&r, &in); CHECK(r.h_go == 12.0f, "above the limit: no climb");
    in.h_top = 60.0f; in.h = 3.0f; in.v_max = 2.0f; rth_start(&r, &in); in.h = 15.0f; rth_step(&r, &in); rth_step(&r, &in);
    CHECK(fabsf(hypotf(r.vel[0], r.vel[1]) - 2.0f) < 1e-3f, "maxHSpeed");
    in.home[0] = 3.0f; in.home[1] = 0.0f; rth_start(&r, &in); CHECK(r.phase == RTH_LAND && r.why == RTH_HOME, "near: lands");
    in.home[0] = 50.0f; in.h_ok = 0u; rth_start(&r, &in); rth_step(&r, &in); CHECK(r.phase == RTH_LAND && r.why == RTH_NO_HEIGHT, "no height");
    in.h_ok = 1u; in.v_max = 8.0f; in.h = 3.0f;
    const float eta = rth_eta(&in, 0.5f); CHECK(fabsf(eta - (6.0f + 10.0f + 5.0f / 1.5f + 20.0f)) < 0.1f, "eta %.1f", (double)eta);

    /* a position that comes and goes does not keep it in the air */
    rth_start(&r, &in); in.h = 15.0f; rth_step(&r, &in); rth_step(&r, &in); in.home[0] = 61.0f; rth_step(&r, &in); CHECK(r.phase == RTH_LAND && r.why == RTH_AWAY, "farther than it was");
    in.home[0] = 50.0f; in.h = 3.0f; rth_start(&r, &in); int n = 0;
    while (r.phase != RTH_LAND && n < 60000) { in.pos_ok = (uint8_t)((n / 250) % 2); rth_step(&r, &in); ++n; }
    CHECK(r.phase == RTH_LAND && n < 6000, "flickering position: %d steps", n);

    CHECK(df_speed(4.0f) == 4.0f && df_speed(0.0f) == 0.0f && df_speed(-1.0f) == -0.5f && df_speed(-50.0f) == -DF_BACK_V, "speed of the room left");
    float v[2] = { 3.0f, 2.0f }; const float out[2] = { 1.0f, 0.0f };
    df_cut(v, out, 1.0f); CHECK(v[0] == 1.0f && v[1] == 2.0f, "only the part away from home"); df_cut(v, out, 5.0f); CHECK(v[0] == 1.0f, "slower: untouched");
    df_t f = { 0 }; CHECK(!df_step(&f, 2.0f) && df_step(&f, 0.5f) && !df_step(&f, 3.0f) && f.at && !df_step(&f, 5.0f) && !f.at, "at the limit once");
}

/* ------------------------------------------------------------ the return */
static void test_home(void)
{
    static const float wind[] = { 0.0f, 6.0f, -8.0f };
    for (int i = 0; i < 3; ++i) {
        at(60.0f, wind[i]);
        const float from = home_m(); const uint16_t eta = state().rth_eta_s;
        CHECK(ask(PV2_OP_RTH) == (PV2_ACK_OK << 4) && state().autom == PV2_AUTO_RTH && G.n[PV2_E_RTH_STARTED] == 1, "started");
        const uint32_t t = S.t; until_down(120000);
        const float took = (float)(S.t - t) * 1e-3f;
        if (s_verbose) printf("  wind %+.0f m/s, from %.0f m: %.1f m high, on the ground %.1f m from home after %.0f s (%u s said)\n", (double)wind[i], (double)from, (double)s_top, (double)home_m(), (double)took, eta);
        CHECK(!state().in_air && home_m() < 4.0f && G.n[PV2_E_LANDED] == 1 && !G.n[PV2_E_RTH_STOPPED], "landed %.1f m from home", (double)home_m());
        CHECK(s_top > 14.0f && s_top < 17.0f && s_far_home < from + 3.0f, "height %.1f m, %.0f m away", (double)s_top, (double)s_far_home);
        CHECK(fabsf(took - (float)eta) < 12.0f, "%.0f s, said %u", (double)took, eta);
        CHECK(S.t_dn_v < 1.0f, "touches at %.1f m/s", (double)S.t_dn_v);
        go(8000); CHECK(S.disarmed == 1 && S.record == FR_COMMAND, "reason %d", S.record);
        CHECK(state().rth_eta_s == 0xFFFFu, "no return on the ground");
    }
    /* any heading, and the nose turned on the way */
    at(40.0f, 3.0f); sticks(0, 700, 0, 0); go(1500); sticks(0, 0, 0, 0); (void)ask(PV2_OP_RTH); go(8000); sticks(0, 500, 0, 0); until_down(120000);
    CHECK(home_m() < 4.0f, "turning: %.1f m", (double)home_m());
    /* from ANGLE, with a beginner */
    at(40.0f, 7.0f); set(8, 1.0f); mode(PV2_MODE_ANGLE); go(500); (void)ask(PV2_OP_RTH); until_down(120000);
    CHECK(home_m() < 4.0f && !G.n[PV2_E_RTH_STOPPED], "ANGLE, beginner: %.1f m", (double)home_m());
    /* near home, and close to the height limit */
    start(0.0f); go_up(); mark(); (void)ask(PV2_OP_RTH); go(100); CHECK(state().autom == PV2_AUTO_LAND, "near: lands at once"); until_down(30000); CHECK(s_top < 4.0f, "without climbing");
    at(40.0f, 0.0f); set(30, 8.0f); (void)ask(PV2_OP_RTH); until_down(120000); CHECK(s_top < 8.3f && home_m() < 4.0f, "below gfMaxAlt: %.1f m", (double)s_top);
}

static void test_cancel(void)
{
    at(60.0f, 2.0f); (void)ask(PV2_OP_RTH); go(9000); CHECK(state().autom == PV2_AUTO_RTH && home_m() > 15.0f, "on the way");
    const float h = S.pl.p[2]; stick(-600, 0); go(300); CHECK(state().autom == PV2_AUTO_NONE && state().mode == PV2_MODE_POS_HOLD, "cancelled by the stick");
    stick(0, 0); go(5000); mark(); go(8000); CHECK(s_far < 3.5f && fabsf(S.pl.p[2] - h) < 1.0f && state().in_air, "held where it was");
    /* during the climb the height is not the one of the return any more */
    at(40.0f, 0.0f); (void)ask(PV2_OP_RTH); go(2000); stick(0, 500); go(200); stick(0, 0); go(6000); CHECK(S.pl.p[2] < 9.0f, "no climb after it: %.1f m", (double)S.pl.p[2]);
    /* rthStickCancel off */
    at(40.0f, 0.0f); set(41, 0.0f); (void)ask(PV2_OP_RTH); go(3000); stick(900, 0); go(3000); CHECK(state().autom == PV2_AUTO_RTH, "not with rthStickCancel off");
    until_down(120000); CHECK(home_m() < 4.0f, "home with the stick pushed: %.1f m", (double)home_m());
    /* the stick was already pushed */
    at(40.0f, 0.0f); stick(500, 0); go(500); (void)ask(PV2_OP_RTH); go(1500); CHECK(state().autom == PV2_AUTO_RTH, "a stick pushed before does not cancel");
    stick(0, 0); go(500); stick(500, 0); go(200); CHECK(state().autom == PV2_AUTO_NONE, "after the centre it does");
    /* another command */
    at(40.0f, 0.0f); (void)ask(PV2_OP_RTH); go(3000); (void)ask(PV2_OP_HOLD); go(3000); mark(); go(6000); CHECK(state().autom == PV2_AUTO_HOLD && s_far < 3.0f, "HOLD");
    (void)ask(PV2_OP_RTH); go(1000); (void)ask(PV2_OP_LAND); go(20); CHECK(state().autom == PV2_AUTO_LAND, "LAND");
}

/* ------------------------------------------------------------ who starts it */
static void batt(uint8_t level) { const fc_batt_sig_t b = { .level = level, .present = 1u, .cell_mv = 3400u }; (void)fc_batt_signal(&b); }
static void test_failsafes(void)
{
    /* the app is gone: hover, then home; the silence does not stop the return */
    at(50.0f, 4.0f); set(11, 2.0f); S.app_gone = 1u; go(3000); CHECK(state().autom == PV2_AUTO_HOLD, "hovers first"); go(4000); CHECK(state().autom == PV2_AUTO_RTH, "then home");
    until_down(120000); CHECK(home_m() < 4.0f, "without the app: %.1f m", (double)home_m()); go(8000); CHECK(S.record == FR_APP_LINK, "reason %d", S.record);
    /* the link is back: it goes on, until the pilot takes over */
    at(50.0f, 0.0f); set(11, 2.0f); S.app_gone = 1u; go(9000); S.app_gone = 0u; go(3000); CHECK(state().autom == PV2_AUTO_RTH, "goes on when the link is back");
    stick(500, 0); go(300); CHECK(state().autom == PV2_AUTO_NONE, "the pilot has it");
    /* ordered, then the app disappears: no hover on the way, and no landing on the spot with fsAppLong = land */
    at(50.0f, 0.0f); set(11, 1.0f); (void)ask(PV2_OP_RTH); go(1000); S.app_gone = 1u; until_down(120000); CHECK(home_m() < 4.0f, "ordered, then alone: %.1f m", (double)home_m());
    /* battery */
    s_batt = 1u; at(50.0f, 0.0f); set(2, 1.5f); set(3, 1.0f); batt(PV2_BATT_CRITICAL); go(20); CHECK(state().autom == PV2_AUTO_LAND && (state().failsafe & PV2_FS_BATTERY), "critical battery, from the factory: here");
    CHECK(ask(PV2_OP_RTH) >> 4 != PV2_ACK_REJECTED && state().autom == PV2_AUTO_RTH, "the pilot can still send it home");
    at(50.0f, 0.0f); (void)ask(PV2_OP_RTH); go(1000); batt(PV2_BATT_CRITICAL); go(20); CHECK(state().autom == PV2_AUTO_RTH, "a return that runs goes on");
    at(50.0f, 0.0f); set(3, 1.0f); set(25, 2.0f); batt(PV2_BATT_CRITICAL); go(20); CHECK(state().autom == PV2_AUTO_RTH && (state().failsafe & PV2_FS_BATTERY), "critical battery: home");
    go(8000); batt(PV2_BATT_EMERGENCY); go(20); CHECK(state().autom == PV2_AUTO_LAND && ask(PV2_OP_RTH) >> 4 == PV2_ACK_REJECTED, "empty battery: here"); s_batt = 0u;
}

/* ------------------------------------------------------------ it cannot go on */
static void test_stopped(void)
{
    /* no position for a moment, then for good */
    at(60.0f, 0.0f); (void)ask(PV2_OP_RTH); go(9000); mark(); G.on = 0u; go(4500); CHECK(state().autom == PV2_AUTO_RTH && !state().gnss_ok, "waits"); G.on = 1u;
    until_down(120000); CHECK(home_m() < 5.0f && !G.n[PV2_E_RTH_STOPPED], "position back: home, %.1f m", (double)home_m());
    at(60.0f, 0.0f); (void)ask(PV2_OP_RTH); go(9000); G.on = 0u; go(8000);
    CHECK(state().autom == PV2_AUTO_LAND && G.n[PV2_E_RTH_STOPPED] == 1 && G.arg[PV2_E_RTH_STOPPED] == RTH_NO_POSITION, "no position: lands");
    at(60.0f, 0.0f); set(13, 2.0f); (void)ask(PV2_OP_RTH); go(9000); G.on = 0u; go(2000); CHECK(state().autom == PV2_AUTO_LAND, "fsGpsLost = land: at once");
    /* a wind as strong as the drone, and one that is stronger */
    static const float wind[] = { 9.3f, 20.0f };
    for (int i = 0; i < 2; ++i) {
        at(40.0f, 0.0f); set(4, 15.0f); (void)ask(PV2_OP_RTH); go(8000); S.wind = wind[i]; const uint32_t t = S.t;
        while (state().autom == PV2_AUTO_RTH && S.t < t + 90000u) go(1);
        if (s_verbose) printf("  headwind %.0f m/s at 15 deg of tilt: lands after %.0f s, why %d\n", (double)wind[i], (double)(S.t - t) * 1e-3, G.arg[PV2_E_RTH_STOPPED]);
        CHECK(G.arg[PV2_E_RTH_STOPPED] == (i ? RTH_AWAY : RTH_STUCK) && state().autom == PV2_AUTO_LAND && S.t < t + 40000u, "headwind %.0f", (double)wind[i]);
    }
    /* the compass goes wrong on the way: the return ends, far less than out of sight */
    static const float deg[] = { 60, -90, 135, 180 };
    for (int i = 0; i < 4; ++i) {
        at(80.0f, 3.0f); (void)ask(PV2_OP_RTH); go(9000); mark(); G.yaw_err = deg[i] * DEG;
        const uint32_t t = S.t; while (state().autom == PV2_AUTO_RTH) go(1);
        if (s_verbose) printf("  %.0f s, %.0f m, %.1f m/s, h %.0f, gps lost %d, why %d\n", (double)(S.t - t) * 1e-3, (double)s_far, (double)speed(), (double)S.pl.p[2], G.n[PV2_E_GPS_LOST], G.arg[PV2_E_RTH_STOPPED]);
        until_down(200000);
        if (s_verbose) printf("  compass %+4.0f deg on the way: %.0f m, on the ground %.0f m from home\n", (double)deg[i], (double)s_far, (double)home_m());
        CHECK(!state().in_air && s_far < 110.0f, "compass %.0f deg: %.0f m", (double)deg[i], (double)s_far);
    }
}

static void test_refused(void)
{
    start(0.0f); CHECK(ask(PV2_OP_RTH) == (PV2_ACK_REJECTED << 4 | PV2_R_NO_HOME), "disarmed");
    go_arm(); CHECK(ask(PV2_OP_RTH) == (PV2_ACK_REJECTED << 4 | PV2_R_NOT_ARMED), "on the ground");
    start(0.0f); set(34, 1.0f); go(100); CHECK(ask(PV2_OP_RTH) == (PV2_ACK_REJECTED << 4 | PV2_R_NO_GPS), "indoors");
}

/* ------------------------------------------------------------ the largest distance */
static void test_fence(void)
{
    static const uint8_t m[] = { PV2_MODE_POS_HOLD, PV2_MODE_ALT_HOLD, PV2_MODE_ANGLE };
    for (int i = 0; i < 3; ++i) for (int w = 0; w < 2; ++w) {
        start(w ? 8.0f : 0.0f); set(32, 50.0f); set(7, 12.0f); go_up(); mode(m[i]);
        if (m[i] == PV2_MODE_ANGLE) sticks(100, 0, 350, 0); else stick(1000, 0);
        s_far_home = 0.0f; fly_on(30000);
        if (s_verbose) printf("  mode %u, wind %d: %.1f m of 50\n", m[i], w * 8, (double)s_far_home);
        CHECK(s_far_home < 55.0f && home_m() > 44.0f, "mode %u: %.1f m, now %.1f", m[i], (double)s_far_home, (double)home_m());
        CHECK(state().mode == PV2_MODE_POS_HOLD && G.n[PV2_E_GEOFENCE_BREACH] == 1 && G.arg[PV2_E_GEOFENCE_BREACH] == 2 && state().geofence && (state().failsafe & PV2_FS_GEOFENCE), "told once (%d)", G.n[PV2_E_GEOFENCE_BREACH]);
        stick(-700, 0); go(5000); CHECK(home_m() < 40.0f && !state().geofence && !(state().failsafe & PV2_FS_GEOFENCE), "back inside: %.1f m", (double)home_m());
    }
    /* along the limit the drone still flies */
    start(0.0f); set(32, 30.0f); go_up(); stick(1000, 0); go(12000); stick(700, 700); s_far_home = 0.0f; fly_on(8000);
    CHECK(s_far_home < 32.5f && S.pl.p[1] < -15.0f, "along it: %.1f m, %.1f m to the side", (double)s_far_home, (double)S.pl.p[1]);
    /* the limit becomes smaller: back inside, by itself */
    at(60.0f, 0.0f); set(32, 45.0f); go(30000); CHECK(home_m() < 48.0f && home_m() > 40.0f, "moves back inside: %.1f m", (double)home_m());
    /* the height limit and the distance limit do not clear each other */
    start(0.0f); set(32, 30.0f); set(30, 5.0f); go_up(); stick(1000, 0); go(12000); sticks(800, 0, 600, 0); go(5000); CHECK(G.n[PV2_E_GEOFENCE_BREACH] == 2, "both");
    sticks(-500, 0, 600, 0); go(2500); CHECK(state().failsafe & PV2_FS_GEOFENCE, "lower, still at the distance");
    /* gfAction */
    start(0.0f); set(32, 40.0f); set(33, 1.0f); go_up(); stick(900, 0); go(15000); CHECK(state().autom == PV2_AUTO_HOLD && home_m() < 42.0f, "hovers, although the stick is pushed");
    stick(0, 0); go(500); stick(-600, 0); go(3000); CHECK(state().autom == PV2_AUTO_NONE && home_m() < 38.0f, "given back at the centre");
    start(0.0f); set(32, 40.0f); set(33, 2.0f); set(40, 10.0f); go_up(); stick(900, 0); go(15000); CHECK(state().autom == PV2_AUTO_RTH, "returns");
    until_down(90000); CHECK(home_m() < 4.0f, "home: %.1f m", (double)home_m()); go(8000); CHECK(S.record == FR_FENCE, "reason %d", S.record);
    /* no position, no limit */
    start(0.0f); set(32, 20.0f); go_up(); G.on = 0u; go(3000); mode(PV2_MODE_ANGLE); sticks(100, 0, 350, 0); go(12000); CHECK(state().mode == PV2_MODE_ANGLE && home_m() > 25.0f, "without a position no limit");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    test_parts();
    test_home();
    test_cancel();
    test_failsafes();
    test_stopped();
    test_refused();
    test_fence();
    printf("return to home: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
