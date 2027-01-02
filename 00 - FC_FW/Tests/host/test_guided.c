/**
 * Guided mode (ADR 0033): the module alone, then the flight core outdoors with the GNSS (gnss_sim.h). Indoors, with the optical flow and
 * the real estimator: ../sitl. guided_test -v prints the runs.
 */
#include "gnss_sim.h"
#include "fc_int.h"

/* ------------------------------------------------------------ the module alone: a drone that follows with a delay */
typedef struct { gd_t g; gd_in_t in; float p[2], v[2], yaw, drift[2], wall; uint8_t sat; } toy_t;

static uint8_t toy_step(toy_t *t)
{
    const float dt = 0.004f, c = cosf(t->yaw), s = sinf(t->yaw);
    const float w[2] = { c * t->g.vel[0] - s * t->g.vel[1], s * t->g.vel[0] + c * t->g.vel[1] };
    for (int k = 0; k < 2; ++k) { t->v[k] += (w[k] - t->v[k]) * dt / 0.3f; t->p[k] += t->v[k] * dt; }
    if (t->wall > 0.0f && t->p[0] > t->wall) { t->p[0] = t->wall; t->v[0] = 0.0f; }
    t->yaw = remainderf(t->yaw + t->g.yaw_rate * dt, 6.2831853f);
    t->in.vel[0] = cosf(t->yaw) * t->v[0] + sinf(t->yaw) * t->v[1];
    t->in.vel[1] = -sinf(t->yaw) * t->v[0] + cosf(t->yaw) * t->v[1];
    t->in.yaw = t->yaw;
    t->in.pos_ok = t->sat; t->in.pos[0] = t->p[0] + t->drift[0]; t->in.pos[1] = t->p[1] + t->drift[1];
    return gd_step(&t->g, &t->in);
}
static void toy(toy_t *t, float yaw)
{
    memset(t, 0, sizeof *t);
    t->in.dt_ms = 4u; t->in.vel_ok = 1u; t->in.v_max = 2.0f; t->in.yaw_max = 1.0f; t->in.near_m = t->in.near_v = 0.1f;
    t->yaw = t->in.yaw = yaw;
    gd_start(&t->g, &t->in);
}
static uint8_t order(toy_t *t, float f, float l, float turn, float v)
{
    gd_order(&t->g, f, l, turn, v);
    uint8_t r = GD_RUNS;
    for (int i = 0; i < 15000 && r == GD_RUNS; ++i) r = toy_step(t);
    return r;
}
static int is_at(const toy_t *t, float x, float y) { return hypotf(t->p[0] - x, t->p[1] - y) < 0.1f; }

static void test_module(void)
{
    toy_t t;
    toy(&t, 0.0f);
    CHECK(toy_step(&t) == GD_RUNS && hypotf(t.g.vel[0], t.g.vel[1]) == 0.0f, "no order: still");
    CHECK(order(&t, 2.0f, 0.0f, 0.0f, 1.0f) == GD_DONE && is_at(&t, 2, 0), "forward: %.2f %.2f", (double)t.p[0], (double)t.p[1]);
    CHECK(order(&t, 0.0f, 1.0f, 0.0f, 0.5f) == GD_DONE && is_at(&t, 2, 1), "left: %.2f %.2f", (double)t.p[0], (double)t.p[1]);
    CHECK(order(&t, 0.0f, 0.0f, 90.0f, 0.5f) == GD_DONE && fabsf(t.yaw - 1.5708f) < 0.06f && is_at(&t, 2, 1), "a turn to the left, on the spot: %.2f", (double)t.yaw);
    CHECK(order(&t, 1.0f, 0.0f, 0.0f, 0.5f) == GD_DONE && is_at(&t, 2, 2), "forward is the new heading: %.2f %.2f", (double)t.p[0], (double)t.p[1]);

    /* ten squares from an odd heading: the end of one order is the start of the next, nothing adds up. Turns cross 180 deg */
    toy(&t, 2.5f);
    for (int i = 0; i < 40; ++i) CHECK(order(&t, 1.0f, 0.0f, (i < 20) ? 90.0f : -90.0f, 1.0f) == GD_DONE, "side %d", i);
    CHECK(is_at(&t, 0, 0) && fabsf(remainderf(t.yaw - 2.5f, 6.2831853f)) < 0.06f, "ten squares end at %.2f %.2f, heading %.2f", (double)t.p[0], (double)t.p[1], (double)t.yaw);

    /* more than half a turn goes the way that was asked */
    toy(&t, 0.0f);
    gd_order(&t.g, 0.0f, 0.0f, -270.0f, 0.5f);
    float turned = 0.0f, was = 0.0f; uint8_t r = GD_RUNS;
    for (int i = 0; i < 5000 && r == GD_RUNS; ++i) { r = toy_step(&t); turned += remainderf(t.yaw - was, 6.2831853f); was = t.yaw; }
    CHECK(r == GD_DONE && fabsf(turned + 4.712f) < 0.06f, "turned by %.2f rad", (double)turned);

    /* the speed asked is not passed, nor the one of the drone */
    static const float v[3][2] = { { 0.3f, 0.3f }, { 1.5f, 1.5f }, { 9.0f, 2.0f } };
    for (int i = 0; i < 3; ++i) {
        toy(&t, 0.0f); gd_order(&t.g, 6.0f, 0.0f, 0.0f, v[i][0]); float top = 0.0f;
        for (int k = 0; k < 6000 && t.g.runs; ++k) { (void)toy_step(&t); top = fmaxf(top, t.v[0]); }
        CHECK(top < v[i][1] + 0.2f && top > v[i][1] * 0.9f, "asked %.1f m/s, flew %.2f", (double)v[i][0], (double)top);
    }

    /* how far: from where the mode began, not from here */
    toy(&t, 0.0f); (void)order(&t, 3.0f, 0.0f, 0.0f, 1.0f);
    CHECK(fabsf(gd_reach(&t.g, 2.0f, 0.0f) - 5.0f) < 1e-3f && fabsf(gd_reach(&t.g, -3.0f, 4.0f) - 4.0f) < 1e-3f, "reach %.2f", (double)gd_reach(&t.g, 2.0f, 0.0f));

    /* the height counts too, a wall and a blind sensor end it */
    toy(&t, 0.0f); t.in.climb = 0.5f;
    CHECK(order(&t, 0.0f, 0.0f, 0.0f, 0.5f) == GD_STUCK, "the height is never reached");
    toy(&t, 0.0f); t.wall = 1.0f; gd_order(&t.g, 3.0f, 0.0f, 0.0f, 0.5f); r = GD_RUNS; int n = 0;
    while (r == GD_RUNS && n < 10000) { r = toy_step(&t); ++n; }
    CHECK(r == GD_STUCK && n < 2600, "a wall: %d after %d steps", r, n);
    toy(&t, 0.0f); gd_order(&t.g, 3.0f, 0.0f, 0.0f, 0.5f); for (n = 0; n < 400; ++n) (void)toy_step(&t);
    t.in.vel_ok = 0u; r = toy_step(&t); CHECK(r == GD_RUNS && t.g.vel[0] == 0.0f && t.g.acc[0] == 0.0f, "blind: asks for nothing");
    for (n = 0; n < 400 && r == GD_RUNS; ++n) r = toy_step(&t);
    CHECK(r == GD_NO_POSITION && n * 4 > 900 && n * 4 < 1100, "blind for %d ms", n * 4);

    /* the GNSS position comes later, jumps, and goes: the drone still flies the metres asked */
    toy(&t, 1.0f); t.drift[0] = 400.0f; t.drift[1] = -70.0f;
    gd_order(&t.g, 4.0f, 0.0f, 0.0f, 0.5f); r = GD_RUNS;
    for (n = 0; n < 6000 && r == GD_RUNS; ++n) {
        if (n == 500) t.sat = 1u;
        if (n == 1000) { t.drift[0] += 30.0f; t.in.epoch++; }
        if (n == 1500) t.sat = 0u;
        r = toy_step(&t);
    }
    CHECK(r == GD_DONE && is_at(&t, 4.0f * cosf(1.0f), 4.0f * sinf(1.0f)), "jumps: %.2f %.2f", (double)t.p[0], (double)t.p[1]);
}

/* a program that gives a velocity every 100 ms */
static uint8_t drive_for(toy_t *t, float f, float l, float turn, uint32_t ms)
{
    uint8_t r = GD_RUNS;
    for (uint32_t i = 0; i < ms / 4u && r == GD_RUNS; ++i) { if (i % 25u == 0u) gd_velocity(&t->g, f, l, turn); r = toy_step(t); }
    return r;
}
static uint8_t silent(toy_t *t, uint32_t ms) { uint8_t r = GD_RUNS; for (uint32_t i = 0; i < ms / 4u && r == GD_RUNS; ++i) r = toy_step(t); return r; }

static void test_velocity(void)
{
    toy_t t;
    toy(&t, 0.0f);
    (void)drive_for(&t, 0.5f, 0.0f, 0.0f, 4000);
    CHECK(fabsf(t.v[0] - 0.5f) < 0.03f && fabsf(t.p[0] - 1.6f) < 0.25f, "0.5 m/s for 4 s: %.2f m/s, %.2f m", (double)t.v[0], (double)t.p[0]);
    const float from = t.p[0];
    (void)silent(&t, 4000);
    CHECK(fabsf(t.v[0]) < 0.03f && t.p[0] - from < 0.7f && !t.g.drives, "a silent program: %.2f m more, %.2f m/s", (double)(t.p[0] - from), (double)t.v[0]);
    const float x = t.g.goal[0];
    CHECK(order(&t, 1.0f, 0.0f, 0.0f, 0.5f) == GD_DONE && is_at(&t, x + 1.0f, 0.0f), "then an order: %.2f of %.2f", (double)t.p[0], (double)(x + 1.0f));

    /* a zero stops it at once, not after the time-out */
    (void)drive_for(&t, 0.3f, 0.0f, 0.0f, 2000); (void)drive_for(&t, 0.0f, 0.0f, 0.0f, 1800);
    CHECK(!t.g.drives && fabsf(t.v[0]) < 0.05f, "zero: %.2f m/s", (double)t.v[0]);

    /* ahead and turning is a circle of v / w; its heading is the forward of the next order */
    toy(&t, 0.0f); float side = 0.0f;
    for (int i = 0; i < 12; ++i) { (void)drive_for(&t, 0.5f, 0.0f, 30.0f, 1000); side = fmaxf(side, t.p[1]); }
    CHECK(fabsf(side - 1.91f) < 0.3f && hypotf(t.p[0], t.p[1]) < 0.5f, "a circle: %.2f m wide, closes at %.2f %.2f", (double)side, (double)t.p[0], (double)t.p[1]);
    (void)silent(&t, 3000);
    CHECK(fabsf(remainderf(t.yaw - t.g.heading, 6.2831853f)) < 0.03f, "heading %.2f of %.2f", (double)t.yaw, (double)t.g.heading);

    /* the circle around the start, at the full speed of the drone; along it and back it still moves */
    toy(&t, 0.0f); t.in.radius = 3.0f; float out = 0.0f;
    for (int i = 0; i < 8; ++i) { (void)drive_for(&t, 9.0f, 0.0f, 0.0f, 1000); out = fmaxf(out, hypotf(t.p[0], t.p[1])); }
    CHECK(out < 3.2f && out > 2.8f, "radius 3 m: %.2f", (double)out);
    (void)drive_for(&t, 0.5f, 0.5f, 0.0f, 2000); CHECK(t.p[1] > 0.5f && hypotf(t.p[0], t.p[1]) < 3.2f, "along it: %.2f %.2f", (double)t.p[0], (double)t.p[1]);
    (void)drive_for(&t, -1.0f, 0.0f, 0.0f, 2000); CHECK(t.p[0] < 2.2f, "and back: %.2f", (double)t.p[0]);

    /* a wall: the point waits for the drone, then the mode ends. A blind sensor ends it too */
    toy(&t, 0.0f); t.wall = 1.0f;
    CHECK(drive_for(&t, 0.5f, 0.0f, 0.0f, 20000) == GD_STUCK && t.g.goal[0] < 1.0f + GD_V_AHEAD_M + 0.02f, "a wall: the point is at %.2f", (double)t.g.goal[0]);
    toy(&t, 0.0f); (void)drive_for(&t, 0.5f, 0.0f, 0.0f, 1000); t.in.vel_ok = 0u;
    CHECK(drive_for(&t, 0.5f, 0.0f, 0.0f, 2000) == GD_NO_POSITION && t.g.vel[0] == 0.0f, "blind");
}

/* ------------------------------------------------------------ the flight core, outdoors */
static void batt(uint8_t level) { const fc_batt_sig_t b = { .level = level, .present = 1u, .cell_mv = 3400u }; (void)fc_batt_signal(&b); }
static int ask(uint8_t op, const void *p, uint8_t n)
{
    fc_res_t a; while (fc_take_result(&a)) { }
    cmd(op, p, n); go(8);
    return fc_take_result(&a) && a.op == op ? a.result << 8 | a.reason : -1;
}
static int guided(uint8_t on, uint8_t radius) { const uint8_t p[2] = { on, radius }; return ask(PV2_OP_GUIDED, p, 2); }
static int move(uint8_t id, float f, float l, float up, float turn, float v)
{
    struct __attribute__((packed)) { uint8_t id; int16_t cm[3], turn; uint16_t v; } m =
        { id, { (int16_t)lroundf(f * 100), (int16_t)lroundf(l * 100), (int16_t)lroundf(up * 100) }, (int16_t)lroundf(turn * 10), (uint16_t)lroundf(v * 100) };
    return ask(PV2_OP_MOVE, &m, sizeof m);
}
static int velocity(float f, float l, float up, float turn)
{
    const int16_t v[4] = { (int16_t)lroundf(f * 100), (int16_t)lroundf(l * 100), (int16_t)lroundf(up * 100), (int16_t)lroundf(turn * 10) };
    return ask(PV2_OP_VELOCITY, v, sizeof v);
}
static int drives(float f, float l, float up, float turn, int ms) { int r = 0; for (int i = 0; i < ms && !r; i += 100) { r = velocity(f, l, up, turn); go(92); } return r; }
#define OK 0
#define NO(why) (PV2_ACK_REJECTED << 8 | (why))

static void up(float wind) { start(wind); set(40, 20.0f); go_up(); stick(0, 0); go(3000); mark(); }
static void wait_done(uint32_t ms) { const int n = G.n[PV2_E_GUIDED_DONE]; while (ms-- && G.n[PV2_E_GUIDED_DONE] == n && state().autom == PV2_AUTO_GUIDED) go(1); }
static int ended(int why, int id) { return G.n[PV2_E_GUIDED_ENDED] == 1 && G.arg[PV2_E_GUIDED_ENDED] == (why << 8 | id); }

/* as the drone knows it: the receiver of the simulation wanders by about a metre, and no order can correct that */
static float north(void) { return fc.v.pos[0]; }
static float west(void)  { return fc.v.pos[1]; }

static void test_outdoors(void)
{
    static const float wind[] = { 0.0f, 6.0f };
    for (int i = 0; i < 2; ++i) {
        up(wind[i]);
        const float x = north(), y = west(), h = S.pl.p[2];
        CHECK(guided(1, 20) == OK && state().autom == PV2_AUTO_GUIDED, "on");
        CHECK(move(1, 6, 0, 1, 90, 2) == OK && move(2, 1, 0, 0, 0, 0) == PV2_ACK_BUSY << 8 && move(1, 6, 0, 1, 90, 2) == OK, "one order at a time; the same one again is only answered");
        wait_done(30000);
        if (s_verbose) printf("  wind %.0f m/s: %.2f north, %.2f west, %.2f m up\n", (double)wind[i], (double)(north() - x), (double)(west() - y), (double)(S.pl.p[2] - h));
        CHECK(G.arg[PV2_E_GUIDED_DONE] == 1 && fabsf(north() - x - 6) < 1.0f && fabsf(west() - y) < 1.0f && fabsf(S.pl.p[2] - h - 1) < 0.5f, "6 m north, 1 m up: %.2f %.2f %.2f", (double)(north() - x), (double)(west() - y), (double)(S.pl.p[2] - h));
        CHECK(move(1, 6, 0, 1, 90, 2) == OK, "again"); go(50); CHECK(G.n[PV2_E_GUIDED_DONE] == 2 && !fc.gd_id, "done is said again, not flown again");
        CHECK(move(2, 5, 0, 0, 0, 2) == OK, "forward"); wait_done(30000);
        CHECK(fabsf(north() - x - 6) < 1.0f && fabsf(west() - y - 5) < 1.0f, "then 5 m west: %.2f %.2f", (double)(north() - x), (double)(west() - y));
        CHECK(move(3, 0.5f, 0, 0, 0, 0.1f) == OK, "a short one"); go(4000); CHECK(fc.gd_id == 3u, "shorter than the tolerance, but not done at once"); wait_done(20000); CHECK(!fc.gd_id, "done");
        CHECK(guided(0, 0) == OK && state().autom == PV2_AUTO_HOLD && ended(PV2_GUIDED_COMMAND, 0), "off: autom %d, %d times, arg %d", state().autom, G.n[PV2_E_GUIDED_ENDED], G.arg[PV2_E_GUIDED_ENDED]);
    }
}

static void test_refused(void)
{
    start(0.0f); CHECK(guided(1, 0) == NO(PV2_R_NOT_ARMED), "on the ground"); CHECK(move(1, 1, 0, 0, 0, 0) == NO(0), "no mode, no move");
    up(0.0f);
    CHECK(move(1, 1, 0, 0, 0, 0) == NO(0), "in flight, but the pilot did not allow it");
    stick(500, 0); go(100); CHECK(guided(1, 0) == NO(PV2_R_STICKS), "a stick out of the centre"); stick(0, 0); go(3000);
    cmd(PV2_OP_LAND, NULL, 0); go(8); CHECK(guided(1, 0) == NO(0), "not out of a landing"); cmd(PV2_OP_HOLD, NULL, 0); go(1000);
    G.on = 0u; go(3000); CHECK(guided(1, 0) == NO(PV2_R_SENSOR_MISSING), "no position"); 
    up(0.0f);
    const uint8_t two[2] = { 2, 0 };
    CHECK(ask(PV2_OP_GUIDED, two, 2) == PV2_ACK_INVALID << 8 && ask(PV2_OP_GUIDED, two, 1) == PV2_ACK_INVALID << 8, "bad GUIDED");
    CHECK(guided(1, 0) == OK && guided(1, 0) == OK, "asked twice");
    CHECK(move(0, 1, 0, 0, 0, 0) == PV2_ACK_INVALID << 8 && ask(PV2_OP_MOVE, two, 2) == PV2_ACK_INVALID << 8 && move(1, 0, 0, 0, 721, 0) == (PV2_ACK_INVALID << 8 | PV2_R_OUT_OF_RANGE), "bad MOVE");
    CHECK(move(1, 5.1f, 0, 0, 0, 0) == NO(PV2_R_OUT_OF_RANGE) && move(1, 0, 0, -50, 0, 0) == NO(PV2_R_OUT_OF_RANGE) && move(1, 0, 0, 300, 0, 0) == NO(PV2_R_OUT_OF_RANGE), "outside");
    CHECK(!fc.gd_id && move(1, 4.9f, 0, 0, 0, 2) == OK, "inside, with the same number"); wait_done(20000);
    CHECK(move(2, 1, 0, 0, 0, 0) == NO(PV2_R_OUT_OF_RANGE) && move(2, -1, 0, 0, 0, 0) == OK, "the circle is around the start");
}

static void test_speed(void)
{
    start(0.0f); CHECK(velocity(1, 0, 0, 0) == NO(0), "on the ground");
    up(0.0f); CHECK(velocity(1, 0, 0, 0) == NO(0), "the pilot did not allow it");
    const float x = north(), h = S.pl.p[2];
    const uint8_t cut[4] = { 0 };
    CHECK(guided(1, 20) == OK && ask(PV2_OP_VELOCITY, cut, 4) == PV2_ACK_INVALID << 8, "cut short");
    CHECK(drives(1, 0, 0.3f, 0, 4000) == OK, "1 m/s ahead, 0.3 up");
    if (s_verbose) printf("  1 m/s for 4 s: %.2f m north, %.2f m up\n", (double)(north() - x), (double)(S.pl.p[2] - h));
    CHECK(fabsf(north() - x - 3.4f) < 1.0f && fabsf(S.pl.p[2] - h - 1.1f) < 0.4f, "%.2f m north, %.2f up", (double)(north() - x), (double)(S.pl.p[2] - h));
    CHECK(move(1, 1, 0, 0, 0, 0) == PV2_ACK_BUSY << 8, "no order while it moves");
    go(3000); const float stop = north(), hs = S.pl.p[2]; go(2000);
    CHECK(state().autom == PV2_AUTO_GUIDED && fabsf(north() - stop) < 0.5f && fabsf(S.pl.p[2] - hs) < 0.2f, "the program is silent: it hovers, still in the mode");
    CHECK(move(1, 1, 0, 0, 0, 0) == OK && velocity(1, 0, 0, 0) == PV2_ACK_BUSY << 8, "no velocity during an order"); wait_done(20000);
    CHECK(drives(0, 0, -2.0f, 0, 9000) == OK && fc.v.h - fc.h_ref > 0.25f && state().armed && !G.n[PV2_E_GUIDED_ENDED], "down: stops over the ground, at %.2f m", (double)(fc.v.h - fc.h_ref));
    stick(500, 0); go(100); stick(0, 0);
    CHECK(velocity(1, 0, 0, 0) == NO(0) && ended(PV2_GUIDED_STICKS, 0), "the pilot took it back");
}

/* whatever ends it, the program has no drone any more */
static void test_ends(void)
{
    enum { STICK, HOLD_, LAND_, MODE, KILL, APP, BATTERY, NO_POS, NO_STICKS, WIND, CASES };
    static const struct { int why, autom; } want[CASES] = {
        { PV2_GUIDED_STICKS, PV2_AUTO_NONE }, { PV2_GUIDED_OTHER, PV2_AUTO_HOLD }, { PV2_GUIDED_OTHER, PV2_AUTO_LAND }, { PV2_GUIDED_OTHER, PV2_AUTO_NONE },
        { PV2_GUIDED_OTHER, PV2_AUTO_NONE }, { PV2_GUIDED_OTHER, PV2_AUTO_HOLD }, { PV2_GUIDED_OTHER, PV2_AUTO_LAND }, { PV2_GUIDED_NO_POSITION, PV2_AUTO_HOLD },
        { PV2_GUIDED_OTHER, PV2_AUTO_HOLD }, { PV2_GUIDED_STUCK, PV2_AUTO_HOLD } };
    for (int i = 0; i < CASES; ++i) {
        s_batt = (uint8_t)(i == BATTERY);
        up(0.0f);
        if (i == WIND) set(4, 15.0f);
        CHECK(guided(1, 50) == OK && move(7, 40, 0, 0, 0, 2) == OK, "case %d starts", i); go(3000);
        const uint8_t m = PV2_MODE_ALT_HOLD;
        switch (i) {
        case STICK:   stick(500, 0); go(100); stick(0, 0); break;
        case HOLD_:   cmd(PV2_OP_HOLD, NULL, 0); break;
        case LAND_:   cmd(PV2_OP_LAND, NULL, 0); break;
        case MODE:    mode(m); break;
        case KILL:    cmd(PV2_OP_KILL, "KILL", 4); break;
        case APP:     S.app_gone = 1u; go(1500); break;
        case BATTERY: batt(PV2_BATT_CRITICAL); break;
        case NO_POS:  G.on = 0u; go(4000); break;
        case NO_STICKS: s_no_rc = 1u; go(3000); break;
        default:      S.wind = -20.0f; go(20000); break;
        }
        go(20);
        CHECK(ended(want[i].why, 7) && state().autom == want[i].autom, "case %d: arg %d, autom %d", i, G.arg[PV2_E_GUIDED_ENDED], state().autom);
        if (i != KILL) CHECK(move(8, 1, 0, 0, 0, 0) == NO(0) && state().mode == (i == MODE ? PV2_MODE_ALT_HOLD : state().mode), "case %d: no more moves", i);
        s_no_rc = 0u;
    }
    s_batt = 0u;
}

int main(int argc, char **argv)
{
    s_verbose = (uint8_t)(argc > 1 && !strcmp(argv[1], "-v"));
    test_module(); test_velocity(); test_outdoors(); test_speed(); test_refused(); test_ends();
    printf("guided: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
