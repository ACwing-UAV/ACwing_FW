/**
 * The loss of one ESC of two (HANDOVER_FRAMES FR6): flight core, cascade law and control loop of the firmware on a 6-DOF
 * plant with eight motors, X8 and flat octo X. The board gives the two currents every 20 ms.
 *
 *   1. the layouts: which ones fly on one ESC, and the mixer of the motors left against their real position
 *   2. the detector: every condition is needed
 *   3. in the loop: an ESC stops, the drone lands level; how much height it loses
 *   4. in the loop: what must not be taken for a lost ESC
 *
 * The plant (multi_sim.h) is ASSUMED. esc_test -v prints the runs.
 */
#include "multi_sim.h"

/* ------------------------------------------------------------ 1. layouts */
static void wrench(const real_t *r, const ml_left_t *l, const float *t, float w[4])
{
    memset(w, 0, 4 * sizeof w[0]);
    for (unsigned k = 0; k < l->layout.n; ++k) {
        const unsigned i = l->motor[k] - 1u; const float a = r->ang[i] * DEG;
        w[0] += t[k]; w[1] -= sinf(a) * t[k]; w[2] -= cosf(a) * t[k]; w[3] += (float)r->cw[i] * t[k];
    }
}
static void test_layouts(void)
{
    static const uint8_t none[8] = { 0 };
    uint8_t out[8]; ml_left_t l;
    for (uint8_t id = 0; id < ML_COUNT; ++id) for (uint8_t esc = 0; esc < 2u; ++esc) {
        (void)ml_map(ml_get(id), none, 8u, out);
        const uint8_t can = (uint8_t)(id == ML_X8 || id == ML_OCTO_X);
        CHECK(ml_without_esc(ml_get(id), out, esc, &l) == can, "layout %u without ESC %c", id, 'A' + esc);
        if (!can) continue;
        CHECK(l.layout.n == 4u && l.layout.id == id && l.gain == 2.0f, "four motors, twice the thrust");
        for (unsigned k = 0; k < 4u; ++k) CHECK((l.out[k] > 4u) != esc && out[l.motor[k] - 1u] == l.out[k], "a motor of the other ESC");
        /* the same command gives the same thrust and torques as with all the motors: no change of the loop gain */
        const mixer_cfg_t c = { 0.02f, 1.0f, 1.0f, &l.layout };
        for (int ax = 0; ax < 3; ++ax) for (int sg = -1; sg <= 1; sg += 2) {
            float tq[3] = { 0 }, w[4]; tq[ax] = 0.03f * (float)sg;
            mixer_out_t o; mixer_run(0.2f * l.gain, tq, 0.0f, &c, &o); wrench(real_of(id), &l, o.t, w);
            CHECK(fabsf(w[0] - 1.6f) < 1e-3f, "layout %u: thrust %.4f", id, (double)w[0]);
            for (int k = 0; k < 3; ++k) { const float want = (k == ax) ? tq[ax] * 8.0f * (ax == 2 ? 1.0f : 0.7071068f) : 0.0f; CHECK(fabsf(w[k + 1] - want) < 1e-3f, "layout %u axis %d: torque %d is %.4f, not %.4f", id, ax, k, (double)w[k + 1], (double)want); }
        }
    }
    /* wired in another way: the user chose the outputs */
    static const uint8_t alternate[8] = { 1, 5, 2, 6, 3, 7, 4, 8 }, half[8] = { 1, 2, 3, 4, 5, 6, 7, 8 }, side[8] = { 1, 2, 5, 6, 3, 4, 7, 8 };
    for (uint8_t esc = 0; esc < 2u; ++esc) {
        CHECK(!ml_without_esc(ml_get(ML_OCTO_X), alternate, esc, &l) && !ml_without_esc(ml_get(ML_OCTO_X), half, esc, &l), "octo: maps without control");
        CHECK(!ml_without_esc(ml_get(ML_X8), side, esc, &l), "X8: two arms per ESC");
    }
}

/* ------------------------------------------------------------ 2. detector */
/* healthy for 1 s, then what `after` says; returns ms until a decision, 0 = none in 2 s */
static uint32_t decide(ew_in_t after, int fresh_after, int8_t *who)
{
    ew_t w; ew_reset(&w);
    ew_in_t in = { .judge = 1u, .amps = { 4.0f, 4.0f }, .thrust = 0.2f, .hover = 0.2f, .f_g = 1.0f };
    for (uint32_t t = 0; t < 3000u; t += 4u) {
        const uint8_t late = t >= 1000u;
        if (late) in = after;
        in.fresh = (uint8_t)(t % 20u == 0u && (!late || fresh_after));
        *who = ew_step(&w, &in, 4u);
        if (*who >= 0) return t >= 1000u ? t - 1000u + 1u : 0xFFFFu;
    }
    return 0u;
}
static void test_watch(void)
{
    const ew_in_t lost = { .judge = 1u, .amps = { 4.0f, 0.0f }, .thrust = 0.2f, .hover = 0.2f, .f_g = 0.5f };
    ew_in_t i = lost; int8_t e;
    uint32_t t = decide(i, 1, &e);
    CHECK(t && t <= 80u && e == 1, "ESC B lost: seen after %u ms (%d)", (unsigned)t, e);
    i.amps[0] = -0.4f; i.amps[1] = 4.0f; t = decide(i, 1, &e); CHECK(t && e == 0, "ESC A lost, its sensor below its zero");
    i = lost; i.thrust = 0.6f; i.f_g = 1.5f; CHECK(decide(i, 1, &e), "in a climb: the ratio counts, not the 1.5 g");
    i = lost; i.f_g = 1.0f;       CHECK(!decide(i, 1, &e), "wire of the current broken: the thrust is there");
    i = lost; i.f_g = 0.8f;       CHECK(!decide(i, 1, &e), "80 %% of the thrust: not half the motors");
    i = lost; i.amps[1] = 4.0f;   CHECK(!decide(i, 1, &e), "no thrust, both currents: a hand, a downwash");
    i = lost; i.amps[1] = NAN;    CHECK(!decide(i, 1, &e), "unknown current");
    i = lost; i.amps[0] = NAN;    CHECK(!decide(i, 1, &e), "nothing to compare with");
    i = lost; i.amps[0] = 1.5f;   CHECK(!decide(i, 1, &e), "the other one draws too little to say");
    i = lost; i.amps[1] = 1.0f;   CHECK(!decide(i, 1, &e), "a quarter of the other one is not zero");
    i = lost; i.judge = 0u;       CHECK(!decide(i, 1, &e), "launch, flip");
    i = lost; i.thrust = 0.05f; i.f_g = 0.1f; CHECK(!decide(i, 1, &e), "almost no thrust asked for");
    CHECK(!decide(lost, 0, &e), "no new samples of the current");
    /* the samples stop on a zero, the thrust falls later: that current is old */
    { ew_t o; ew_reset(&o); int n = 0; ew_in_t x = lost;
      for (t = 0; t < 1000u; t += 4u) { x.amps[1] = t < 500u ? 4.0f : 0.0f; x.f_g = t < 700u ? 1.0f : 0.5f; x.fresh = t % 20u == 0u && t <= 560u; n += ew_step(&o, &x, 4u) >= 0; }
      CHECK(!n, "old samples"); }
    /* one bad sample is not a loss; a wire broken long ago is ignored, until it is back */
    ew_t w; ew_reset(&w); int seen = 0;
    ew_in_t in = lost; in.f_g = 0.5f;
    for (t = 0; t < 2000u; t += 4u) { in.fresh = t % 20u == 0u; in.amps[1] = (t / 20u) % 2u ? 0.0f : 4.0f; seen += ew_step(&w, &in, 4u) >= 0; }
    CHECK(!seen, "single samples at zero");
    ew_reset(&w); in.amps[1] = 0.0f;
    for (t = 0; t < 2000u; t += 4u) { in.fresh = t % 20u == 0u; in.f_g = 1.0f; seen += ew_step(&w, &in, 4u) >= 0; }
    for (t = 0; t < 2000u; t += 4u) { in.fresh = t % 20u == 0u; in.f_g = 0.5f; seen += ew_step(&w, &in, 4u) >= 0; }
    CHECK(!seen, "never seen working: the wire, not the ESC");
}

/* ------------------------------------------------------------ 3. an ESC stops */
/* a landing that was already running keeps its reason in the record (flight_rec.h) */
static void lose_and_land(uint8_t esc, const char *name, float tilt_lim, float drop_lim)
{
    const int why = state().autom == PV2_AUTO_LAND ? FR_COMMAND : FR_ESC;
    const float h0 = S.pl.p[2], vz0 = S.pl.v[2]; const uint32_t t0 = S.t;
    S.tilt_max = 0; S.dead[esc] = 1u;
    uint32_t k = 0; while (!S.lost && k++ < 1000u) step();
    CHECK(S.lost == 1 && S.arg == esc, "%s: ESC %c seen (%d, %d)", name, 'A' + esc, S.lost, S.arg);
    CHECK(S.t_lost - t0 <= 160u, "%s: after %u ms", name, (unsigned)(S.t_lost - t0));
    CHECK(state().autom == PV2_AUTO_LAND, "%s: lands at once", name);
    float vmin = 0; for (int i = 0; i < 1500; ++i) { step(); if (S.pl.v[2] < vmin) vmin = S.pl.v[2]; }
    const float drop = h0 - S.pl.p[2], v = S.pl.v[2];
    unsigned on = 0, pct = 0;
    for (int i = 0; i < 8; ++i) { on += (s_out[i] > 0.0f) << i; pct += ctrl_motor_pct((uint8_t)i) == (uint8_t)(s_out[ml_now()->out[i] - 1u] * 100.0f + 0.5f); }
    if (S.pl.p[2] > 0.05f) CHECK(on == (esc ? 0x0Fu : 0xF0u) && pct == 8u, "%s: outputs %02x, %u of 8 right in the telemetry", name, on, pct);
    /* nothing gives it back */
    if (state().in_air) {
        fc_res_t a; int no = 0; while (fc_take_result(&a)) { }
        mode(PV2_MODE_ANGLE); cmd(PV2_OP_HOLD, NULL, 0); sticks(900, 0, 0, 0); run(300); S.sticks = 0u;
        while (fc_take_result(&a)) no += a.result == PV2_ACK_REJECTED;
        CHECK(no == 2, "%s: SET_MODE and HOLD refused (%d)", name, no);
    }
    CHECK(state().autom == PV2_AUTO_LAND || !state().in_air, "%s: not given back", name);
    S.t_dn_v = 0.0f; k = 0; while (!S.disarmed && k++ < 60000u) step();
    if (s_verbose) printf("  %-34s ESC %c  seen %3u ms  fastest %5.2f m/s  after 1.5 s: %.2f m lower, %5.2f m/s  tilt %4.1f deg  touch %.2f m/s\n", name, 'A' + esc, (unsigned)(S.t_lost - t0), (double)vmin, (double)drop, (double)v, (double)S.tilt_max, (double)S.t_dn_v);
    CHECK(vmin > -2.5f + (vz0 < 0 ? vz0 : 0), "%s: fastest %.2f m/s", name, (double)vmin);
    CHECK(drop < drop_lim && S.tilt_max < tilt_lim, "%s: %.2f m lower, tilt %.1f", name, (double)drop, (double)S.tilt_max);
    CHECK(S.disarmed == 1 && S.cause == PV2_DISARM_LANDED && S.record == why, "%s: landed (%d, cause %d, record %d)", name, S.disarmed, S.cause, S.record);
    CHECK(S.t_dn_v < 1.0f, "%s: touchdown at %.2f m/s", name, (double)S.t_dn_v);
    /* not again before a restart */
    CHECK(ml_state() == ML_ESC_LOST, "%s: no arming", name);
    arm(); CHECK(!state().armed, "%s: ARM refused", name);
    (void)ml_boot(8u); CHECK(ml_state() == ML_OK && !ml_left() && ml_share() == 1.0f, "%s: a restart puts it back", name);
}
static void test_loss(void)
{
    static const uint8_t ids[2] = { ML_X8, ML_OCTO_X };
    for (int k = 0; k < 2; ++k) for (uint8_t esc = 0; esc < 2u; ++esc) {
        const uint8_t id = ids[k]; const char *f = k ? "octo" : "X8"; char n[64];
        snprintf(n, sizeof n, "%s hover, T/W 4", f); init(id, NULL, 4.0f); fly(200); lose_and_land(esc, n, 12, 1.8f);
        snprintf(n, sizeof n, "%s hover, T/W 3", f); init(id, NULL, 3.0f); fly(200); lose_and_land(esc, n, 12, 1.8f);
        snprintf(n, sizeof n, "%s wind 6 m/s, T/W 4", f); init(id, NULL, 4.0f); fly(300); S.wind = 6.0f; run(4000); lose_and_land(esc, n, 30, 1.8f);
        snprintf(n, sizeof n, "%s ANGLE, 20 deg roll", f); init(id, NULL, 4.0f); fly(300); mode(PV2_MODE_ANGLE); sticks(150, 0, 0, 700); run(500); lose_and_land(esc, n, 45, 2.2f);
        snprintf(n, sizeof n, "%s pitch and yaw", f); init(id, NULL, 4.0f); fly(300); mode(PV2_MODE_ALT_HOLD); sticks(0, 700, -700, 0); run(500); lose_and_land(esc, n, 45, 2.2f);
        snprintf(n, sizeof n, "%s climbing", f); init(id, NULL, 4.0f); fly(150); mode(PV2_MODE_ALT_HOLD); sticks(1000, 0, 0, 0); run(1000); lose_and_land(esc, n, 12, 1.8f);
        snprintf(n, sizeof n, "%s already landing", f); init(id, NULL, 4.0f); fly(300); cmd(PV2_OP_LAND, NULL, 0); run(1000); lose_and_land(esc, n, 12, 1.8f);
    }
    init(ML_X8, NULL, 4.0f); fly(300); cmd(PV2_OP_HOLD, NULL, 0); run(100); lose_and_land(1, "X8 in HOLD", 12, 1.8f);
    /* too heavy for one ESC: it comes down level, not over */
    init(ML_X8, NULL, 1.9f); set(82, 1.0f); fly(300); S.dead[0] = 1u; S.tilt_max = 0; run(1500);
    if (s_verbose) printf("  X8, T/W 1.9: seen %d, %.2f m/s after 1.5 s, tilt %.1f deg\n", S.lost, (double)S.pl.v[2], (double)S.tilt_max);
    fc_setpoint_t sp; fc_setpoint(&sp);
    const mixer_cfg_t mc = { 0.0f, PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL };
    CHECK(sp.thrust <= 0.5f * mixer_ceiling(&mc, VCELL) + 1e-4f, "the collective stops at what four motors give (%.2f)", (double)sp.thrust);
    CHECK(S.lost == 1 && S.tilt_max < 15.0f, "T/W 1.9: level at %.1f deg", (double)S.tilt_max);
}

/* ------------------------------------------------------------ 4. what is not a loss */
static void healthy(const char *name)
{
    CHECK(S.lost == 0 && ml_state() == ML_OK && !ml_left(), "%s: taken for a lost ESC", name);
}
static void test_false(void)
{
    static const uint8_t ids[2] = { ML_X8, ML_OCTO_X };
    for (int k = 0; k < 2; ++k) {
        const uint8_t id = ids[k];
        for (uint8_t e = 0; e < 2u; ++e) {
            init(id, NULL, 4.0f); fly(200); S.wire[e] = 1u; run(3000); healthy("current wire broken in a hover");
            mode(PV2_MODE_ANGLE);
            for (int i = 0; i < 20; ++i) { sticks(i & 1 ? 700 : -700, 0, i & 2 ? 900 : -900, i & 4 ? 900 : -900); run(250); } healthy("... and then flown hard");
            init(id, NULL, 4.0f); S.wire[e] = 1u; fly(200); S.push = -4.0f; run(300); S.push = 4.0f; run(300); healthy("wire broken before the flight, gusts");
            init(id, NULL, 4.0f); fly(200); S.unknown[e] = 1u; run(200); S.push = 6.0f; run(500); healthy("current unknown");
        }
        init(id, NULL, 4.0f); fly(300); S.pl.p[2] = 200.0f; mode(PV2_MODE_ANGLE);
        for (int i = 0; i < 60; ++i) { sticks(i & 1 ? 1000 : -1000, i & 4 ? 1000 : -1000, i & 2 ? 1000 : -1000, i % 3 ? 1000 : -1000); run(150u + 10u * (uint32_t)(i % 20)); }
        healthy("full sticks");
        for (int g = 0; g < 60 && k == 0; ++g) { S.push = 8.0f * gauss(); run(60); } healthy("gusts up and down");
        init(id, NULL, 4.0f); set(80, 0.4f); fly(200); run(3000); healthy("hoverThr 60 % too high");
        init(id, NULL, 4.0f); fly(200); S.eff = 0.6f; run(2000); healthy("all the motors 40 % weaker");
        init(id, NULL, 4.0f); fly(200); cmd(PV2_OP_LAND, NULL, 0); run(9000); CHECK(S.disarmed == 1 && S.record == FR_COMMAND, "a normal landing"); healthy("a normal landing");
    }
    /* a layout that cannot: the loss is not even looked for, nothing changes in the mixer */
    static const uint8_t half[8] = { 1, 2, 3, 4, 5, 6, 7, 8 };
    init(ML_OCTO_X, half, 4.0f); fly(200); CHECK(!ml_can_lose(0) && !ml_can_lose(1), "octo with the halves");
    S.dead[1] = 1u; run(300); healthy("octo that cannot fly on one ESC");
    /* on the ground */
    init(ML_X8, NULL, 4.0f); arm(); S.dead[1] = 1u; run(2000); healthy("on the ground");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    test_layouts();
    test_watch();
    test_loss();
    test_false();
    printf("esc: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
