/**
 * One motor lost in flight: flight core, cascade law and control loop of the firmware on a 6-DOF plant (multi_sim.h), every
 * layout, every motor.
 *
 *   1. the layouts: what the motors left can do, against their real position
 *   2. the mixer of the motors left: right torques, limits, priorities
 *   3. two witnesses: neither the telemetry nor the torque alone takes a motor away
 *   4. in the loop: the drone stays up, level, and is flown by the pilot; when it lands by itself
 *
 * The plant is ASSUMED. motor_out_test -v prints the runs.
 */
#include "multi_sim.h"
#include "crash_detect.h"
#include "floor_near.h"
#include "mixer_left.h"
#include "motor_fault.h"

static const char *const k_name[ML_COUNT] = { "quad", "hexa", "octo", "Y6", "X8" };
static const uint8_t k_can[ML_COUNT] = { 0u, 1u, 1u, 1u, 1u }, k_yaw[ML_COUNT] = { 0u, 0u, 1u, 1u, 1u };

/* ------------------------------------------------------------ 1. layouts */
static void wrench(const real_t *r, const ml_left_t *l, const float *t, float w[4])
{
    memset(w, 0, 4 * sizeof w[0]);
    for (unsigned k = 0; k < l->layout.n; ++k) {
        const unsigned i = l->motor[k] - 1u; const float a = r->ang[i] * DEG, s = 1.4142136f;
        w[0] += t[k]; w[1] -= s * sinf(a) * t[k]; w[2] -= s * cosf(a) * t[k]; w[3] += (float)r->cw[i] * t[k];
    }
}

static void right_torques(uint8_t id, const ml_left_t *l, const char *what)
{
    const float n = (float)real_of(id)->n;
    const mixer_cfg_t c = { 0.02f, 1.0f, 1.0f, NULL };
    for (int ax = 0; ax < 3; ++ax) for (int sg = -1; sg <= 1; sg += 2) {
        if (ax == 2 && !l->yaw) continue;
        float tq[3] = { 0 }, w[4]; tq[ax] = 0.02f * (float)sg;
        mixer_out_t o; mixer_run_left(0.2f, tq, 0.0f, &c, l, &o); wrench(real_of(id), l, o.t, w);
        CHECK(fabsf(w[0] - 0.2f * n) < 2e-3f, "%s: thrust %.4f", what, (double)w[0]);
        for (int k = 0; k < (l->yaw ? 3 : 2); ++k) CHECK(fabsf(w[k + 1] - (k == ax ? tq[ax] * n : 0.0f)) < 2e-3f, "%s axis %d: torque %d is %.4f", what, ax, k, (double)w[k + 1]);
    }
}

static void test_layouts(void)
{
    static const uint8_t none[8] = { 0 };
    uint8_t out[8]; ml_left_t l; char s[40];
    for (uint8_t id = 0; id < ML_COUNT; ++id) {
        const uint8_t n = real_of(id)->n;
        (void)ml_map(ml_get(id), none, 8u, out);
        CHECK(!ml_without(ml_get(id), out, 0u, &l), "nothing lost");
        for (uint8_t m = 0; m < n; ++m) {
            snprintf(s, sizeof s, "%s without M%u", k_name[id], m + 1);
            CHECK(ml_without(ml_get(id), out, (uint8_t)(1u << m), &l) == k_can[id], "%s", s);
            if (!k_can[id]) continue;
            CHECK(l.yaw == k_yaw[id] && l.layout.n == n - 1u, "%s: heading %u, %u motors", s, l.yaw, l.layout.n);
            unsigned zero = 0;
            for (unsigned k = 0; k < l.layout.n; ++k) {
                CHECK(l.motor[k] != m + 1u && l.out[k] == out[l.motor[k] - 1u], "%s: the lost one is still there", s);
                if (l.c[k] > 0.0f) continue;
                zero++;
                CHECK(fabsf(fabsf(real_of(id)->ang[l.motor[k] - 1u] - real_of(id)->ang[m]) - 180.0f) < 0.1f, "%s: the one that stops is the opposite", s);
            }
            CHECK(zero == (k_yaw[id] ? 0u : 1u), "%s: %u stopped", s, zero);
            CHECK(fabsf(l.gain - (id == ML_Y6 ? 2.0f : 1.5f)) < 0.01f, "%s: hardest motor %.2f x", s, (double)l.gain);
            right_torques(id, &l, s);
        }
        if (n < 8u) continue;
        unsigned both = 0;
        for (unsigned a = 0; a < 8u; ++a) for (unsigned b = a + 1u; b < 8u; ++b)
            if (ml_without(ml_get(id), out, (uint8_t)((1u << a) | (1u << b)), &l) && l.yaw) { both++; right_torques(id, &l, "two lost"); }
        CHECK(both >= 12u, "%s: two motors lost, flies in %u of 28", k_name[id], both);
        if (s_verbose) printf("  %s: two motors lost, every axis controlled in %u of 28 cases\n", k_name[id], both);
    }
}

/* ------------------------------------------------------------ 2. mixer */
static float rnd(float a) { return a * (2.0f * (float)rand() / (float)RAND_MAX - 1.0f); }
static void test_mixer(void)
{
    static const uint8_t none[8] = { 0 };
    uint8_t out[8]; ml_left_t l; unsigned rp = 0, col = 0, yaw = 0;
    const mixer_cfg_t c = { 0.05f, 1.0f, 0.9f, NULL };
    const float top = mixer_ceiling(&c, 3.8f);
    srand(3);
    for (uint8_t id = 1; id < ML_COUNT; ++id) for (int i = 0; i < 4000; ++i) {
        const uint8_t n = real_of(id)->n;
        (void)ml_map(ml_get(id), none, 8u, out);
        (void)ml_without(ml_get(id), out, (uint8_t)(1u << (i % n)), &l);
        const float tq[3] = { rnd(0.5f), rnd(0.5f), rnd(0.4f) }, T = 0.5f + rnd(0.5f);
        mixer_out_t o; float w[4];
        mixer_run_left(T, tq, 3.8f, &c, &l, &o); wrench(real_of(id), &l, o.t, w);
        uint8_t in = 1u;
        for (unsigned k = 0; k < l.layout.n; ++k) in &= (uint8_t)(o.t[k] <= top + 1e-4f && o.t[k] >= (l.c[k] > 0.0f ? 0.05f : 0.0f) - 1e-4f);
        CHECK(in, "%s: a motor out of its limits", k_name[id]);
        /* roll and pitch keep their direction, whatever the yaw asks for; without a heading the yaw brake adds nothing to them */
        const float cross = w[1] * tq[1] - w[2] * tq[0], dot = w[1] * tq[0] + w[2] * tq[1], a2 = tq[0] * tq[0] + tq[1] * tq[1];
        CHECK(fabsf(cross) < 2e-2f && dot > 0.0f, "%s: roll and pitch turned: %.3f", k_name[id], (double)cross);
        if (!o.sat_rp) CHECK(fabsf(dot - (float)n * a2) < 2e-2f, "%s: roll and pitch are whole", k_name[id]);
        const float yd = l.yaw ? w[3] * tq[2] : 1.0f;
        CHECK(yd > -1e-3f, "%s: yaw the wrong way", k_name[id]);
        rp += o.sat_rp; yaw += o.sat_yaw; col += o.sat_col;
    }
    CHECK(rp > 500u && yaw > 500u && col > 500u && rp < 15000u, "every limit met: %u %u %u", rp, yaw, col);
    /* a small command after a big yaw: the yaw gives way */
    (void)ml_map(ml_get(ML_Y6), none, 8u, out); (void)ml_without(ml_get(ML_Y6), out, 1u, &l);
    mixer_out_t o; const float tq[3] = { 0.05f, 0.0f, 0.5f };
    mixer_run_left(0.25f, tq, 0.0f, &c, &l, &o);
    CHECK(!o.sat_rp && o.sat_yaw, "roll first, then yaw");
}

/* ------------------------------------------------------------ 3. two witnesses */
static uint32_t witness(uint8_t suspect, float lost, uint8_t motor, float bias)
{
    const ml_layout_t *l = ml_get(ML_X8);
    mft_t m; mft_reset(&m);
    mft_in_t in = { .layout = l, .collective = 0.25f };
    for (uint32_t t = 0; t < 6000u; t += 4u) {
        const float k = t < 4000u ? 0.0f : lost / 8.0f;
        in.torque[0] = 0.25f * (bias + k * l->r[motor]); in.torque[1] = 0.25f * k * l->p[motor];
        in.suspect = t < 4080u ? 0u : suspect;
        const uint8_t g = mft_step(&m, &in, 4u);
        if (g) return g == (1u << motor) && t >= 4000u ? t - 4000u : 1u;
    }
    return 0u;
}
static void test_witness(void)
{
    const uint32_t t = witness(0x04u, 1.0f, 2u, 0.0f);
    CHECK(t >= 80u && t <= 160u, "stopped, and the torque says so: %u ms", (unsigned)t);
    CHECK(witness(0x04u, 1.0f, 2u, 0.1f) >= 80u && witness(0x04u, 1.0f, 2u, -0.1f) >= 80u, "with a battery out of the centre");
    CHECK(!witness(0x04u, 0.0f, 2u, 0.0f) && !witness(0x04u, 0.0f, 2u, 0.1f), "the telemetry alone");
    CHECK(!witness(0x00u, 1.0f, 2u, 0.0f), "the torque alone");
    CHECK(!witness(0x01u, 1.0f, 2u, 0.0f), "the telemetry says another arm");
    CHECK(!witness(0x04u, 0.3f, 2u, 0.0f), "a chipped propeller");
}

/* ------------------------------------------------------------ 4. in the loop */
static void takes(uint8_t id, uint8_t m, uint8_t mute, const char *what, float tilt_lim, float drop_lim)
{
    const uint32_t t0 = S.t; const float h0 = S.pl.p[2];
    S.tilt_max = 0; S.h_min = h0; S.stop[m] = 1u; S.mute[m] = mute;
    uint32_t k = 0; while (!S.out && k++ < 1000u) step();
    run(3000);
    if (s_verbose) printf("  %-4s M%u %-22s %s  seen %3u ms  tilt %4.1f deg  %.2f m lower  turns at %5.2f rad/s\n", k_name[id], m + 1u, what, mute ? "silent" : "0 rpm ", (unsigned)(S.t_out - t0), (double)S.tilt_max, (double)(h0 - S.h_min), (double)S.pl.w[2]);
    CHECK(S.out == 1 && S.out_arg == m + 1 + (k_yaw[id] ? 0 : 256), "%s M%u %s: event %d, arg %d", k_name[id], m + 1u, what, S.out, S.out_arg);
    CHECK(S.t_out - t0 <= 200u, "%s M%u %s: after %u ms", k_name[id], m + 1u, what, (unsigned)(S.t_out - t0));
    CHECK(S.tilt_max < tilt_lim && h0 - S.h_min < drop_lim, "%s M%u %s: tilt %.1f, %.2f m lower", k_name[id], m + 1u, what, (double)S.tilt_max, (double)(h0 - S.h_min));
    CHECK(state().armed && state().in_air && state().autom != PV2_AUTO_LAND && !S.disarmed, "%s M%u %s: flies on", k_name[id], m + 1u, what);
    CHECK(s_out[ml_now()->out[m] - 1u] == 0.0f && ctrl_motor_pct(m) == 0u, "%s M%u: gets a stop", k_name[id], m + 1u);
    if (k_yaw[id]) CHECK(fabsf(S.pl.w[2]) < 0.3f, "%s M%u %s: heading held, %.2f rad/s", k_name[id], m + 1u, what, (double)S.pl.w[2]);
}
static void start(uint8_t id, float tw, uint16_t cm) { init_tlm(id, NULL, tw, 1u); S.yaw_drag = 0.002f; fly(cm); }

static void test_every_motor(void)
{
    for (uint8_t id = 1; id < ML_COUNT; ++id) for (uint8_t m = 0; m < real_of(id)->n; ++m) {
        start(id, 4.0f, 200); takes(id, m, 0u, "hover", 22, 0.3f);
        start(id, 3.0f, 200); takes(id, m, 1u, "hover, T/W 3", 38, 0.4f);
        if (m % 3u) continue;
        start(id, 4.0f, 300); S.wind = 6.0f; run(4000); takes(id, m, 0u, "wind 6 m/s", 35, 0.4f);
        start(id, 4.0f, 300); mode(PV2_MODE_ALT_HOLD); sticks(0, 0, 0, 500); run(800); takes(id, m, 0u, "flying to the right", 40, 0.6f);
    }
}

static int refusals(void) { fc_res_t a; int n = 0; while (fc_take_result(&a)) n += a.result == PV2_ACK_REJECTED; return n; }

/* the pilot goes on, lands, and does not take off again */
static void test_pilot(void)
{
    for (uint8_t id = 1; id < ML_COUNT; ++id) {
        const char *f = k_name[id];
        start(id, 4.0f, 200); takes(id, 1u, 0u, "then the pilot flies", 22, 0.3f);
        (void)refusals(); mode(PV2_MODE_ACRO); { const uint8_t ax = 0; cmd(PV2_OP_FLIP, &ax, 1); } run(20);
        CHECK(refusals() == 2 && state().mode != PV2_MODE_ACRO, "%s: no ACRO, no flip", f);
        /* forward is where the nose was, also if the drone turns meanwhile */
        S.pl.p[0] = S.pl.p[1] = 0.0f; mode(PV2_MODE_POS_HOLD); sticks(0, 0, 500, 0); run(4000);
        CHECK(S.pl.p[0] > 1.5f && fabsf(S.pl.p[1]) < 0.35f * S.pl.p[0], "%s: forward: %.1f, %.1f m", f, (double)S.pl.p[0], (double)S.pl.p[1]);
        mode(PV2_MODE_ALT_HOLD); sticks(0, 0, 0, 1000); S.tilt_max = 0; run(1500);
        CHECK(S.tilt_max < 27.0f && S.pl.v[1] < -0.5f, "%s: full stick to the right: tilt %.1f, %.1f m/s", f, (double)S.tilt_max, (double)S.pl.v[1]);
        const float h = S.pl.p[2]; mode(PV2_MODE_POS_HOLD); sticks(600, 0, 0, 0); run(1500); CHECK(S.pl.p[2] > h + 0.3f, "%s: climbs", f);
        sticks(0, 0, 0, 0); run(1500); S.t_dn_v = 0; cmd(PV2_OP_LAND, NULL, 0);
        uint32_t k = 0; while (!S.disarmed && k++ < 30000u) step();
        CHECK(S.disarmed == 1 && S.cause == PV2_DISARM_LANDED && S.t_dn_v < 1.0f && S.record == FR_COMMAND, "%s: LAND: cause %d, %.2f m/s, record %d", f, S.cause, (double)S.t_dn_v, S.record);
        CHECK(ml_state() == ML_MOTOR_LOST, "%s: no arming", f); S.sticks = 0u; arm(); CHECK(!state().armed, "%s: ARM refused", f);
        (void)ml_boot(8u); CHECK(ml_state() == ML_OK && !ml_left() && !ml_lost_motors(), "%s: a restart puts it back", f);
        /* put down with the stick: the motors stop at once, not after autoDisarm */
        start(id, 4.0f, 150); S.stop[1] = 1u; run(600); mode(PV2_MODE_ALT_HOLD); sticks(-500, 0, 0, 0);
        uint32_t w = 0; while (state().in_air && w++ < 20000u) step();
        run(20); CHECK(w > 500u && w < 20000u && !state().armed && S.cause == PV2_DISARM_LANDED, "%s: put down: armed %d, cause %d", f, state().armed, S.cause);
        /* the phone goes silent: hover, then landing, as with every motor */
        start(id, 4.0f, 200); takes(id, 0u, 0u, "then the app is silent", 22, 0.3f);
    }
    init_tlm(ML_X8, NULL, 4.0f, 1u); fly(300); S.pl.p[2] = 60.0f; mode(PV2_MODE_ACRO); sticks(0, 0, 0, 0); run(300); S.stop[4] = 1u; run(600);
    CHECK(S.out == 1 && state().mode == PV2_MODE_ALT_HOLD && tilt() < 20.0f, "ACRO: back to ALT_HOLD (%d, mode %d, tilt %.1f)", S.out, state().mode, (double)tilt());
}

/* when it lands by itself */
static void lands(const char *what, int arg)
{
    CHECK(S.out_arg == arg && state().autom == PV2_AUTO_LAND, "%s: lands (event %d, arg %d, auto %d)", what, S.out, S.out_arg, state().autom);
    S.t_dn_v = 0; S.tilt_max = 0;
    uint32_t k = 0; while (!S.disarmed && k++ < 30000u) step();
    CHECK(S.disarmed == 1 && S.cause == PV2_DISARM_LANDED && S.record == FR_MOTOR && S.t_dn_v < 1.0f, "%s: landed (cause %d, record %d, %.2f m/s, tilt %.1f)", what, S.cause, S.record, (double)S.t_dn_v, (double)S.tilt_max);
}
static void test_lands(void)
{
    start(ML_OCTO_X, 4.0f, 300); takes(ML_OCTO_X, 0u, 0u, "first of two", 22, 0.3f); S.stop[5] = 1u; run(1000); lands("octo, a second motor", 6 + 512);
    start(ML_X8, 1.8f, 300); S.stop[2] = 1u; run(1000); lands("X8, T/W 1.8", 3 + 512);
    start(ML_Y6, 2.6f, 300); S.stop[2] = 1u; run(1000); lands("Y6, T/W 2.6", 3 + 512);
    /* hexa, battery 2 cm out of the centre, and little that brakes the turn */
    start(ML_HEXA_X, 4.0f, 300); S.yaw_drag = 0.003f; S.cg[1] = 0.02f; run(4000); S.stop[2] = 1u; run(1500);
    CHECK(S.out == 1 && state().autom != PV2_AUTO_LAND, "hexa: flies on"); uint32_t k = 0; while (state().autom != PV2_AUTO_LAND && k++ < 20000u) step();
    if (s_verbose) printf("  hexa, off centre: turns at %.1f rad/s after %.1f s\n", (double)S.pl.w[2], 1.5 + 1e-3 * k);
    lands("hexa that turns", 256 + 512);
    /* then the ESC of the lost motor stops too: the other one is whole */
    start(ML_X8, 4.0f, 300); takes(ML_X8, 5u, 0u, "then its ESC", 22, 0.3f); CHECK(ml_can_lose(1) && !ml_can_lose(0), "only the ESC of the lost motor");
    S.dead[1] = 1u; run(600); CHECK(S.lost == 1 && ml_state() == ML_ESC_LOST && state().autom == PV2_AUTO_LAND && tilt() < 20.0f, "ESC B after its motor: seen %d, tilt %.1f", S.lost, (double)tilt());
}

/* what must not take a motor away */
static void whole(const char *what) { CHECK(!S.out && !ml_left() && !S.disarmed, "%s: a motor taken away (%d, arg %d)", what, S.out, S.out_arg); }
static void test_false(void)
{
    for (uint8_t id = 1; id < ML_COUNT; ++id) {
        start(id, 4.0f, 300); S.mute[1] = 1u; run(2000); whole("silent, but it turns");
        mode(PV2_MODE_ANGLE); S.pl.p[2] = 200.0f;
        for (int i = 0; i < 40; ++i) { sticks(i & 1 ? 700 : -700, i & 4 ? 900 : -900, i & 2 ? 900 : -900, i % 3 ? 900 : -900); run(250u + 10u * (uint32_t)(i % 20)); } whole("... and flown hard");
        unsigned wrong = 0;
        for (int r = 0; r < 12; ++r) {
            start(id, 4.0f, 300); S.pl.p[2] = 200.0f; S.pl.tau = 0.020f + 0.010f * (float)(r % 3); mode(PV2_MODE_ANGLE);
            for (int i = 0; i < 12; ++i) { if (i == 5) { run(20u * (uint32_t)r); S.mute[r % real_of(id)->n] = 1u; } sticks(i & 1 ? 400 : -400, 0, i & 2 ? 900 : -900, i % 3 ? 900 : -900); run(300u); }
            wrong += S.out;
        }
        if (s_verbose) printf("  %s: telemetry of an ESC lost in hard flight, motor taken away %u of 12\n", k_name[id], wrong);
        CHECK(wrong <= 2u, "%s: telemetry lost in hard flight, %u of 12 motors taken away", k_name[id], wrong);
        unsigned found = 0, level = 0;
        for (int r = 0; r < 12; ++r) {
            start(id, 4.0f, 300); S.pl.p[2] = 200.0f; S.pl.tau = 0.020f + 0.010f * (float)(r % 3); mode(PV2_MODE_ANGLE);
            for (int i = 0; i < 12; ++i) { if (i == 5) { run(20u * (uint32_t)r); S.stop[r % real_of(id)->n] = 1u; } sticks(i & 1 ? 400 : -400, 0, i & 2 ? 900 : -900, i % 3 ? 900 : -900); run(300u); }
            sticks(0, 0, 0, 0); run(1500); found += S.out == 1; level += state().armed && tilt() < 8.0f;
        }
        if (s_verbose) printf("  %s: motor lost in hard flight, found %u of 12, level %u\n", k_name[id], found, level);
        CHECK(found >= 11u && level == 12u, "%s: motor lost in hard flight: found %u, level %u of 12", k_name[id], found, level);
        start(id, 4.0f, 300); S.cg[0] = 0.01f; S.cg[1] = -0.01f; run(8000); S.mute[0] = S.mute[1] = 1u; run(2000); whole("off centre, two silent");
        start(id, 4.0f, 300); S.tlm = 0u; run(1000); whole("no telemetry"); 
        start(id, 4.0f, 300); S.wind = 8.0f; S.mute[2] = 1u; run(3000); whole("a gust on a silent ESC");
    }
    init_tlm(ML_X8, NULL, 4.0f, 0u); fly(300); S.stop[1] = 1u; run(3000);
    CHECK(!S.out && state().in_air && !S.disarmed && tilt() < 10.0f, "X8 on a board without telemetry: the seven push harder");
}

/* what goes in the flight log */
static void test_record(void)
{
    fc_motors_t m;
    start(ML_X8, 4.0f, 300); run(1000);
    CHECK(fc_motors(&m) && m.n == 8u && m.known == 0xFFu && !m.suspect && !m.lost && fabsf(m.missing[0]) < 0.05f && m.pct[5] > 20u && m.v[5].erpm > 1000u, "whole: suspect %02X, missing %.3f", m.suspect, (double)m.missing[0]);
    S.stop[5] = 1u; uint32_t k = 0; uint8_t seen = 0; float miss = 0;
    while (!S.out && k++ < 400u) { step(); (void)fc_motors(&m); if (m.suspect == 0x20u) { seen = 1u; const float a = hypotf(m.missing[0], m.missing[1]); if (a > miss) miss = a; } }
    run(50); (void)fc_motors(&m);
    CHECK(seen && miss > 0.08f && m.lost == 0x20u && !m.pct[5], "stopped: seen %u, missing %.3f, lost %02X", seen, (double)miss, m.lost);
    init_tlm(ML_X8, NULL, 4.0f, 0u); CHECK(!fc_motors(&m), "no telemetry, no record");
}

/* a quad, and the ground */
static void test_others(void)
{
    start(ML_QUAD_X, 4.0f, 300); S.stop[1] = 1u; run(400);
    CHECK(!S.out && !ml_left(), "quad: nothing to go on with");
    for (uint8_t id = 0; id < ML_COUNT; ++id) {
        init_tlm(id, NULL, 4.0f, 1u); S.stop[1] = 1u; arm(); CHECK(state().armed, "armed"); run(1500);
        CHECK(S.stopped == 1 && S.stopped_arg == 2 && S.disarmed == 1 && S.cause == PV2_DISARM_MOTOR && !ml_left(), "%s on the ground: event %d, cause %d", k_name[id], S.stopped, S.cause);
    }
}

/* a turn that nobody controls is not a crash */
static void test_turning(void)
{
    for (uint8_t turns = 0; turns < 2u; ++turns) {
        cd_t c; cd_reset(&c); uint8_t r = CD_NONE;
        const cd_in_t in = { .floor = FN_FAR, .flying = 1u, .turns = turns, .q = { 1, 0, 0, 0 }, .w = { 0, 0, 20.0f }, .thrust = 0.3f, .hover = 0.3f, .top = 0.8f };
        for (int i = 0; i < 2000 && !r; ++i) r = cd_step(&c, &in, 1u);
        CHECK(r == (turns ? CD_NONE : CD_SPIN), "turning at 20 rad/s, heading %s: rule %u", turns ? "not controlled" : "controlled", r);
    }
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    test_layouts();
    test_mixer();
    test_witness();
    test_every_motor();
    test_pilot();
    test_lands();
    test_false();
    test_others();
    test_record();
    test_turning();
    printf("motor out: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
