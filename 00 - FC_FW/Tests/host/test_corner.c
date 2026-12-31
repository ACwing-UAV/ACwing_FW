/* Corner cases of the flight core on the vertical simulation: hands, a blind ToF, commands at the wrong moment */
#include "vert_sim.h"

#define HOVER 0.195f                     /* normalised hover thrust of a powerful frame */
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static fc_state_t state(void) { fc_state_t st; fc_snapshot(&st); return st; }
static void mode(sim_t *s, uint8_t m) { cmd(PV2_OP_SET_MODE, &m, 1); run(s, 8); }
static const uint8_t k_magic[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };

/* armed in ALT_HOLD, no TAKEOFF: a hand lifts it by 0.3 m, or the barometer drifts by 0.5 m */
static void test_no_takeoff(uint8_t fitted, float drift)
{
    sim_t s; sim_init(&s, HOVER, HOVER, fitted); mode(&s, PV2_MODE_ALT_HOLD); arm(&s); run(&s, 500);
    float top = 0.0f;
    for (int k = 0; k < 3000; ++k) {
        if (drift > 0.0f) s.baro_off = fminf(drift, drift * (float)k / 2000.0f);
        else { s.pl.p[2] = fminf(0.3f, 0.3e-3f * (float)k); s.pl.v[2] = 0.0f; }
        step_1ms(&s);
        if (drift <= 0.0f) s.a_sum = 0.0f;
        top = fmaxf(top, s.thrust);
    }
    CHECK(state().armed && !state().in_air && top < 0.01f, "no TAKEOFF, sensors %u, drift %.1f: motors at idle (in air %u, collective %.2f)",
          fitted, (double)drift, state().in_air, (double)top);
}

/* LAUNCH waits in the hand: a mode change does not start the motors */
static void test_launch_mode(uint8_t from, uint8_t to)
{
    sim_t s; sim_init(&s, HOVER, HOVER, BARO | TOF); mode(&s, from); run(&s, 1500);
    cmd(PV2_OP_LAUNCH, k_magic, 2); run(&s, 200);
    CHECK(state().autom == PV2_AUTO_LAUNCH, "LAUNCH waits");
    s.thr = 0; run(&s, 80); mode(&s, to); run(&s, 400);
    fc_setpoint_t sp; fc_setpoint(&sp);
    CHECK(sp.motors_off && s.thrust < 0.01f && state().mode == from, "mode %u -> %u in the hand: motors stopped (collective %.2f)", from, to, (double)s.thrust);
}

/* the ToF reads 0 mm, "not valid", for ever: a covered lens */
static void test_covered(uint8_t land, float h)
{
    sim_t s; sim_init(&s, HOVER, HOVER, BARO | TOF); arm(&s); takeoff(&s, 300); run(&s, 9000);
    if (h > 3.0f) { s.thr = 700; while (s.pl.p[2] < h) step_1ms(&s); s.thr = 0; run(&s, 3000); }
    const float h0 = s.pl.p[2];
    float vmin = 0.0f;
    if (land) cmd(PV2_OP_LAND, NULL, 0);
    s.src = BARO; s.contact = 0u;
    for (uint32_t k = 0; k < (land ? 25000u : 30000u); ++k) {
        if (s.t % 32u == 0u) alt_est_tof(&s.est, 0.0f, 0u, 1.0f);
        step_1ms(&s);
        vmin = fminf(vmin, s.pl.v[2]);
    }
    if (land) CHECK(!state().in_air && s.pl.p[2] < 0.02f && vmin > -1.2f, "LAND from %.1f m: down, at most %.1f m/s", (double)h0, (double)-vmin);
    else      CHECK(fabsf(s.pl.p[2] - h0) < 0.8f, "hover at %.1f m for 30 s: %.1f m", (double)h0, (double)s.pl.p[2]);
}

/* HOLD while the motors spool up: the take-off goes on, or is given up as without HOLD */
static void test_hold_early(float mass)
{
    sim_t s; sim_init(&s, HOVER, HOVER, BARO | TOF); s.pl.mass *= mass; arm(&s); takeoff(&s, 150); run(&s, 200);
    cmd(PV2_OP_HOLD, NULL, 0); run(&s, 9000);
    if (mass > 1.1f) CHECK(!state().in_air && s.n_aborted == 1 && s.thrust < 0.01f, "too heavy: given up (in air %u)", state().in_air);
    else             CHECK(state().in_air && fabsf(s.pl.p[2] - 1.5f) < 0.2f, "HOLD in the spool-up: hovers at %.2f m", (double)s.pl.p[2]);
}

/* armed without a height, 1 m above the place of the last flight; the height comes back */
static void test_old_ground(void)
{
    sim_t s; sim_init(&s, HOVER, HOVER, BARO); mode(&s, PV2_MODE_ALT_HOLD); arm(&s); takeoff(&s, 150); run(&s, 6000);
    s.floor = 1.0f; cmd(PV2_OP_LAND, NULL, 0); run(&s, 12000);
    CHECK(!state().armed, "first flight over");
    mode(&s, PV2_MODE_ANGLE);
    s.src = 0u; s.floor = 2.0f; s.pl.p[2] = 2.0f; run(&s, 4000);
    s.thr = -1000; run(&s, 100); cmd(PV2_OP_ARM, k_magic, 2); run(&s, 50);
    CHECK(state().armed && !s.est.valid, "armed without a height");
    s.src = BARO; run(&s, 3000);
    CHECK(s.est.valid && !state().in_air, "the height is back: still on the ground");
}

/* the millisecond counter starts again in flight, after 49.7 days: link loss with its hover, landing, auto disarm */
static void test_clock_wrap(uint32_t before)
{
    sim_t s; sim_init(&s, HOVER, HOVER, BARO | TOF); (void)set(10, 0.0f); (void)set(11, 1.0f); s.t = 0u - before;
    arm(&s); takeoff(&s, 150); run(&s, 7000);
    CHECK(fabsf(s.pl.p[2] - 1.5f) < 0.2f, "wrap after %u ms: hovers (%.2f m)", (unsigned)before, (double)s.pl.p[2]);
    s.app = 0u; run(&s, 3000);
    CHECK(state().autom == PV2_AUTO_HOLD, "link lost: hover (auto %u)", state().autom);
    run(&s, 25000);
    CHECK(!state().armed && s.pl.p[2] < 0.02f && s.v_contact < 1.0f, "then down and disarmed (contact %.1f m/s)", (double)s.v_contact);
}

int main(void)
{
    test_no_takeoff(BARO | TOF, 0.0f); test_no_takeoff(BARO, 0.0f); test_no_takeoff(BARO, 0.5f);
    test_launch_mode(PV2_MODE_ALT_HOLD, PV2_MODE_ANGLE); test_launch_mode(PV2_MODE_ANGLE, PV2_MODE_ALT_HOLD); test_launch_mode(PV2_MODE_ALT_HOLD, PV2_MODE_ACRO);
    test_covered(1u, 3.0f); test_covered(1u, 10.0f); test_covered(0u, 10.0f);
    test_hold_early(1.0f); test_hold_early(1.6f);
    test_old_ground();
    static const uint32_t wrap[] = { 1000u, 4000u, 8500u, 12000u, 20000u };
    for (unsigned i = 0; i < sizeof wrap / sizeof *wrap; ++i) test_clock_wrap(wrap[i]);
    printf("corner: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
