/**
 * Vertical closed loop, two frames: fc_core + cascade law + mixer + hover estimate + altitude filter (alt_est) with
 * noisy sensors, on the plants of plant6.h (level, vertical axis only). Hover thrust 0.09 .. 0.30 (Mech B1 with
 * margins, ASSUMED plant) and 0.51 (the 1S bench vehicle), with ToF + baro, baro only, no height at all, and the
 * height sources dying in flight. After the app falls silent the drone must descend and disarm in every case.
 *
 * vert_test -v prints every run.
 */
#include "vert_sim.h"

/* the app falls silent: descend, touch, disarm */
static void silent_lands(sim_t *s, const char *name, float hover, float v_max, uint32_t max_ms, uint32_t max_after_contact)
{
    const uint32_t t0 = s->t;
    const float h0 = s->pl.p[2];
    fc_state_t st; fc_snapshot(&st);
    CHECK(h0 > 0.5f && st.in_air, "%s, hover %.2f: flying before the silence (h %.2f)", name, hover, h0);
    s->app = 0u; s->h_max = h0; s->contact = 0u;
    while (s->t - t0 < 45000u && !s->n_disarmed) step_1ms(s);
    const uint32_t td = s->n_disarmed ? s->t_disarm - t0 : 99999u;
    if (s_verbose || !s->n_disarmed || !s->contact)
        printf("  %-26s hover %.2f est %.3f: from %.2f m, max %.2f m, contact %.2f s at %.2f m/s, disarm %.2f s\n", name, hover,
               st.hover, h0, s->h_max, s->contact ? (s->t_contact - t0) * 1e-3 : -1.0, s->v_contact, s->n_disarmed ? td * 1e-3 : -1.0);
    CHECK(s->h_max < h0 + 0.5f, "%s, hover %.2f: no climb (%.2f -> %.2f m)", name, hover, h0, s->h_max);
    CHECK(s->contact && s->v_contact < v_max, "%s, hover %.2f: reaches the floor at %.2f m/s", name, hover, s->v_contact);
    CHECK(s->n_disarmed == 1 && s->pl.p[2] <= 0.0f && s->t_disarm > s->t_contact, "%s, hover %.2f: disarmed on the floor (h %.2f)", name, hover, s->pl.p[2]);
    CHECK(td < max_ms, "%s, hover %.2f: disarmed after %u ms", name, hover, (unsigned)td);
    CHECK(s->n_disarmed && s->t_disarm - s->t_contact < max_after_contact, "%s, hover %.2f: %u ms from the contact to the disarm", name, hover, (unsigned)(s->t_disarm - s->t_contact));
}

#define OL_END (1000u + FC_LAND_OL_MS + 500u)    /* fsAppShort + the cap of the LAND without a height */

/* flying at 1.75 m with the sources of `fitted`; `dies` stop at the silence (or 0) */
static void one(const char *name, float hover, float seed, uint8_t fitted, uint8_t dies)
{
    sim_t s; sim_init(&s, hover, seed, fitted);
    if (!fitted) fly_by_hand(&s, 1.75f, 8000);
    else { arm(&s); takeoff(&s, 175); run(&s, 9000); }
    s.src &= (uint8_t)~dies;
    if (fitted && s.src == 0u) run(&s, 400);                     /* the loss is known before the silence */
    const uint8_t open_loop = (uint8_t)(s.src == 0u);
    if (open_loop) silent_lands(&s, name, hover, 2.6f, OL_END, OL_END);
    else silent_lands(&s, name, hover, 1.0f, 12000u, 4000u);
}

static void test_silence(void)
{
    static const float hover[] = { 0.09f, 0.12f, 0.16f, 0.195f, 0.25f, 0.30f, 0.51f };
    for (unsigned i = 0; i < sizeof hover / sizeof hover[0]; ++i) {
        const float h = hover[i];
        one("ToF + baro", h, h * 1.2f, BARO | TOF, 0u);
        one("baro only", h, h * 0.8f, BARO, 0u);
        one("no height at all", h, h, 0u, 0u);
        one("ToF dies, baro left", h, h, BARO | TOF, TOF);
        one("all heights die", h, h * 1.2f, BARO | TOF, BARO | TOF);
    }
    one("baro only, seed 0.51", 0.195f, 0.51f, BARO, 0u);        /* the parameter never set on the new frame */
    { char n[] = "B1 mass, ToF + baro"; one(n, PLANT_B1_MASS * G0 / (4.0f * 2.88f), 0.20f, BARO | TOF, 0u); }
}

/* the height dies while the automatic LAND is descending, and comes back in another run */
static void test_dies_in_land(void)
{
    const float hover[] = { 0.12f, 0.195f, 0.51f };
    for (int i = 0; i < 3; ++i) {
        for (int back = 0; back < 2; ++back) {
            sim_t s; sim_init(&s, hover[i], hover[i], BARO);
            arm(&s); takeoff(&s, 300); run(&s, 12000);
            const uint32_t t0 = s.t; const float h0 = s.pl.p[2];
            s.app = 0u; run(&s, 2000);
            s.src = 0u; s.h_max = 0.0f;
            if (back) { run(&s, 700); s.src = BARO; }
            while (s.t - t0 < 45000u && !s.n_disarmed) step_1ms(&s);
            if (s_verbose) printf("  dies in LAND%s hover %.3f: from %.2f m, contact %.2f s at %.2f m/s, disarm %.2f s\n", back ? ", comes back," : ",",
                                  hover[i], h0, (s.t_contact - t0) * 1e-3, s.v_contact, (s.t_disarm - t0) * 1e-3);
            CHECK(s.h_max < h0 + 0.1f && s.contact && s.v_contact < 2.9f, "height dies in LAND (back %d), hover %.3f: descends (max %.2f, %.2f m/s)", back, hover[i], s.h_max, s.v_contact);
            CHECK(s.n_disarmed == 1 && s.t_disarm > s.t_contact && s.t_disarm - t0 < 2500u + OL_END, "height dies in LAND (back %d), hover %.3f: disarmed", back, hover[i]);
        }
    }
}

/* the app is there and commands LAND without a height: at the end of the cap the motors stop, they do not idle on */
static void test_land_cap(void)
{
    sim_t s; sim_init(&s, 0.195f, 0.195f, 0u);
    (void)set(3, 10.0f);                                         /* autoDisarm: must not matter here */
    fly_by_hand(&s, 1.5f, 6000);
    s.thr = 0;
    cmd(PV2_OP_LAND, NULL, 0);
    const uint32_t t0 = s.t;
    while (s.t - t0 < 40000u && !s.n_disarmed) step_1ms(&s);
    CHECK(s.n_disarmed == 1 && s.cause == PV2_DISARM_LANDED && s.n_landed == 1, "LAND without a height: LANDED and DISARMED (%d, cause %d)", s.n_disarmed, s.cause);
    CHECK(s.t_disarm - t0 > FC_LAND_OL_MS && s.t_disarm - t0 < FC_LAND_OL_MS + 50u, "LAND without a height: disarm at the cap (%u ms)", (unsigned)(s.t_disarm - t0));
}

/* what else reads the height: a loss with the pilot there must not stop the motors or give full thrust */
static void test_loss_consumers(void)
{
    /* ALT_HOLD, stick fully down / fully up when the height dies: a moderate collective, still flying */
    for (int dir = -1; dir <= 1; dir += 2) {
        sim_t s; sim_init(&s, 0.195f, 0.195f, BARO);
        arm(&s); takeoff(&s, 300); s.thr = 0; run(&s, 11000);
        s.src = 0u; run(&s, 250);
        s.thr = (int16_t)(1000 * dir);
        float lo = 1.0f, hi = 0.0f;
        for (int k = 0; k < 1600; ++k) {
            step_1ms(&s);
            if (k > 500 && s.pl.p[2] > 0.0f) { if (s.thrust < lo) lo = s.thrust; if (s.thrust > hi) hi = s.thrust; }
        }
        CHECK(lo > 0.195f * 0.6f && hi < 0.195f * 1.4f, "ALT_HOLD, stick %+d, height lost: collective %.3f .. %.3f", dir, lo, hi);
    }
    /* TAKEOFF, before the lift-off: aborted, idle on the ground (not an open-loop hover on the floor) */
    {
        sim_t s; sim_init(&s, 0.195f, 0.195f, BARO);
        arm(&s); s.src = 0u; run(&s, 150);
        takeoff(&s, 150); run(&s, 1000);
        fc_state_t st; fc_snapshot(&st);
        CHECK(s.n_aborted == 1 && !st.in_air && s.thrust < 0.01f && s.pl.p[2] < 0.05f, "TAKEOFF, height lost before the lift-off: aborted (%d, in air %u, thrust %.3f)", s.n_aborted, st.in_air, s.thrust);
    }
    /* the same in ANGLE with the stick at the centre, which is the hover thrust there: the motors stay at idle until the
     * stick has been at the bottom. 0: the heights are lost on the floor, 1: too heavy to lift (6 s) */
    for (int heavy = 0; heavy < 2; ++heavy) {
        const uint8_t angle = PV2_MODE_ANGLE;
        sim_t s; sim_init(&s, 0.195f, 0.2f, BARO | TOF);
        s.thr = -1000; run(&s, 200); cmd(PV2_OP_SET_MODE, &angle, 1); arm(&s);
        if (heavy) s.pl.mass *= 3.0f;
        takeoff(&s, 100); run(&s, 200); s.thr = 0; run(&s, 200);
        if (!heavy) s.src = 0u;
        for (int k = 0; k < 7000 && !s.n_aborted; ++k) step_1ms(&s);
        run(&s, 8);
        float hi = 0.0f;
        for (int k = 0; k < 3000; ++k) { step_1ms(&s); if (s.thrust > hi) hi = s.thrust; }
        fc_state_t st; fc_snapshot(&st);
        CHECK(s.n_aborted == 1 && !st.in_air && st.armed && hi < 0.01f && s.pl.p[2] < 0.01f, "TAKEOFF aborted in ANGLE, stick centred, %s: idle (thrust %.3f, h %.2f, in air %u)",
              heavy ? "too heavy" : "heights lost", hi, s.pl.p[2], st.in_air);
        s.thr = -1000; run(&s, 100); s.thr = 100; run(&s, 100);
        CHECK(s.thrust > 0.15f, "after the stick at the bottom: flight by hand again (thrust %.3f)", s.thrust);
    }
    /* the heights lost while the drone leaves the floor. Under FC_LIFTOFF_DH when that is noticed: aborted, it drops these
     * few cm. Above: the open-loop hover, as in flight */
    int drops = 0;
    for (int k0 = 0; k0 < 12; ++k0) {
        sim_t s; sim_init(&s, 0.195f, 0.2f, BARO | TOF);
        arm(&s); takeoff(&s, 150);
        for (int k = 0; k < 6000 && s.pl.v[2] < 0.01f + 0.02f * (float)k0; ++k) step_1ms(&s);
        s.src = 0u; s.contact = 0u;
        for (int k = 0; k < 1000 && !s.n_aborted; ++k) step_1ms(&s);
        if (!s.n_aborted) continue;
        s.h_max = 0.0f; run(&s, 1500);
        drops += s.h_max > 0.03f;
        CHECK(s.h_max < 0.25f && s.pl.p[2] < 0.01f && s.v_contact < 2.0f && s.thrust < 0.01f, "heights lost at the lift-off: down from %.2f m at %.1f m/s, idle (%.3f)", s.h_max, s.v_contact, s.thrust);
    }
    CHECK(drops > 0, "aborted a few cm above the floor at least once");
    /* the height comes back in ALT_HOLD: hold where the drone is now, not a jump to the old height */
    {
        sim_t s; sim_init(&s, 0.195f, 0.195f, BARO | TOF);
        arm(&s); takeoff(&s, 200); run(&s, 9000);
        s.src = 0u; s.thr = -500; run(&s, 1600);
        s.thr = 0; run(&s, 100);
        const float h1 = s.pl.p[2];
        s.src = BARO | TOF; s.h_max = 0.0f; run(&s, 3000);
        CHECK(h1 < 1.9f && s.h_max < h1 + 0.3f, "height back: holds from %.2f m (max %.2f)", h1, s.h_max);
    }
}

/* the altitude filter itself: valid and the ToF flags expire, and come back */
static void test_validity(void)
{
    alt_est_cfg_t c; alt_est_default_cfg(&c);
    alt_est_t e; alt_est_init(&e, &c);
    const float dt = 1.0f / 240.0f, p0 = 101325.0f;
    for (int k = 0; k < 480; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, p0); if (k % 8 == 0) alt_est_tof(&e, 1.0f, 1, 1.0f); }
    CHECK(e.valid && e.tof_valid, "both sources: valid");
    for (int k = 0; k < 48; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, p0); }
    CHECK(e.valid && e.tof_valid, "200 ms without ToF: still valid");
    for (int k = 0; k < 48; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, p0); }
    CHECK(e.valid && !e.tof_valid, "400 ms without ToF: tof_valid expired, the baro keeps the height valid");
    for (int k = 0; k < 96; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, NAN); }
    CHECK(!e.valid, "baro without good samples for 400 ms: not valid");
    int first = -1;
    for (int k = 0; k < 240; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, p0); if (e.valid && first < 0) first = k; }
    CHECK(first > 48 && first < 120, "valid again only after a steady return (%d steps)", first);
    alt_est_tof(&e, 0.012f, 0, 1.0f);
    for (int k = 0; k < 96; ++k) { alt_est_predict(&e, 0, dt); if (k % 5 == 0) alt_est_baro(&e, p0); }
    CHECK(!e.tof_ground, "a ToF silent after a ground reading: tof_ground expired");
    /* ToF alone (no barometer): out of range is no height */
    alt_est_init(&e, &c);
    for (int k = 0; k < 240; ++k) { alt_est_predict(&e, 0, dt); if (k % 8 == 0) alt_est_tof(&e, 1.0f, 1, 1.0f); }
    CHECK(e.valid, "ToF alone: valid");
    for (int k = 0; k < 96; ++k) { alt_est_predict(&e, 0, dt); if (k % 8 == 0) alt_est_tof(&e, 5.0f, 1, 1.0f); }
    CHECK(!e.valid && !e.tof_valid, "ToF alone, out of range for 400 ms: not valid");
}

/* hoverThr: the new range, and stored values that do not fit */
static void test_param(void)
{
    params_defaults();
    CHECK(set(80, 0.20f) == PV2_ACK_OK && set(80, 0.08f) == PV2_ACK_OK && set(80, 0.85f) == PV2_ACK_OK, "hoverThr 0.08 .. 0.85 accepted");
    CHECK(set(80, 0.07f) != PV2_ACK_OK && set(80, 0.86f) != PV2_ACK_OK, "outside refused");
    const float bad[] = { 0.0f, 0.05f, 0.9f, -1.0f, NAN };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) {
        float v[PARAM_COUNT]; params_defaults(); params_get_all(v);
        v[P_HOVER_THR] = bad[i];
        params_load(v, PARAM_COUNT);
        CHECK(PARAM(P_HOVER_THR) == g_param_def[P_HOVER_THR].def, "stored hoverThr %.2f: the default", bad[i]);
    }
}

/* the fractions of the hover thrust give the absolute numbers used until firmware 0.16.10 at the hover of the bench
 * vehicle, within 0.6 %; the clamp of the estimate and the range of the parameter are the same */
static void test_bench_numbers(void)
{
    const struct { const char *n; float k, old; } c[] = {
        { "kp_v", AC_KP_V_K, 0.25f }, { "ki_v", AC_KI_V_K, 0.15f }, { "i_lim", AC_I_LIM_K, 0.15f }, { "thr_min", AC_THR_MIN_K, 0.05f },
        { "ramp start", FC_TAKEOFF_THR0_K, 0.10f }, { "ramp", FC_TAKEOFF_RAMP_K, 0.40f }, { "touchdown margin", FC_TOUCH_DTHR_K_NO_TOF, 0.15f },
        { "hover sqrt(q)", HOVER_EST_SQRT_Q_K, 0.012f }, { "hover sigma0", HOVER_EST_SIGMA0_K, 0.1f },
        { "warning low", HOVER_EST_WARN_LO_K, 0.35f }, { "warning high", HOVER_EST_WARN_HI_K, 0.75f } };
    for (unsigned i = 0; i < sizeof c / sizeof c[0]; ++i)
        CHECK(fabsf(c[i].k * 0.51f / c[i].old - 1.0f) < 0.006f, "%s at 0.51: %.4f, was %.4f", c[i].n, c[i].k * 0.51f, c[i].old);
    CHECK(g_param_def[P_HOVER_THR].min == HOVER_EST_MIN && g_param_def[P_HOVER_THR].max == HOVER_EST_MAX, "range of hoverThr = clamp of the estimate");
}

/* motorMax below what a fast climb asks for: the hover estimate does not learn from thrust the motors did not give */
static void test_motor_limit(void)
{
    sim_t s; sim_init(&s, 0.40f, 0.40f, BARO | TOF);
    (void)set(82, 0.70f); (void)set(6, 5.0f);                    /* motorMax, maxClimb */
    const mixer_cfg_t m = { 0.05f, 1.0f, 0.70f, NULL };
    const float lim = mixer_ceiling(&m, VCELL);                  /* 11 % above the hover */
    arm(&s); takeoff(&s, 200); s.thr = 0; run(&s, 8000);
    fc_state_t st; float top = 0.0f, worst = 0.0f;
    s.thr = 1000;
    for (int k = 0; k < 5000; ++k) {
        step_1ms(&s); fc_snapshot(&st);
        if (s.thrust > top) top = s.thrust;
        const float e = fabsf(st.hover / 0.40f - 1.0f); if (e > worst) worst = e;
    }
    s.thr = 0; const float h0 = s.pl.p[2]; s.h_max = 0.0f; run(&s, 4000);
    if (s_verbose) printf("  motor limit: collective %.3f, hover off by %.1f %%, overshoot %.2f m\n", top, worst * 100.0f, s.h_max - h0);
    CHECK(fabsf(top - lim) < 0.001f, "the vertical loop stops at the motor limit (%.3f)", top);
    CHECK(worst < 0.06f, "hover estimate off by %.1f %%", worst * 100.0f);
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1;
    test_validity();
    test_param();
    test_bench_numbers();
    test_silence();
    test_dies_in_land();
    test_land_cap();
    test_loss_consumers();
    test_motor_limit();
    printf("vert: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
