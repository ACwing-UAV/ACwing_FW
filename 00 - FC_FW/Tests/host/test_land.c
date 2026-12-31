/**
 * The landing that is not given back (land_lock.c, HANDOVER_INDOOR F1, F7, F8), in closed loop on the vertical
 * simulation of vert_sim.h, and what stays as it was outdoors. land_test -v prints the landings without a height.
 */
#include "vert_sim.h"
#include "flight_rec.h"
#include "land_lock.h"

#define HOVER 0.195f        /* Mech B1 */

static int s_ev20, s_ev20_arg;

static fc_state_t state(void) { fc_state_t st; fc_snapshot(&st); return st; }
static uint8_t    autom(void) { return state().autom; }

/* one command with the app alive; result << 8 | reason */
static int ask(sim_t *s, uint8_t op, const void *p, uint8_t n)
{
    fc_res_t r;
    while (fc_take_result(&r)) { }
    app_send(s);
    cmd(op, p, n);
    run(s, 4);
    return fc_take_result(&r) ? (r.result << 8 | r.reason) : -1;
}
#define OK_NONE   (PV2_ACK_OK << 8 | PV2_R_NONE)
#define REJ_NONE  (PV2_ACK_REJECTED << 8 | PV2_R_NONE)
static int set_mode(sim_t *s, uint8_t m) { return ask(s, PV2_OP_SET_MODE, &m, 1); }

static void fly(sim_t *s, uint8_t indoor, int fs_short, int fs_long, uint16_t cm)
{
    sim_init(s, HOVER, 0.20f, BARO | TOF);
    (void)set(34, indoor ? 1.0f : 2.0f);
    (void)set(10, (float)fs_short); (void)set(11, (float)fs_long);
    (void)set(3, 10.0f);                                    /* autoDisarm: time to look at the drone on the floor */
    s_ev20 = 0;
    arm(s); takeoff(s, cm); run(s, 7000);
    CHECK(state().in_air && autom() == PV2_AUTO_NONE, "flying (auto %d, h %.2f)", autom(), s->pl.p[2]);
}

/* vert_sim.h empties the event queue: EVENT 20 is seen by the callback of the flight core */
static void on_event(const fc_event_t *e) { if (e->code == PV2_E_FAILSAFE_APP_LINK) { s_ev20++; s_ev20_arg = e->arg; } }

static uint32_t silence_ms(void) { return state().silence_ms; }

/* ------------------------------------------------------------ the module */
static void test_module(void)
{
    ll_t l = { 0 };
    ll_ordered(&l, 0u);
    CHECK(!ll_keeps(&l, 1u) && !ll_silent(&l, 0u, UINT32_MAX) && !ll_keeps(&l, 1u), "outdoors: nothing");
    CHECK(!ll_silent(&l, 1u, 1000u) && !ll_keeps(&l, 1u), "indoors, 1000 ms: not yet");
    CHECK(ll_silent(&l, 1u, 1001u) && ll_keeps(&l, 1u) && !ll_keeps(&l, 0u), "1001 ms: LAND, locked; nothing to keep when it does not land");
    CHECK(!ll_silent(&l, 1u, 0u) && ll_keeps(&l, 1u), "the link back does not release it");
    ll_release(&l); CHECK(!ll_keeps(&l, 1u), "released");
    ll_ordered(&l, 1u); CHECK(ll_keeps(&l, 1u), "ordered by the app: locked");
    CHECK(ll_blind_ms(1u, 20000u) == 8000u && ll_blind_ms(0u, 20000u) == 20000u, "without a height: 8 s indoors, the outdoor limit outdoors");
}

/* ------------------------------------------------------------ F1: 1 s of silence, every setting, mode and action */
static void silent_from(uint8_t indoor_mode, int start, int fs_short, int fs_long)
{
    sim_t s; fly(&s, 1u, fs_short, fs_long, 150);
    s.thr = 0;
    CHECK(set_mode(&s, indoor_mode) == OK_NONE, "mode %u", indoor_mode);
    if (start == PV2_AUTO_HOLD) CHECK(ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE && autom() == PV2_AUTO_HOLD, "HOLD");
    if (start == PV2_AUTO_LAND) CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE && autom() == PV2_AUTO_LAND, "LAND");
    s.app = 0u; s.h_max = 0.0f;
    const float h0 = s.pl.p[2];
    int early = 0, replaced = 0, late = 0;
    while (state().in_air && s.t < 60000u) {
        step_1ms(&s);
        const uint32_t sil = silence_ms();
        const uint8_t a = autom();
        if (!state().in_air) break;
        if (sil <= 1000u && a != start) early++;
        if (sil > 1000u && a != PV2_AUTO_LAND) { if (sil < 1010u) late++; else replaced++; }
    }
    CHECK(!early && !replaced && !late, "mode %u, from auto %d, fsAppShort %d, fsAppLong %d: LAND at 1 s and to the end (%d, %d, %d)", indoor_mode, start, fs_short, fs_long, early, late, replaced);
    CHECK(s.contact && s.v_contact < 0.8f && s.h_max < h0 + 0.3f, "lands softly (%.2f m/s, max %.2f m)", s.v_contact, s.h_max);
    CHECK(s_ev20 == 1 && s_ev20_arg == PV2_AUTO_LAND, "EVENT 20 once, with LAND (%d, %d)", s_ev20, s_ev20_arg);
    run(&s, 3500);
    CHECK(s.n_disarmed == 1 && s.cause == PV2_DISARM_APP_LINK, "then disarmed (%d, cause %d)", s.n_disarmed, s.cause);
}

static void test_silence(void)
{
    static const uint8_t mode[] = { PV2_MODE_ANGLE, PV2_MODE_ALT_HOLD };
    static const int start[] = { PV2_AUTO_NONE, PV2_AUTO_HOLD, PV2_AUTO_LAND };
    for (int m = 0; m < 2; ++m) for (int a = 0; a < 3; ++a) for (int sh = 0; sh < 2; ++sh) for (int lo = 0; lo < 3; ++lo)
        silent_from(mode[m], start[a], sh, lo);
    /* during the take-off */
    sim_t s; fly(&s, 1u, 0, 0, 50);
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE, "LAND"); run(&s, 5000);
    CHECK(!state().in_air && state().armed, "on the floor, armed");
    takeoff(&s, 200); run(&s, 500);
    CHECK(autom() == PV2_AUTO_TAKEOFF, "taking off");
    s.app = 0u; run(&s, 1100);
    CHECK(autom() == PV2_AUTO_LAND, "silence during TAKEOFF: LAND (auto %d)", autom());
}

/* ------------------------------------------------------------ F8: who ends it */
static void stays_locked(sim_t *s, const char *why)
{
    CHECK(ask(s, PV2_OP_HOLD, NULL, 0) == REJ_NONE && autom() == PV2_AUTO_LAND, "%s: HOLD refused", why);
    CHECK(ask(s, PV2_OP_RTH, NULL, 0) == REJ_NONE && autom() == PV2_AUTO_LAND, "%s: RTH refused", why);
    CHECK(ask(s, PV2_OP_DISARM, NULL, 0) == (PV2_ACK_REJECTED << 8 | PV2_R_NOT_LANDED), "%s: DISARM as before", why);
    CHECK(set_mode(s, PV2_MODE_ACRO) == (PV2_ACK_REJECTED << 8 | PV2_R_INDOOR) && autom() == PV2_AUTO_LAND, "%s: a refused SET_MODE does not end it", why);
    const uint16_t cm = 100;
    CHECK(ask(s, PV2_OP_TAKEOFF, &cm, 2) == (PV2_ACK_REJECTED << 8 | PV2_R_NOT_LANDED) && autom() == PV2_AUTO_LAND, "%s: TAKEOFF in the air refused, it goes on", why);
    int bad = 0;
    for (int k = 0; k < 300; ++k) { s->thr = (int16_t)((k / 50) & 1 ? 1000 : -1000); step_1ms(s); bad += autom() != PV2_AUTO_LAND; }
    s->thr = 0;
    CHECK(!bad, "%s: the sticks do not end it", why);
}

static void test_lock(void)
{
    sim_t s;
    /* the link back before 1 s: nothing happens */
    fly(&s, 1u, 0, 1, 250); s.thr = 0; run(&s, 80); s.app = 0u; run(&s, 940); s.app = 1u; run(&s, 500);
    CHECK(autom() == PV2_AUTO_NONE && ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE, "silence of 0.94 s: flying on");

    /* back during the landing, after 1.5 s and after 3.5 s */
    for (int late = 0; late < 2; ++late) {
        fly(&s, 1u, 0, 0, 280); s.thr = 0; run(&s, 80);
        s.app = 0u; run(&s, late ? 3500 : 1500); s.app = 1u; run(&s, 100);
        CHECK(!(state().failsafe & PV2_FS_APP_LINK), "link back");
        stays_locked(&s, late ? "link back after 3.5 s" : "link back after 1.5 s");
        s.app = 0u; run(&s, 1200);
        CHECK(autom() == PV2_AUTO_LAND, "silent again: still LAND");
        s.app = 1u; run(&s, 100);
        CHECK(set_mode(&s, state().mode) == OK_NONE && autom() == PV2_AUTO_NONE && state().in_air, "Resume (SET_MODE of the present mode): the pilot flies");
        const float h = s.pl.p[2]; run(&s, 1500);
        CHECK(fabsf(s.pl.p[2] - h) < 0.4f && state().in_air, "and the drone holds its height (%.2f, %.2f)", h, s.pl.p[2]);
        CHECK(ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE && autom() == PV2_AUTO_HOLD, "HOLD works again");
        s.app = 0u; run(&s, 1100);
        CHECK(autom() == PV2_AUTO_LAND, "and the next silence lands again");
    }

    /* ordered by the app, with the link there all the time */
    fly(&s, 1u, 0, 0, 280); s.thr = 0;
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE, "LAND");
    stays_locked(&s, "LAND of the app");
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE && autom() == PV2_AUTO_LAND, "LAND again: accepted, no change");
    CHECK(set_mode(&s, PV2_MODE_ANGLE) == OK_NONE && autom() == PV2_AUTO_NONE, "SET_MODE ends it");

    /* KILL, and nothing is left at the next arming */
    fly(&s, 1u, 0, 0, 150); CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE, "LAND");
    CHECK(ask(&s, PV2_OP_KILL, "KILL", 4) == OK_NONE && !s_motors && s.cause == PV2_DISARM_KILL, "KILL during the landing");
    s.thr = PILOT; run(&s, 2500); arm(&s); takeoff(&s, 150); run(&s, 6000);
    CHECK(state().in_air && ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE, "armed again: HOLD accepted");

    /* the rules are those of the arming */
    fly(&s, 1u, 0, 0, 200); (void)set(34, 2.0f);
    s.app = 0u; run(&s, 1100); CHECK(autom() == PV2_AUTO_LAND, "flightArea changed in flight: still indoors");
}

/* on the floor: the sticks do not start the motors again; TAKEOFF and SET_MODE do */
static void landed(sim_t *s)
{
    fly(s, 1u, 0, 0, 60);
    CHECK(set_mode(s, PV2_MODE_ANGLE) == OK_NONE, "ANGLE");
    s->thr = 0;
    CHECK(ask(s, PV2_OP_LAND, NULL, 0) == OK_NONE, "LAND");
    run(s, 5000);
    CHECK(!state().in_air && state().armed && s->thrust < 0.01f, "landed, armed, idle");
}
static float stick_down_up(sim_t *s)
{
    float mx = 0.0f;
    s->thr = -1000; run(s, 300); s->thr = 300;
    for (int k = 0; k < 500; ++k) { step_1ms(s); if (s->thrust > mx) mx = s->thrust; }
    s->thr = -1000; run(s, 40);
    return mx;
}
static void test_on_the_floor(void)
{
    sim_t s; const uint16_t cm = 80;
    landed(&s); CHECK(stick_down_up(&s) < 0.01f, "stick down and up: no thrust");
    CHECK(set_mode(&s, PV2_MODE_ANGLE) == OK_NONE, "SET_MODE"); CHECK(stick_down_up(&s) > 0.1f, "after SET_MODE the stick works");
    landed(&s); CHECK(ask(&s, PV2_OP_TAKEOFF, &cm, 2) == OK_NONE, "TAKEOFF accepted"); run(&s, 4000);
    CHECK(state().in_air && ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE, "TAKEOFF ends the lock");
    landed(&s); CHECK(ask(&s, PV2_OP_DISARM, NULL, 0) == OK_NONE && !state().armed, "DISARM on the floor");
    landed(&s); run(&s, 8000); CHECK(!state().armed && s.cause == PV2_DISARM_LANDED, "autoDisarm as before (cause %d)", s.cause);
    /* the next landing, by hand: nothing of the old lock is left */
    landed(&s); CHECK(ask(&s, PV2_OP_TAKEOFF, &cm, 2) == OK_NONE, "TAKEOFF"); run(&s, 4000);
    s.thr = -400; run(&s, 6000); s.thr = 0; run(&s, 40);
    CHECK(!state().in_air && state().armed, "landed by hand (in air %u)", state().in_air);
    for (int k = 0; k < 1500; ++k) { s.pl.p[2] = 0.3e-3f * (float)k; s.pl.v[2] = 0.0f; step_1ms(&s); s.a_sum = 0.0f; }
    run(&s, 8);
    CHECK(!state().in_air && autom() == PV2_AUTO_NONE && s.thrust < 0.01f, "lifted after a landing by hand: no LAND, motors at idle (in air %u, auto %d)", state().in_air, autom());
    /* lifted by hand, or the touchdown came too early: the landing goes on */
    landed(&s);
    for (int k = 0; k < 2000 && !state().in_air; ++k) { s.pl.p[2] = 0.3e-3f * (float)k; s.pl.v[2] = 0.0f; step_1ms(&s); s.a_sum = 0.0f; }     /* a hand lifts it */
    run(&s, 8);
    CHECK(state().in_air && autom() == PV2_AUTO_LAND, "off the floor again: LAND (in air %u, auto %d)", state().in_air, autom());
}

/* ------------------------------------------------------------ a landing of the battery is not locked by itself */
static void test_battery(void)
{
    sim_t s; sim_init(&s, HOVER, 0.20f, BARO | TOF);
    fc_config_t c; memset(&c, 0, sizeof c);
    c.sensors = PV2_S_IMU | PV2_S_BARO | PV2_S_TOF; c.n_motors = 4; c.motors_arm = motors_arm; c.batt_monitor = 1u;
    fc_init(&c); (void)set(34, 1.0f); (void)set(10, 0.0f); fc_set_ground_info(1, 0, 0);
    fc_batt_heartbeat(0u); s.t = 1u;
    const fc_batt_sig_t ok = { 0 }; (void)fc_batt_signal(&ok);
#define FLY(ms) for (uint32_t k = 0; k < (ms); ++k) { fc_batt_heartbeat(s.t); step_1ms(&s); }
    const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
    FLY(1500); cmd(PV2_OP_ARM, m, 2); FLY(100); takeoff(&s, 250); FLY(7000);
    fc_batt_sig_t low; memset(&low, 0, sizeof low); low.level = PV2_BATT_CRITICAL; low.present = 1u; low.cell_mv = 3300;
    (void)fc_batt_signal(&low); FLY(40);
    CHECK(autom() == PV2_AUTO_LAND && (state().failsafe & PV2_FS_BATTERY), "battery critical: LAND (auto %d)", autom());
    CHECK(ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE && autom() == PV2_AUTO_HOLD, "HOLD ends it, as before");
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE && ask(&s, PV2_OP_HOLD, NULL, 0) == REJ_NONE, "the LAND of the app is locked");
    s.app = 0u; FLY(1200); s.app = 1u; FLY(100);
    CHECK(ask(&s, PV2_OP_HOLD, NULL, 0) == REJ_NONE, "and stays locked after a silence");
#undef FLY
}

/* ------------------------------------------------------------ F7: without a height */
static float s_acc_err, s_ceiling, s_thr_max;          /* m/s^2; m, 0 = none; most collective in the last 7 s, x the estimate */
/* the true hover thrust is `k` x the estimate when both height sources die; returns the height at the motor stop */
static float blind(uint8_t indoor, float hover, float h, float k, uint32_t *ms, float *v_contact, float *t_contact)
{
    sim_t s; sim_init(&s, hover, hover, BARO | TOF);
    (void)set(34, indoor ? 1.0f : 2.0f); (void)set(31, 4.0f);
    arm(&s); takeoff(&s, (uint16_t)(h * 100.0f + 0.5f)); run(&s, 9000);
    s.src = 0u; s.thr = 0; run(&s, 400);
    s.pl.mass *= k;
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE, "LAND without a height");
    const uint32_t t0 = s.t; s.contact = 0u;
    s_thr_max = 0.0f;
    while (s.t - t0 < 30000u && !s.n_disarmed) {
        s.a_sum += s_acc_err;
        step_1ms(&s);
        if (s_ceiling > 0.0f && s.pl.p[2] > s_ceiling) {         /* against the ceiling: it stops, the accelerometer sees it */
            s.pl.p[2] = s_ceiling;
            if (s.pl.v[2] > 0.0f) { s.a_sum -= s.pl.v[2] * 1e3f; s.pl.v[2] = 0.0f; }
        }
        if (s.t - t0 > 1010u && s.thrust > s_thr_max * hover) s_thr_max = s.thrust / hover;
    }
    *ms = s.t_disarm - t0; *v_contact = s.contact ? s.v_contact : 0.0f; *t_contact = s.contact ? 1e-3f * (float)(s.t_contact - t0) : -1.0f;
    CHECK(s.n_disarmed == 1 && !s_motors && s.cause == PV2_DISARM_LANDED, "ends with the motors off (%d)", s.cause);
    return s.pl.p[2];
}

static void test_blind(void)
{
    static const float frame[] = { HOVER, 0.51f };             /* Mech B1, the bench vehicle */
    for (int f = 0; f < 2; ++f) for (int i = 0; i < 2; ++i) {
        static const float kk[] = { 1.30f, 1.10f, 1.0f, 0.95f, 0.90f, 0.85f, 0.80f, 0.75f, 0.70f };
        const float h = i ? 2.5f : 1.0f;
        for (unsigned j = 0; j < sizeof kk / sizeof kk[0]; ++j) {
            uint32_t ms; float v, t;
            const float cut = blind(1u, frame[f], h, kk[j], &ms, &v, &t);
            if (s_verbose) printf("  hover %.3f, blind LAND from %.1f m, true hover %.2f x the estimate: floor at %5.2f s, %.2f m/s; motors off at %.2f s, height %.2f m (then falls at %.1f m/s)\n",
                                  frame[f], h, kk[j], t, v, ms * 1e-3, cut, sqrtf(2.0f * G0 * cut));
            CHECK(ms > 7990u && ms < 8020u, "8 s indoors (%u)", (unsigned)ms);
            CHECK(cut <= 0.0f && t > 0.0f && t < 6.5f, "estimate up to 43 %% too high: on the floor before the limit (%.2f m, %.2f s)", cut, t);
            CHECK(v < 3.6f && s_thr_max < 0.852f, "impact %.2f m/s, never more than 0.85 x the estimate (%.3f)", v, s_thr_max);
        }
    }
    /* a ceiling at 2.8 m, and an accelerometer that is wrong by 1 m/s^2 */
    s_ceiling = 2.8f;
    for (int e = -1; e < 2; ++e) for (int i = 0; i < 2; ++i) for (int k = 0; k < 3; ++k) {
        uint32_t ms; float v, t; const float r = 0.7f + 0.15f * (float)k;
        s_acc_err = (float)e;
        const float cut = blind(1u, HOVER, i ? 2.5f : 1.0f, r, &ms, &v, &t);
        if (s_verbose) printf("  ceiling 2.8 m, accelerometer off by %+d m/s^2, from %.1f m, true hover %.2f x the estimate: floor at %5.2f s, %.2f m/s\n", e, i ? 2.5 : 1.0, r, t, v);
        CHECK(cut <= 0.0f && t > 0.0f && v < 3.6f, "accelerometer off by %d: on the floor (%.2f m, %.2f m/s)", e, cut, v);
    }
    /* one that is far off: no more thrust than before, no free fall */
    s_acc_err = -4.0f; { uint32_t ms; float v, t; (void)blind(1u, HOVER, 2.5f, 1.0f, &ms, &v, &t); CHECK(s_thr_max < 0.852f && t > 0.0f, "reads 4 m/s^2 too low: 0.85 x the estimate (%.3f)", s_thr_max); }
    s_acc_err = 6.0f;  { uint32_t ms; float v, t; (void)blind(1u, HOVER, 2.5f, 1.0f, &ms, &v, &t); CHECK(v < 5.0f, "reads 6 m/s^2 too high: 0.55 x the estimate at the least (%.2f m/s)", v); }
    s_acc_err = 0.0f; s_ceiling = 0.0f;
    uint32_t ms; float v, t; (void)blind(0u, HOVER, 2.0f, 1.0f, &ms, &v, &t);
    CHECK(ms > 19990u && ms < 20020u, "outdoors 20 s, as before (%u)", (unsigned)ms);
    (void)blind(0u, HOVER, 2.0f, 0.80f, &ms, &v, &t);
    CHECK(s_thr_max > 0.849f && t < 0.0f, "outdoors the thrust is not corrected (%.3f)", s_thr_max);
}

/* ------------------------------------------------------------ a hard contact: the vertical speed estimate is wrong for seconds */
static void test_hard_contact(void)
{
    static const float frame[] = { HOVER, 0.51f }, climb[] = { 1.0f, 2.0f, 3.0f };
    for (int f = 0; f < 2; ++f) for (int c = 0; c < 3; ++c) for (int in = 0; in < 2; ++in) for (int i = 0; i < 2; ++i) {
        sim_t s; sim_init(&s, frame[f], frame[f], BARO | TOF);
        (void)set(34, in ? 1.0f : 2.0f); (void)set(6, climb[c]); (void)set(3, 10.0f);
        arm(&s); takeoff(&s, i ? 250 : 100); run(&s, 7000);
        s.contact = 0u; s.thr = -1000;
        while (!s.contact && s.t < 30000u) { step_1ms(&s); if (!state().in_air) break; }
        CHECK(s.contact && state().in_air, "not landed in the air (%.2f m)", s.pl.p[2]);
        const uint32_t t0 = s.t; const float v = s.v_contact;
        while (state().in_air && s.t - t0 < 8000u) step_1ms(&s);
        if (s_verbose) printf("  hover %.3f, stick full down from %.1f m: floor at %.2f m/s, landed after %u ms\n", frame[f], i ? 2.5 : 1.0, v, (unsigned)(s.t - t0));
        CHECK(!state().in_air && s.t - t0 < 1700u, "contact at %.2f m/s: landed after %u ms", v, (unsigned)(s.t - t0));
        run(&s, 300); CHECK(s.thrust < 0.01f && s.pl.p[2] <= 0.0f, "idle");
    }
}

/* after the contact the stick goes to the centre, or LAND or HOLD: no jump (up to 0.23.1: 3.5 m after 2 m/s) */
static void test_no_jump(void)
{
    static const float frame[] = { HOVER, 0.51f };
    for (int f = 0; f < 2; ++f) for (int c = 1; c < 4; ++c) for (int src = 1; src <= 3; ++src)
    for (int what = 0; what < 3; ++what) for (uint32_t d = 20; d < 700; d = d * 3 / 2) {
        sim_t s; sim_init(&s, frame[f], frame[f], (uint8_t)src);
        (void)set(6, (float)c); (void)set(3, 10.0f);
        arm(&s); takeoff(&s, 200); run(&s, 6000);
        s.contact = 0u; s.thr = -1000;
        while (!s.contact && s.t < 30000u) step_1ms(&s);
        CHECK(s.contact && state().in_air, "a contact, not landed yet");
        run(&s, d); s.h_max = 0.0f; s.thr = 0;
        if (what) cmd(what == 1 ? PV2_OP_LAND : PV2_OP_HOLD, NULL, 0);
        run(&s, 3000);
        CHECK(s.h_max < ((src & TOF) ? 0.05f : 0.35f), "hover %.3f, sensors %d, contact at %d m/s, action %d after %u ms: up to %.2f m", frame[f], src, c, what, (unsigned)d, s.h_max);
    }
}

/* ------------------------------------------------------------ F10: the record of the flight */
static uint32_t s_record; static int s_records;
static void on_record(const fc_event_t *e) { if (e->code == PV2_E_FLIGHT_RECORD) { s_record = (uint32_t)e->arg; s_records++; } }
static void check_record(sim_t *s, const char *what, uint32_t lo, uint32_t hi, uint32_t gaps, uint32_t reason)
{
    const uint8_t kill[4] = { 0x4B, 0x49, 0x4C, 0x4C };
    s->app = 1u; run(s, 100); s_records = 0; cmd(PV2_OP_KILL, kill, 4); run(s, 100);
    const uint32_t ms = s_record & 0xFFFFu, g = (s_record >> 16) & 0xFFu, w = (s_record >> 24) & 0xFu;
    CHECK(s_records == 1 && ms >= lo && ms <= hi && g == gaps && w == reason && !(s_record >> 28), "%s: %d record, longest %u ms, %u gaps, reason %u", what, s_records, (unsigned)ms, (unsigned)g, (unsigned)w);
    cmd(PV2_OP_KILL, kill, 4); run(s, 100);
    CHECK(s_records == 1, "%s: one record for a flight, none for a KILL on the ground", what);
}
static void test_record(void)
{
    fr_t r; fr_arm(&r); r.longest_ms = 1234; r.gaps = 3; r.reason = FR_APP_LINK;
    CHECK(fr_pack(&r, 2u) == 0x230304D2, "as the app reads it (%08x)", (unsigned)fr_pack(&r, 2u));
    fr_silence(&r, 1u, 0xFFFFFFFFu); r.gaps = 255u; r.in_gap = 0u; fr_silence(&r, 1u, 300u);
    CHECK(r.longest_ms == 0xFFFFu && r.gaps == 255u && fr_pack(&r, 99u) > 0, "saturates");
    fr_arm(&r); fr_silence(&r, 0u, 5000u); CHECK(!r.longest_ms && !r.gaps, "the radio in control: the phone does not count");

    s_on_event = on_record;
    sim_t s;
    fly(&s, 1u, 0, 0, 150); check_record(&s, "no gap", 36, 60, 0, FR_NONE);
    fly(&s, 1u, 0, 0, 150); for (int k = 0; k < 3; ++k) { s.app = 0u; run(&s, 300u + 100u * (uint32_t)k); s.app = 1u; run(&s, 500); }
    check_record(&s, "three gaps", 500, 580, 3, FR_NONE);
    fly(&s, 1u, 0, 0, 150); s.app = 0u; run(&s, 1500); check_record(&s, "app silent, indoors", 1400, 1650, 1, FR_APP_LINK);
    fly(&s, 1u, 0, 0, 150); cmd(PV2_OP_LAND, NULL, 0); run(&s, 200); s.app = 0u; run(&s, 1500);
    check_record(&s, "LAND, then silent: the order came first", 1400, 1650, 1, FR_COMMAND);
    fly(&s, 1u, 0, 0, 100); s.thr = -1000; run(&s, 5000); CHECK(!state().in_air, "down"); check_record(&s, "stick down", 36, 60, 0, FR_PILOT);
    s_on_event = on_event;
}

/* the ToF says "floor" in the air (no return after a short reading): the stick full down does not stop the motors */
static void test_false_floor(void)
{
    for (int c = 1; c < 6; ++c) {
        sim_t s; fly(&s, 1u, 0, 0, 280); (void)set(6, (float)c); s.thr = -1000;
        int bad = 0; const float h0 = s.pl.p[2];
        for (int k = 0; k < 3000; ++k) {
            s.est.have_tof = 1u; if (s.t % 32u == 31u) s.est.tof_h = 0.0f;
            s.src = BARO; if (s.t % 32u == 0u) { s.est.tof_ground = 1u; s.est.tof_valid = 0u; s.est.tof_rx_age_s = 0.0f; }
            step_1ms(&s);
            if (s.contact && s.t - s.t_contact < 2u && s.pl.p[2] <= 0.0f) break;
            bad += !state().in_air;
        }
        CHECK(!bad && s.pl.p[2] < h0 - 1.0f, "false floor, down at %d m/s: still flying (%d, %.2f m)", c, bad, s.pl.p[2]);
    }
}

/* ------------------------------------------------------------ outdoors: hover for fsHoverTime (5 s), then the long action, also after a second loss */
static void test_outdoors(void)
{
    sim_t s;
    fly(&s, 0u, 0, 1, 230); s.thr = 0;
    CHECK(ask(&s, PV2_OP_LAND, NULL, 0) == OK_NONE && ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE && autom() == PV2_AUTO_HOLD, "HOLD ends a LAND");
    s.thr = 500; run(&s, 80); s.thr = 0; run(&s, 80);
    CHECK(autom() == PV2_AUTO_NONE, "the sticks end HOLD");
    s.app = 0u; run(&s, 1100); CHECK(autom() == PV2_AUTO_HOLD, "1 s: fsAppShort 0 = HOLD");
    s.app = 1u; run(&s, 100);  CHECK(autom() == PV2_AUTO_NONE, "back: control given back");
    s.app = 0u; run(&s, 4900); CHECK(autom() == PV2_AUTO_HOLD && !s_ev20, "still a hover before fsHoverTime");
    run(&s, 200); CHECK(autom() == PV2_AUTO_LAND && s_ev20 == 1, "5 s: fsAppLong 1 = LAND");
    s.app = 1u; run(&s, 100);  CHECK(autom() == PV2_AUTO_LAND, "back: the long action is kept");
    /* ended with HOLD and a stick, then the link is lost again. Before 0.20.0: HOLD until the battery is empty */
    CHECK(ask(&s, PV2_OP_HOLD, NULL, 0) == OK_NONE, "HOLD"); s.thr = 500; run(&s, 120); s.thr = 0; run(&s, 80);
    CHECK(autom() == PV2_AUTO_NONE && state().in_air, "the pilot flies");
    s.app = 0u; run(&s, 1100); CHECK(autom() == PV2_AUTO_HOLD, "second loss, 1 s: HOLD");
    run(&s, 4100); CHECK(autom() == PV2_AUTO_LAND && s_ev20 == 2, "second loss, 5 s: LAND (auto %d, EVENT 20 %d)", autom(), s_ev20);
    /* lost again while the LAND is kept */
    s.app = 1u; run(&s, 100); s.app = 0u; run(&s, 1100); CHECK(autom() == PV2_AUTO_LAND, "lost a third time: the LAND goes on at 1 s, no hover");
    run(&s, 4100); CHECK(autom() == PV2_AUTO_LAND, "and after 5 s (auto %d)", autom());
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1;
    s_on_event = on_event;
    test_module();
    test_silence();
    test_lock();
    test_on_the_floor();
    test_battery();
    test_blind();
    test_hard_contact();
    test_no_jump();
    test_record();
    test_false_floor();
    test_outdoors();
    printf("land: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
