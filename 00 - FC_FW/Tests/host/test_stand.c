/**
 * One axis on the tuning stand (ADR 0030): flight core, cascade law and control loop of the firmware on the plant of multi_sim.h, held
 * by the printed stand of ACwing_Mechs: a spring on the free axis, the other two and the position fixed.
 *
 *   1. the whole test, roll and pitch: the model that comes out against the true one
 *   2. what does not start
 *   3. everything that ends it, at many moments of the sequence: motors off, no result, and a new test works
 *   4. what only the stand shows: wrong position, gains that oscillate, a motor at its limit
 *
 * The plant is ASSUMED. stand_test -v prints the runs.
 */
#include "multi_sim.h"
#include "fc_int.h"
#include "tune_run.h"

#define OK 0
#define DELAY 4                              /* ms, gyro filter and ESC */
#define HZ 1000.0f                           /* of the rate loop here: not the nominal 960 */

static const float k_j[3] = { 4.33e-4f, 4.28e-4f, 4.75e-4f }, k_add = 8.1e-5f, k_spring = 0.028f;
static int   s_free, s_hold_app;             /* axis that the stand leaves; the AppTask does not run */
static float s_offset;                       /* N m: the centre of mass is beside the axis */
static float s_w[8][3], s_peak, s_push, s_held;
static int   s_ev[80], s_arg[80];
static uint8_t s_usb, s_sat;
static uint8_t usb(void) { return s_usb; }
static void events(const fc_event_t *e) { if (e->code < 80u) { s_ev[e->code]++; s_arg[e->code] = e->arg; } }
static void gyro_sat(fc_vert_t *v) { v->gyro_sat = s_sat; }

static float angle(int a) { float f, o; sd_angles(S.pl.q, (uint8_t)a, &f, &o); return f / DEG; }

static void hold(float dt)
{
    plant_t *p = &S.pl;
    for (int i = 0; i < 3; ++i) { p->v[i] = 0.0f; if (i != s_free) p->w[i] = 0.0f; }
    p->p[0] = p->p[1] = 0.0f; p->p[2] = 0.2f;
    p->w[s_free] += (s_offset + s_push - k_spring * angle(s_free) * DEG) / p->J[s_free] * dt;
    if (!s_motors) p->w[s_free] *= 1.0f - 3.0f * dt;                                /* the air stops a free swing */
    if (fabsf(angle(s_free)) > 26.0f && p->w[s_free] * angle(s_free) > 0.0f) p->w[s_free] = 0.0f;      /* the stops */
}

static void tick(void)
{
    S.t++;
    if (S.t % 40u == 0u && !S.app_gone) app_send();
    currents();
    answers();
    if (S.t % 4u == 0u) { fc_batt_heartbeat(S.t); core(1.0f); }
    if (S.t % 5u == 0u && !s_hold_app) tune_run_calculate();
    ctrl_rate_in_t g; memset(&g, 0, sizeof g); g.dt = 1.0f / HZ;
    memmove(s_w[1], s_w[0], sizeof s_w - sizeof s_w[0]); memcpy(s_w[0], S.pl.w, sizeof s_w[0]);
    for (int i = 0; i < 3; ++i) g.gyro[i] = s_w[DELAY][i] + 0.05f * gauss() + 0.2f * sinf(1181.0f * (float)S.t * 1e-3f);
    ctrl_rate_step(&g);
    if (s_motors) { ctl_cmd_t c; ctl_io_take_cmd(&c); for (int i = 0; i < 3; ++i) if (i != (int)fc.sd_axis) s_held = fmaxf(s_held, fabsf(c.torque[i])); }
    if (!s_motors) memset(s_out, 0, sizeof s_out);
    float f;
    for (int k = 0; k < 4; ++k) { plant8(0.25e-3f, &f); hold(0.25e-3f); }
    s_peak = fmaxf(s_peak, fabsf(angle(s_free)));
}
static void go(uint32_t ms) { while (ms--) tick(); }

static void mount(int axis)
{
    s_batt = 1u; s_sensors = gyro_sat; s_on_event = events;
    init_tlm(ML_QUAD_X, NULL, 5.0f, 1u);
    S.pl.mass = PLANT_B1_MASS; S.pl.tmax = 3.43f; S.pl.arm = 0.0605f * 1.41421356f; S.pl.kappa = 0.007f; S.pl.tau = 0.030f;
    memcpy(S.pl.J, k_j, sizeof k_j); S.pl.J[axis] += k_add;
    set(80, S.pl.mass * G0 / (4.0f * S.pl.tmax));
    g_fc_cfg.usb_host = usb;
    s_free = axis; s_hold_app = 0; s_offset = 0.002f; s_push = 0.0f; s_usb = s_sat = 0u; s_peak = s_held = 0.0f;
    memset(s_w, 0, sizeof s_w); memset(s_ev, 0, sizeof s_ev); memset(s_arg, 0, sizeof s_arg);
    const fc_batt_sig_t b = { 1u, PV2_BATT_OK, 3900u }; (void)fc_batt_signal(&b);
    go(6000);
}

static int ask(uint8_t op, const void *p, uint8_t n)
{
    fc_res_t r; while (fc_take_result(&r)) { }
    cmd(op, p, n); go(8);
    return fc_take_result(&r) && r.op == op ? r.result << 8 | r.reason : -1;
}
static int start(uint8_t axis) { const uint8_t p[3] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1, axis }; return ask(PV2_OP_STAND, p, 3); }
static uint8_t is_off(void) { return (uint8_t)(!state().armed && !s_motors && state().autom == PV2_AUTO_NONE); }

/* ------------------------------------------------------------ 1. the whole test */
static void whole(uint8_t axis)
{
    mount(axis);
    const float p0 = param_get(params_index(90)), true_gain = 4.0f * 0.0605f * 3.43f / (k_j[axis] + k_add);
    CHECK(start(axis) == OK && state().autom == PV2_AUTO_STAND && state().armed && !state().in_air, "axis %u starts", axis);
    go(2500);
    CHECK(s_out[0] > 0.0f && s_out[0] < 0.3f && fabsf(s_out[0] - s_out[3]) < 1e-3f, "motors at idle first: %.2f", (double)s_out[0]);
    go(5000); s_peak = 0.0f;
    CHECK(fabsf(angle(axis)) < 0.5f, "held level before the signal: %.2f deg", (double)angle(axis));
    uint32_t t = 0; while (state().armed && t < 9000u) { go(1); t++; }
    CHECK(is_off() && s_ev[PV2_E_DISARMED] == 1 && s_arg[PV2_E_DISARMED] == PV2_DISARM_STAND, "motors off at the end, cause %d", s_arg[PV2_E_DISARMED]);
    CHECK(s_held == 0.0f, "torque %.4f on a held axis", (double)s_held);
    CHECK(s_peak < 5.0f, "largest angle in the test %.1f deg", (double)s_peak);
    go(20);
    const uint32_t a = (uint32_t)s_arg[PV2_E_STAND_GAIN], b = (uint32_t)s_arg[PV2_E_STAND_LAG];
    const float gain = (float)(a & 0xFFFFu), err = (float)((a >> 16) & 0xFFu) / 10.0f, lag = (float)(b >> 16) / 100.0f, delay = (float)(b & 0xFFFFu) / 100.0f;
    if (s_verbose) printf("  axis %u: gain %.0f (true %.0f), lag %.1f ms, delay %.2f ms, fit %.1f %%, %.1f deg\n", axis, (double)gain, (double)true_gain, (double)lag, (double)delay, (double)err, (double)s_peak);
    CHECK(s_ev[PV2_E_STAND_GAIN] == 1 && s_ev[PV2_E_STAND_LAG] == 1 && !s_ev[PV2_E_STAND_NO_MODEL] && !s_ev[PV2_E_STAND_ABORTED], "one result");
    CHECK((a >> 24) == axis && fabsf(gain / true_gain - 1.0f) < 0.12f, "axis %u: gain %.0f, true %.0f", axis, (double)gain, (double)true_gain);
    CHECK(fabsf(lag - 30.0f) < 4.0f && delay > 2.5f && delay < 6.0f && err < 10.0f, "lag %.1f ms, delay %.2f ms, fit %.1f %%", (double)lag, (double)delay, (double)err);
    CHECK(param_get(params_index(90)) == p0, "the gains do not change");
}

/* ------------------------------------------------------------ 2. refusals */
static int no(uint8_t why) { return PV2_ACK_REJECTED << 8 | why; }
static void refusals(void)
{
    const uint8_t bad[3] = { PV2_ARM_MAGIC0, 0, 0 };
    mount(0);
    CHECK(ask(PV2_OP_STAND, bad, 3) == PV2_ACK_INVALID << 8 && start(2u) == PV2_ACK_INVALID << 8 && ask(PV2_OP_STAND, bad, 0) == PV2_ACK_INVALID << 8, "without the magic, or the yaw");
    s_usb = 1u; CHECK(start(0) == no(PV2_R_USB_CONNECTED), "with a cable"); s_usb = 0u;
    s_sat = 1u; go(8); CHECK(start(0) == no(PV2_R_CHECKS_FAILING), "no attitude"); s_sat = 0u; go(8);
    S.pl.w[0] = 1.0f; CHECK(start(0) == no(PV2_R_NOT_STILL), "while it swings"); go(6000);
    s_offset = 0.007f; go(6000); CHECK(start(0) == no(PV2_R_OUT_OF_RANGE), "hanging at %.0f deg", (double)angle(0));
    s_offset = 0.0f; go(6000);
    CHECK(!s_motors && start(0) == OK && start(0) == no(PV2_R_ARMED), "only once");
    go(500); CHECK(ask(PV2_OP_DISARM, NULL, 0) == OK && is_off(), "DISARM");
}

/* ------------------------------------------------------------ 3. aborts */
typedef enum { STICK, THROTTLE, LINK, SETMODE, LAND, HOLD, RTH, TAKEOFF, DISARM, KILL, PUSH, BATTERY, GYRO, USB, MOTOR, CAUSES } cause_t;
static const struct { const char *name; int reason; uint32_t ms; } k_c[CAUSES] = {
    { "stick", SD_AB_STICK, 60 }, { "throttle", SD_AB_STICK, 60 }, { "link", SD_AB_LINK, 600 }, { "SET_MODE", SD_AB_COMMAND, 12 }, { "LAND", SD_AB_COMMAND, 12 },
    { "HOLD", SD_AB_COMMAND, 12 }, { "RTH", SD_AB_COMMAND, 12 }, { "TAKEOFF", SD_AB_COMMAND, 12 }, { "DISARM", 0, 12 }, { "KILL", 0, 12 }, { "push", SD_AB_ANGLE, 1000 },
    { "battery", SD_AB_BATTERY, 12 }, { "gyro", SD_AB_ESTIMATE, 12 }, { "USB", SD_AB_USB, 12 }, { "motor", -1, 1500 } };

static void happen(cause_t c)
{
    const uint8_t m = PV2_MODE_ANGLE; const fc_batt_sig_t b = { 1u, PV2_BATT_CRITICAL, 3300u };
    switch (c) {
    case STICK: sticks(0, 0, 0, 500); break;
    case THROTTLE: sticks(500, 0, 0, 0); break;
    case LINK: S.app_gone = 1u; break;
    case SETMODE: cmd(PV2_OP_SET_MODE, &m, 1); break;
    case LAND: cmd(PV2_OP_LAND, NULL, 0); break;
    case HOLD: cmd(PV2_OP_HOLD, NULL, 0); break;
    case RTH: cmd(PV2_OP_RTH, NULL, 0); break;
    case TAKEOFF: cmd(PV2_OP_TAKEOFF, NULL, 0); break;
    case DISARM: cmd(PV2_OP_DISARM, NULL, 0); break;
    case KILL: cmd(PV2_OP_KILL, "KILL", 4); break;
    case PUSH: s_push = 0.15f; break;
    case BATTERY: (void)fc_batt_signal(&b); break;
    case GYRO: s_sat = 1u; break;
    case USB: s_usb = 1u; break;
    default: S.stop[1] = 1u; break;
    }
}

static void aborts(void)
{
    uint32_t slow[CAUSES] = { 0 };
    for (int c = 0; c < CAUSES; ++c) for (uint32_t at = 90u; at < 14200u; at += 1283u) {
        mount((int)(at & 1u));
        sticks(0, 0, 0, 0); mode(PV2_MODE_ALT_HOLD); go(200);
        CHECK(start((uint8_t)s_free) == OK, "%s, %u ms: starts", k_c[c].name, at);
        go(at);
        CHECK(state().armed, "%s: still running at %u ms", k_c[c].name, at);
        happen((cause_t)c);
        uint32_t t = 0; while (state().armed && t < 3000u) { go(1); t++; }
        if (t > slow[c]) slow[c] = t;
        CHECK(is_off() && t <= k_c[c].ms, "%s at %u ms: motors off after %u ms", k_c[c].name, at, t);
        /* during SETTLE the push is first a movement that should not be there */
        if (c == PUSH && (s_arg[PV2_E_STAND_ABORTED] & 0xFF) == SD_AB_RESTLESS) s_arg[PV2_E_STAND_ABORTED] = SD_AB_ANGLE;
        if (k_c[c].reason >= 0) CHECK(s_ev[PV2_E_STAND_ABORTED] == (k_c[c].reason ? 1 : 0) && (s_arg[PV2_E_STAND_ABORTED] & 0xFF) == k_c[c].reason,
                                      "%s at %u ms: reason %d", k_c[c].name, at, s_arg[PV2_E_STAND_ABORTED] & 0xFF);
        go(1200);
        CHECK(is_off() && tune_run_free() && !s_ev[PV2_E_STAND_GAIN] && !s_ev[PV2_E_STAND_NO_MODEL], "%s at %u ms: no result from half a test", k_c[c].name, at);
    }
    if (s_verbose) for (int c = 0; c < CAUSES; ++c) printf("  %-9s motors off after %u ms at most\n", k_c[c].name, slow[c]);
}

/* an abort in the signal leaves nothing behind: the next test is as good as the first */
static void again(void)
{
    mount(0);
    CHECK(start(0) == OK, "first"); go(11000); cmd(PV2_OP_LAND, NULL, 0); go(6000);
    CHECK(is_off() && start(0) == OK, "second"); go(16000);
    const float gain = (float)(s_arg[PV2_E_STAND_GAIN] & 0xFFFF), t = 4.0f * 0.0605f * 3.43f / (k_j[0] + k_add);
    CHECK(s_ev[PV2_E_STAND_GAIN] == 1 && fabsf(gain / t - 1.0f) < 0.12f, "gain %.0f after an abort, true %.0f", (double)gain, (double)t);
    /* the AppTask is busy: no second test on sums that it still has to read */
    mount(0); CHECK(start(0) == OK, "starts"); s_hold_app = 1; go(20000);
    CHECK(is_off() && !tune_run_free() && start(0) == no(PV2_R_CHECKS_FAILING), "result not calculated yet");
    s_hold_app = 0; go(20); CHECK(s_ev[PV2_E_STAND_GAIN] == 1 && tune_run_free(), "calculated later");
}

/* ------------------------------------------------------------ 4. only on the stand */
static void wrong_position(void)
{
    mount(1); s_offset = 0.004f; go(6000);                       /* pitch is free, the app says roll */
    CHECK(start(0) == OK, "starts"); uint32_t t = 0; while (state().armed && t < 16000u) { go(1); t++; }
    go(50);
    CHECK(is_off() && !s_ev[PV2_E_STAND_GAIN] && (s_ev[PV2_E_STAND_NO_MODEL] || (s_arg[PV2_E_STAND_ABORTED] & 0xFF) == SD_AB_AXIS),
          "roll asked, pitch free: refused (abort %d, no model %d)", s_arg[PV2_E_STAND_ABORTED], s_ev[PV2_E_STAND_NO_MODEL]);
    if (s_verbose) printf("  wrong position: ends after %u ms, abort %d, no model %d\n", t, s_arg[PV2_E_STAND_ABORTED] & 0xFF, s_ev[PV2_E_STAND_NO_MODEL]);
}

static void bad_gains(void)
{
    mount(0); set(90, 0.1f); S.pl.J[0] /= 4.0f; go(6000);                   /* the highest rateP, on a frame 4 times more reactive */
    CHECK(start(0) == OK, "starts"); uint32_t t = 0; while (state().armed && t < 16000u) { go(1); t++; }
    const int why = s_arg[PV2_E_STAND_ABORTED] & 0xFF;
    CHECK(is_off() && t < 8100u && (why == SD_AB_RESTLESS || why == SD_AB_ANGLE || why == SD_AB_AXIS), "oscillation: abort %d after %u ms", why, t);
    if (s_verbose) printf("  oscillation: abort %d after %u ms\n", why, t);
}

/* the parts alone */
static void parts(void)
{
    tune_news_t n; const float w[3] = { 0 };
    fc_init(&g_fc_cfg); while (tune_run_news(&n)) { } tune_run_stop();
    CHECK(tune_run_start(1, 0.02f) && !tune_run_free(), "starts");
    for (int k = 0; k < 6 * 960; ++k) { float t[3] = { 0 }; tune_run_step(t, w, 1.0f / 960.0f); CHECK(t[0] == 0.0f && t[2] == 0.0f, "another axis"); tune_run_limit(1); }
    CHECK(!tune_run_on() && !tune_run_news(&n), "over, not calculated");
    tune_run_calculate(); CHECK(tune_run_news(&n) && n.result == TUNE_SATURATED && n.axis == 1u && !tune_run_news(&n), "motors at the limit: %d", n.result);
    CHECK(tune_run_start(0, 0.02f), "again");
    for (int k = 0; k < 6 * 960; ++k) { float t[3] = { 0 }; tune_run_step(t, w, 0.0f); }
    tune_run_calculate(); CHECK(tune_run_news(&n) && n.result == TUNE_NO_MODEL, "nothing moves: %d", n.result);
    sd_t s; sd_in_t in; uint8_t b; memset(&in, 0, sizeof in); in.est_ok = in.link_ok = 1u;
    sd_start(&s, &in); in.angle = NAN; CHECK(sd_step(&s, &in, 4, &b) == SD_ABORT && !sd_level(&in), "an angle that is not a number");
    in.angle = 0.0f; sd_start(&s, &in); for (int k = 0; k < 8000 / 4; ++k) (void)sd_step(&s, &in, 4, &b);
    CHECK(s.phase == SD_SIGNAL, "phase %u", s.phase); for (int k = 0; k < 9000 / 4; ++k) (void)sd_step(&s, &in, 4, &b);
    CHECK(s.phase == SD_ABORT && s.reason == SD_AB_TIME, "the signal that does not end");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1 && !strcmp(argv[1], "-v");
    whole(0); whole(1);
    refusals();
    aborts();
    again();
    wrong_position(); bad_gains();
    parts();
    printf("stand_test: %d ok, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
