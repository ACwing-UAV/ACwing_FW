/**
 * Motor layouts: the mixer of every frame against the real position of its motors, the output maps, the loss of one ESC,
 * and the control loop on a board with 8 outputs (built with MOTORS_N = 8).
 */
#include "vert_sim.h"
#include "ctl_api.h"
#include "motor_select.h"
#include "motors.h"
#include "battery.h"
#include "dshot_out.h"

_Static_assert(MOTORS_N == 8u, "build with -DMOTORS_N=8u");

/* the outputs, as the board receives them */
static float s_out[8];
void motors_set(const float duty[MOTORS_N]) { memcpy(s_out, duty, sizeof s_out); }
void batt_read(batt_state_t *b) { memset(b, 0, sizeof *b); }

/* arm angle (deg, clockwise from the nose, seen from above) and direction of the propeller (+1 CW) of every motor,
 * written from HANDOVER_FRAMES.md and the Betaflight drawings, not from the table */
typedef struct { uint8_t n; float ang[8]; int cw[8]; } real_t;
static const real_t k_real[ML_COUNT] = {
    [ML_QUAD_X] = { 4, { 135, 45, 225, 315 }, { 1, -1, -1, 1 } },
    [ML_HEXA_X] = { 6, { 150, 30, 210, 330, 90, 270 }, { -1, -1, 1, 1, 1, -1 } },
    [ML_OCTO_X] = { 8, { 22.5f, 67.5f, 112.5f, 157.5f, 202.5f, 247.5f, 292.5f, 337.5f }, { 1, -1, 1, -1, 1, -1, 1, -1 } },
    [ML_Y6]     = { 6, { 180, 60, 300, 180, 60, 300 }, { -1, 1, 1, 1, -1, -1 } },
    [ML_X8]     = { 8, { 135, 45, 225, 315, 135, 45, 225, 315 }, { 1, -1, -1, 1, -1, 1, 1, -1 } },
};
/* thrust, roll (right wing down), pitch (nose down), yaw (CCW) that one motor gives with thrust 1 */
static void effect(const real_t *r, unsigned i, float e[4])
{
    const float a = r->ang[i] * 0.0174532925f;
    e[0] = 1.0f; e[1] = -sinf(a); e[2] = -cosf(a); e[3] = (float)r->cw[i];
}
static void wrench(const real_t *r, const float *t, float w[4])
{
    memset(w, 0, 4 * sizeof w[0]);
    for (unsigned i = 0; i < r->n; ++i) { float e[4]; effect(r, i, e); for (int k = 0; k < 4; ++k) w[k] += e[k] * t[i]; }
}
static mixer_cfg_t cfg(uint8_t id) { const mixer_cfg_t c = { 0.05f, 0.35f, 0.80f, ml_get(id) }; return c; }

static void test_mixer(void)
{
    CHECK(!ml_get(ML_COUNT), "no such layout");
    for (uint8_t id = 0; id < ML_COUNT; ++id) {
        const real_t *r = &k_real[id];
        const mixer_cfg_t c = cfg(id);
        CHECK(ml_get(id)->id == id && ml_get(id)->n == r->n, "layout %u: %u motors", id, ml_get(id)->n);
        /* a pure command gives its torque, the same share of the thrust on every frame, and nothing else */
        for (int ax = 0; ax < 3; ++ax) for (int sg = -1; sg <= 1; sg += 2) {
            float tq[3] = { 0 }, w[4]; tq[ax] = 0.05f * (float)sg;
            mixer_out_t o; mixer_run(0.3f, tq, 0.0f, &c, &o);
            wrench(r, o.t, w);
            const float gain = (ax == 2) ? 1.0f : 0.7071068f;
            CHECK(fabsf(w[0] - 0.3f * r->n) < 1e-4f, "layout %u axis %d: thrust %.4f", id, ax, (double)w[0]);
            for (int k = 0; k < 3; ++k) {
                const float want = (k == ax) ? tq[ax] * gain * r->n : 0.0f;
                CHECK(fabsf(w[k + 1] - want) < 1e-4f, "layout %u axis %d%+d: torque %d %.4f, expected %.4f", id, ax, sg, k, (double)w[k + 1], (double)want);
            }
            for (unsigned i = r->n; i < 8u; ++i) CHECK(o.duty[i] == 0.0f, "layout %u: no motor %u", id, i + 1u);
        }
        /* saturation: every motor inside the limits; roll and pitch are kept, or scaled together; yaw never reversed */
        srand(3);
        const float top = mixer_ceiling(&c, 3.6f);
        unsigned bad_t = 0, bad_u = 0, bad_rp = 0, bad_dir = 0, bad_yaw = 0, n_rp = 0, n_yaw = 0, n_col = 0;
        for (int k = 0; k < 20000; ++k) {
            const float a = (k & 1) ? 0.15f : 1.0f;
            const float tq[3] = { a * (2.0f * rand() / RAND_MAX - 1.0f), a * (2.0f * rand() / RAND_MAX - 1.0f), a * (2.0f * rand() / RAND_MAX - 1.0f) };
            float w[4]; mixer_out_t o; mixer_run(1.2f * rand() / RAND_MAX, tq, 3.6f, &c, &o);
            wrench(r, o.t, w);
            for (unsigned i = 0; i < r->n; ++i) {
                bad_t += o.t[i] < 0.05f - 1e-4f || o.t[i] > top + 1e-4f;
                bad_u += o.duty[i] > 0.80f + 1e-4f;
            }
            const float R = tq[0] * 0.7071068f * r->n, P = tq[1] * 0.7071068f * r->n;
            if (!o.sat_rp) bad_rp += fabsf(w[1] - R) > 2e-3f || fabsf(w[2] - P) > 2e-3f;
            bad_dir += fabsf(w[1] * P - w[2] * R) > 4e-3f * r->n || w[1] * R + w[2] * P < 0.0f;
            bad_yaw += w[3] * tq[2] < -1e-3f || fabsf(w[3]) > fabsf(tq[2]) * r->n + 2e-3f;
            n_rp += o.sat_rp; n_yaw += o.sat_yaw; n_col += o.sat_col;
        }
        CHECK(!bad_t && !bad_u, "layout %u: %u motors out of [idle, top], %u above motorMax", id, bad_t, bad_u);
        CHECK(!bad_rp && !bad_dir && !bad_yaw, "layout %u: roll/pitch lost %u, turned %u, yaw %u", id, bad_rp, bad_dir, bad_yaw);
        CHECK(n_rp > 500u && n_yaw > 500u && n_col > 500u, "layout %u: every saturation seen (%u %u %u)", id, n_rp, n_yaw, n_col);
        /* a law with its own allocation */
        const float one[8] = { 1, 1, 1, 1, 1, 1, 1, 1 }; mixer_out_t d; mixer_direct(one, 4.2f, &c, &d);
        CHECK(fabsf(d.collective - mixer_ceiling(&c, 4.2f)) < 1e-5f, "layout %u: mean of %u motors", id, r->n);
    }
}

/* ------------------------------------------------------------------ output maps */
static void test_maps(void)
{
    uint8_t out[8];
    static const uint8_t none[8] = { 0 };
    for (uint8_t id = 0; id < ML_COUNT; ++id) {
        const ml_layout_t *l = ml_get(id);
        CHECK(ml_map(l, none, 8u, out), "layout %u: default map", id);
        unsigned seen = 0; for (unsigned i = 0; i < l->n; ++i) seen |= 1u << out[i];
        CHECK(__builtin_popcount(seen) == l->n && !(seen & 1u), "layout %u: an output each", id);
        CHECK(ml_map(l, none, 4u, out) == (l->n == 4u), "layout %u on a board with 4 outputs", id);
    }
    const ml_layout_t *h = ml_get(ML_HEXA_X);
    static const struct { uint8_t u[8], ok; const char *what; } k[] = {
        { { 8, 7, 6, 5, 4, 3 }, 1, "any motor on any output" },
        { { 8, 7, 6, 5, 4, 3, 3, 9 }, 1, "motors 7 and 8 do not exist" },
        { { 1, 2, 3, 4, 5, 5 }, 0, "output used twice" },
        { { 1, 2, 3, 4, 5, 0 }, 0, "output missing" },
        { { 1, 2, 3, 4, 5, 9 }, 0, "no such output" } };
    for (unsigned i = 0; i < sizeof k / sizeof *k; ++i) CHECK(ml_map(h, k[i].u, 8u, out) == k[i].ok, "%s", k[i].what);
    /* handover FR4: ESC A of the flat octo drives 1, 2, 5, 6 */
    static const uint8_t octo[8] = { 1, 1, 0, 0, 1, 1, 0, 0 };
    (void)ml_map(ml_get(ML_OCTO_X), none, 8u, out);
    for (unsigned i = 0; i < 8u; ++i) CHECK((out[i] <= 4u) == octo[i], "octo: motor %u on output %u", i + 1u, out[i]);
}

/* ------------------------------------------------------------------ one ESC lost: 4 motors, 4 equations */
static int solve4(float a[4][5], float x[4])
{
    for (int c = 0; c < 4; ++c) {
        int p = c; for (int r = c + 1; r < 4; ++r) if (fabsf(a[r][c]) > fabsf(a[p][c])) p = r;
        if (fabsf(a[p][c]) < 1e-3f) return 0;
        for (int k = 0; k < 5; ++k) { const float t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
        for (int r = 0; r < 4; ++r) if (r != c) { const float f = a[r][c] / a[c][c]; for (int k = 0; k < 5; ++k) a[r][k] -= f * a[c][k]; }
    }
    for (int c = 0; c < 4; ++c) x[c] = a[c][4] / a[c][c];
    return 1;
}
/* 1 = the motors in alive[] can hover with a small torque of either sign on each axis, none pushing down */
static int flies(const real_t *r, const uint8_t alive[8])
{
    for (int ax = 0; ax < 4; ++ax) for (int sg = -1; sg <= 1; sg += 2) {
        float a[4][5] = { { 0 } }, x[4]; int c = 0;
        for (unsigned i = 0; i < 8u; ++i) if (alive[i]) { float e[4]; effect(r, i, e); for (int k = 0; k < 4; ++k) a[k][c] = e[k]; c++; }
        a[0][4] = 4.0f; if (ax) a[ax][4] = 0.2f * (float)sg;
        if (!solve4(a, x)) return 0;
        for (int k = 0; k < 4; ++k) if (x[k] < 0.0f) return 0;
    }
    return 1;
}
static void test_esc_loss(void)
{
    static const uint8_t none[8] = { 0 }, ids[2] = { ML_OCTO_X, ML_X8 };
    for (int k = 0; k < 2; ++k) for (int esc = 0; esc < 2; ++esc) {
        uint8_t out[8], alive[8];
        (void)ml_map(ml_get(ids[k]), none, 8u, out);
        for (int i = 0; i < 8; ++i) alive[i] = (out[i] <= 4u) == esc;
        CHECK(flies(&k_real[ids[k]], alive), "layout %u without ESC %c: controllable", ids[k], 'A' + esc);
    }
    static const uint8_t alternate[8] = { 1, 0, 1, 0, 1, 0, 1, 0 }, half[8] = { 1, 1, 1, 1, 0, 0, 0, 0 };
    CHECK(!flies(&k_real[ML_OCTO_X], alternate) && !flies(&k_real[ML_OCTO_X], half), "the maps the handover forbids are not");
}

/* ------------------------------------------------------------------ selection, arming, outputs */
static sim_t S;
static uint8_t s_own;                                             /* fly the law that allocates by itself */
static void l_init(void) { }
static void l_reset(void) { }
static void l_step(float dt) { (void)dt; }
static void l_rate(float dt) { (void)dt; const float t[4] = { 0.3f, 0.3f, 0.3f, 0.3f }; ctl_set_motor_thrust(t); }
static const ctl_law_t k_own = { "own", l_init, l_reset, l_step, l_step, l_rate };
void ctl_user_laws(void) { (void)ctl_register(&k_own); }
static void steps(void)
{
    if (s_motors) { S.thr = 400; run(&S, 1200); }                 /* in the air: on the ground there is no torque */
    const ctrl_att_in_t a = { .q = { 1, 0, 0, 0 }, .dt = 0.004f };
    ctrl_rate_in_t g = { .gyro = { 0.3f, -0.2f, 0.1f }, .dt = 0.001f };
    ctrl_init();
    for (int i = 0; i < 12; ++i) { ctrl_attitude_step(&a); for (int k = 0; k < 4; ++k) ctrl_rate_step(&g); }
}
static uint8_t arms(uint8_t layout, const uint8_t out[8], uint8_t outputs, uint8_t reboot)
{
    sim_init(&S, 0.51f, 0.51f, BARO | TOF);
    (void)ml_boot(8u);                                            /* the quad X of the defaults */
    (void)set(111, layout);
    for (uint8_t i = 0; i < 8u; ++i) (void)set((uint8_t)(112u + i), out[i]);
    if (s_own) (void)set(105, 1.0f);
    if (reboot) (void)ml_boot(outputs);
    S.thr = -1000; const uint8_t angle = PV2_MODE_ANGLE; run(&S, 100); cmd(PV2_OP_SET_MODE, &angle, 1);
    arm(&S);
    return s_motors;
}
static void test_loop(void)
{
    static const uint8_t none[8] = { 0 }, mix[8] = { 8, 3, 6, 1, 7, 2, 5, 4 }, twice[8] = { 1, 1, 2, 3 };
    static dso_t d; static dso_mem_t mem;
    for (uint8_t id = 0; id < ML_COUNT; ++id) for (int m = 0; m < 2; ++m) {
        CHECK(arms(id, m ? mix : none, 8u, 1u), "layout %u arms", id);
        CHECK(ml_state() == ML_OK && ml_now()->layout->id == id, "layout %u in use", id);
        steps();
        const uint8_t n = ml_get(id)->n;
        unsigned on = 0, wrong = 0, differ = 0;
        for (int i = 0; i < 8; ++i) on += s_out[i] > 0.0f;
        for (uint8_t i = 0; i < n; ++i) {
            wrong += (uint8_t)(s_out[(m ? mix[i] : ml_get(id)->out[i]) - 1u] * 100.0f + 0.5f) != ctrl_motor_pct(i);
            differ += ctrl_motor_pct(i) != ctrl_motor_pct(0);
        }
        CHECK(on == n && !wrong && differ, "layout %u map %d: %u outputs on, %u wrong, %u differ", id, m, on, wrong, differ);
        /* two ESCs: the free outputs get stop frames */
        (void)dso_init(&d, &mem, 8u, 240000000u, DSHOT_RATE_DEFAULT);
        for (uint32_t t = 0; t < 4100u; ++t) dso_idle(&d, t);
        CHECK(dso_arm(&d, 1u), "ESCs armed");
        dso_throttle(&d, s_out, 0u, 4100u);
        for (int i = 0; i < 8; ++i) CHECK((dshot_throttle(s_out[i]) == DSHOT_STOP) == (s_out[i] == 0.0f), "output %d", i + 1);
        CHECK(ml_output(ml_now(), 0u) == 0u && ml_output(ml_now(), (uint8_t)(n + 1u)) == 0u, "motor test: no such motor");
    }
    /* what must not arm */
    CHECK(!arms(ML_HEXA_X, none, 4u, 1u) && ml_state() == ML_BAD, "6 motors on 4 outputs");
    float z[8]; const float half[8] = { .5f, .5f, .5f, .5f, .5f, .5f, .5f, .5f }; unsigned on = 0;
    ml_route(ml_now(), half, z, 8u); for (int i = 0; i < 8; ++i) on += z[i] != 0.0f;
    CHECK(on == 0u && ml_output(ml_now(), 1u) == 0u, "no output driven with a map that is not possible");
    CHECK(!arms(ML_QUAD_X, twice, 8u, 1u) && ml_state() == ML_BAD, "output used twice");
    CHECK(!arms(ML_X8, none, 8u, 0u) && ml_state() == ML_RESTART && ml_now()->layout->id == ML_QUAD_X, "layout changed: restart first");
    CHECK(!arms(ML_QUAD_X, mix, 8u, 0u) && ml_state() == ML_RESTART, "outputs changed: restart first");
    CHECK(arms(ML_QUAD_X, none, 4u, 1u), "quad on 4 outputs");
    /* a law that allocates four motors by itself does not drive another frame */
    CHECK(arms(ML_X8, none, 8u, 1u), "X8");
    steps();
    CHECK(s_out[0] > 0.0f, "motors turning");
    s_own = 1u;
    CHECK(arms(ML_QUAD_X, none, 8u, 1u), "quad, own law"); steps();
    CHECK(ctl_active() == 1 && s_out[3] > 0.0f && s_motors, "its own allocation on the quad: accepted");
    CHECK(arms(ML_X8, none, 8u, 1u), "X8, own law"); steps();
    CHECK(s_out[0] == 0.0f && s_out[7] == 0.0f && !s_motors, "on the X8: motors off, disarmed");
    s_own = 0u;
}

int main(void)
{
    test_mixer();
    test_maps();
    test_esc_loss();
    test_loop();
    printf("layout: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
