/**
 * The loss of one ESC of two (HANDOVER_FRAMES FR6): flight core, cascade law and control loop of the firmware on a 6-DOF
 * plant with eight motors, X8 and flat octo X. The board gives the two currents every 20 ms.
 *
 *   1. the layouts: which ones fly on one ESC, and the mixer of the motors left against their real position
 *   2. the detector: every condition is needed
 *   3. in the loop: an ESC stops, the drone lands level; how much height it loses
 *   4. in the loop: what must not be taken for a lost ESC
 *
 * The plant is ASSUMED: rotational inertia, thrust and current of a frame that does not exist yet. esc_test -v prints the runs.
 */
#include "app_link.h"
#include "batt_task.h"
#include "control_hooks.h"
#include "ctl_io.h"
#include "esc_watch.h"
#include "fc_core.h"
#include "flight_rec.h"
#include "mixer.h"
#include "motor_select.h"
#include "motors.h"
#include "params.h"
#include "plant6.h"
#include "proto_v2.h"
#include "test_frame.h"
#include <stdio.h>
#include <stdlib.h>

_Static_assert(MOTORS_N == 8u, "build with -DMOTORS_N=8u");

static int s_fail, s_pass, s_verbose;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define DEG 0.017453292519943295f
#define VCELL 3.9f

/* angle of the arm, clockwise from the nose, and direction (+1 CW), written from HANDOVER_FRAMES.md, not from the table */
typedef struct { uint8_t n; float ang[8]; int cw[8]; } real_t;
static const real_t k_octo = { 8, { 22.5f, 67.5f, 112.5f, 157.5f, 202.5f, 247.5f, 292.5f, 337.5f }, { 1, -1, 1, -1, 1, -1, 1, -1 } };
static const real_t k_x8   = { 8, { 135, 45, 225, 315, 135, 45, 225, 315 }, { 1, -1, -1, 1, -1, 1, 1, -1 } };
static const real_t *real_of(uint8_t id) { return id == ML_X8 ? &k_x8 : &k_octo; }

/* ------------------------------------------------------------ the drone */
typedef struct {
    plant_t  pl;                  /* q, w, p, v, J, arm, kappa, tmax, tau, mass of plant6.h */
    const real_t *r;
    float    T[8];
    uint32_t t;
    uint8_t  dead[2], wire[2];    /* the ESC gives no power; its current wire is broken */
    uint8_t  unknown[2], frozen;  /* current NAN; no new samples */
    float    eff;                 /* thrust of every motor, 1 healthy */
    float    push;                /* N, vertical, external */
    float    wind;                /* m/s, along x */
    float    amps[2]; uint32_t amps_ms;
    float    tilt_max, h_min, t_dn_v;
    int16_t  rc[4]; uint8_t sticks;
    int      lost, arg, disarmed, cause, record; uint32_t t_lost;
} sim_t;
static sim_t S;
static float s_out[8];
static uint8_t s_motors;
void motors_set(const float d[MOTORS_N]) { memcpy(s_out, d, sizeof s_out); }
void batt_read(batt_state_t *b) { memset(b, 0, sizeof *b); b->present = 1u; b->cells = 4u; b->cell_v = VCELL; }
static void arm_hook(uint8_t on) { s_motors = on; if (!on) memset(s_out, 0, sizeof s_out); }
static uint8_t esc_amps(float a[2], uint32_t *ms) { a[0] = S.amps[0]; a[1] = S.amps[1]; *ms = S.amps_ms; return S.amps_ms != 0u; }
static float gauss(void) { float s = 0.0f; for (int i = 0; i < 12; ++i) s += (float)rand() / (float)RAND_MAX; return s - 6.0f; }
static void cmd(uint8_t op, const void *p, uint8_t n) { fc_cmd_t c; memset(&c, 0, sizeof c); c.op = op; c.len = n; if (n) memcpy(c.p, p, n); (void)fc_post(&c); }
static void set(uint8_t id, float v) { uint8_t why; CHECK(params_set(id, v, &why) == PV2_ACK_OK, "parameter %u = %g", id, (double)v); }
static fc_state_t state(void) { fc_state_t st; fc_snapshot(&st); return st; }

static void app_send(void)
{
    uint8_t b[11] = { PV2_OP_HEARTBEAT, 0 };
    if (!S.sticks && !state().in_air) { appl_on_cmd_write(b, 2, S.t); return; }
    b[0] = PV2_OP_RC;
    if (S.sticks) memcpy(&b[2], S.rc, 8);
    appl_on_cmd_write(b, sizeof b, S.t);
}

/* tw: thrust-to-weight with every motor at full throttle, 4.2 V per cell */
static void init(uint8_t layout, const uint8_t *map, float tw)
{
    memset(&S, 0, sizeof S);
    plant_init_b1(&S.pl, 1.2f, VCELL);
    S.r = real_of(layout); S.eff = 1.0f;
    S.pl.J[0] = S.pl.J[1] = 8e-3f; S.pl.J[2] = 1.4e-2f; S.pl.arm = 0.16f; S.pl.kappa = 0.012f;
    S.pl.tmax = tw * S.pl.mass * G0 / 8.0f;
    S.pl.J[0] *= tw / 5.0f; S.pl.J[1] *= tw / 5.0f; S.pl.J[2] *= tw / 5.0f;     /* the same loop gain in every run */
    srand(5);
    appl_reset();
    params_defaults();
    test_frame(FRAME_B1);
    set(80, 1.0f / tw); set(81, 1.0f); set(34, 2.0f); set(30, 100.0f); set(82, 1.0f);
    set(111, layout);
    for (uint8_t i = 0; i < 8u; ++i) set((uint8_t)(112u + i), map ? map[i] : 0.0f);
    (void)ml_boot(8u);
    fc_config_t c; memset(&c, 0, sizeof c);
    c.sensors = PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW; c.n_motors = 8; c.motors_built = 1u; c.motors_arm = arm_hook; c.esc_amps = esc_amps;
    fc_init(&c);
    ctrl_init();
    fc_set_ground_info(1, 0, 0);
}

static void plant8(float dt, float *f_g)
{
    plant_t *p = &S.pl;
    float F = 0, M[3] = { 0 };
    for (int i = 0; i < 8; ++i) {
        const uint8_t o = ml_now()->out[i];
        const float u = S.dead[o > 4u] ? 0.0f : s_out[o - 1u] * VCELL / 4.2f;
        S.T[i] += (S.eff * p->tmax * u * u - S.T[i]) * dt / p->tau;
        const float a = S.r->ang[i] * DEG;
        F += S.T[i];
        M[0] += -sinf(a) * p->arm * S.T[i]; M[1] += -cosf(a) * p->arm * S.T[i]; M[2] += (float)S.r->cw[i] * p->kappa * S.T[i];
    }
    const float *J = p->J, Jw[3] = { J[0]*p->w[0], J[1]*p->w[1], J[2]*p->w[2] };
    const float c[3] = { p->w[1]*Jw[2] - p->w[2]*Jw[1], p->w[2]*Jw[0] - p->w[0]*Jw[2], p->w[0]*Jw[1] - p->w[1]*Jw[0] };
    for (int i = 0; i < 3; ++i) p->w[i] += (M[i] - c[i]) / J[i] * dt;
    const float h = 0.5f * dt, dq[4] = { 1.0f, p->w[0]*h, p->w[1]*h, p->w[2]*h };
    float qn[4]; qmul(p->q, dq, qn);
    const float n = sqrtf(qn[0]*qn[0] + qn[1]*qn[1] + qn[2]*qn[2] + qn[3]*qn[3]);
    for (int i = 0; i < 4; ++i) p->q[i] = qn[i] / n;
    const float fb[3] = { 0, 0, F / p->mass }; float fw[3]; rot(p->q, fb, fw);
    const float wind[3] = { S.wind, 0, 0 };
    float f[3];
    for (int i = 0; i < 3; ++i) { f[i] = fw[i] - 0.3f * (p->v[i] - wind[i]) + (i == 2 ? S.push / p->mass : 0.0f); p->v[i] += (f[i] - (i == 2 ? G0 : 0.0f)) * dt; }
    if (p->p[2] <= 0.0f && p->v[2] <= 0.0f) {                                       /* the floor holds it, level */
        f[2] = G0; f[0] = f[1] = 0; if (-p->v[2] > S.t_dn_v) S.t_dn_v = -p->v[2];
        memset(p->v, 0, sizeof p->v); memset(p->w, 0, sizeof p->w); p->p[2] = 0.0f;
        const float yaw = atan2f(2.0f*(p->q[0]*p->q[3] + p->q[1]*p->q[2]), 1.0f - 2.0f*(p->q[2]*p->q[2] + p->q[3]*p->q[3]));
        p->q[0] = cosf(yaw/2); p->q[1] = p->q[2] = 0; p->q[3] = sinf(yaw/2);
    }
    for (int i = 0; i < 3; ++i) p->p[i] += p->v[i] * dt;
    *f_g = sqrtf(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]) / G0;
}

/* 4 A per ESC at a hover on all the motors; the current follows thrust^1.5 */
static void currents(void)
{
    if (S.frozen || S.t % 20u) return;
    float a[2] = { 0, 0 };
    const float th = S.pl.mass * G0 / 8.0f;
    for (int i = 0; i < 8; ++i) { const uint8_t e = ml_now()->out[i] > 4u; if (!S.dead[e]) a[e] += powf(fabsf(S.T[i]) / th, 1.5f); }
    for (int e = 0; e < 2; ++e) S.amps[e] = S.unknown[e] ? NAN : (S.wire[e] ? 0.0f : a[e]) + 0.15f * gauss();
    S.amps_ms = S.t;
}

static float tilt(void) { const float *q = S.pl.q, c = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]); return acosf(c > 1 ? 1 : (c < -1 ? -1 : c)) / DEG; }

static void core(float f_g)
{
    const plant_t *p = &S.pl; const float *q = p->q;
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1u; v.h = p->p[2]; v.vz = p->v[2]; v.cos_tilt = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
    v.tof_h = p->p[2]; v.tof_ground = p->p[2] < 0.04f; v.tof_valid = (uint8_t)(!v.tof_ground && v.tof_h < 4.0f && v.cos_tilt > 0.866f);
    v.flow_q = 80u; v.flow_usable = (uint8_t)(v.tof_valid && p->p[2] > 0.08f);
    v.yaw = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    v.vel_b[0] = cosf(v.yaw) * p->v[0] + sinf(v.yaw) * p->v[1]; v.vel_b[1] = -sinf(v.yaw) * p->v[0] + cosf(v.yaw) * p->v[1];
    v.f_g = f_g + 0.05f * gauss(); v.v_cell = VCELL; v.a_up = (f_g - 1.0f) * G0;
    memcpy(v.w_b, p->w, sizeof v.w_b); v.w = sqrtf(p->w[0]*p->w[0] + p->w[1]*p->w[1] + p->w[2]*p->w[2]);
    fc_service(S.t, 1u, &v);
    fc_event_t e;
    while (fc_take_event(&e)) {
        if (e.code == PV2_E_ESC_LOST) { S.lost++; S.arg = e.arg; S.t_lost = S.t; CHECK(e.level == PV2_EV_CRITICAL, "ESC_LOST is CRITICAL"); }
        if (e.code == PV2_E_FLIGHT_RECORD) S.record = (e.arg >> 24) & 0xF;
        if (e.code == PV2_E_DISARMED) { S.disarmed++; S.cause = e.arg; }
    }
    ctrl_att_in_t a; memset(&a, 0, sizeof a); memcpy(a.q, q, sizeof a.q); a.dt = 0.004f;
    ctrl_attitude_step(&a);
}

static void step(void)
{
    static float f_g = 1.0f;
    S.t++;
    if (S.t % 40u == 0u) app_send();
    currents();
    if (S.t % 4u == 0u) core(f_g);
    ctrl_rate_in_t g; memset(&g, 0, sizeof g); g.dt = 0.001f;
    for (int i = 0; i < 3; ++i) g.gyro[i] = S.pl.w[i] + 0.1f * gauss();
    ctrl_rate_step(&g);
    if (!s_motors) memset(s_out, 0, sizeof s_out);
    plant8(1e-3f, &f_g);
    if (tilt() > S.tilt_max) S.tilt_max = tilt();
    if (S.pl.p[2] < S.h_min) S.h_min = S.pl.p[2];
}
static void run(uint32_t ms) { while (ms--) step(); }
static void arm(void) { const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 }; run(300); cmd(PV2_OP_ARM, m, 2); run(100); }
static void mode(uint8_t m) { cmd(PV2_OP_SET_MODE, &m, 1); }
static void fly(uint16_t cm) { arm(); cmd(PV2_OP_TAKEOFF, &cm, 2); run(3000u + 25u * cm); CHECK(state().in_air && S.pl.p[2] > 0.008f * cm, "flying, h %.2f", (double)S.pl.p[2]); S.tilt_max = 0; S.h_min = S.pl.p[2]; }
static void sticks(int thr, int yaw, int pitch, int roll) { S.sticks = 1u; S.rc[0] = (int16_t)thr; S.rc[1] = (int16_t)yaw; S.rc[2] = (int16_t)pitch; S.rc[3] = (int16_t)roll; }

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
