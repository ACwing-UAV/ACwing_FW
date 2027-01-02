/**
 * The whole control of the firmware (flight core, cascade law, control loop, mixer) on a 6-DOF plant with up to eight motors:
 * test_esc.c (one ESC lost) and test_motor_out.c (one motor lost). The board gives the two currents every 20 ms and, if
 * S.tlm is set, the telemetry of each ESC every 25 ms.
 *
 * The plant is ASSUMED: rotational inertia, thrust and current of a frame that does not exist yet.
 */
#ifndef MULTI_SIM_H
#define MULTI_SIM_H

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
static const real_t k_quad = { 4, { 135, 45, 225, 315 }, { 1, -1, -1, 1 } };
static const real_t k_hexa = { 6, { 150, 30, 210, 330, 90, 270 }, { -1, -1, 1, 1, 1, -1 } };
static const real_t k_y6   = { 6, { 180, 60, 300, 180, 60, 300 }, { -1, 1, 1, 1, -1, -1 } };
static const real_t *real_of(uint8_t id)
{
    static const real_t *const k[ML_COUNT] = { [ML_QUAD_X] = &k_quad, [ML_HEXA_X] = &k_hexa, [ML_OCTO_X] = &k_octo, [ML_Y6] = &k_y6, [ML_X8] = &k_x8 };
    return k[id];
}

/* ------------------------------------------------------------ the drone */
typedef struct {
    plant_t  pl;                  /* q, w, p, v, J, arm, kappa, tmax, tau, mass of plant6.h */
    const real_t *r;
    float    T[8];
    uint32_t t;
    uint8_t  dead[2], wire[2];    /* the ESC gives no power; its current wire is broken */
    uint8_t  stop[8], mute[8], tlm;  /* motor i + 1 does not turn; its ESC says nothing; there is telemetry */
    esc_tlm_t v[8];
    float    yaw_drag;            /* N m per rad/s */
    float    cg[2];               /* m, centre of mass forward, left */
    uint8_t  unknown[2], frozen;  /* current NAN; no new samples */
    float    eff;                 /* thrust of every motor, 1 healthy */
    float    push;                /* N, vertical, external */
    float    wind;                /* m/s, along x */
    float    f[3];                /* specific force in the world, m/s^2 */
    float    amps[2]; uint32_t amps_ms;
    float    tilt_max, h_min, t_dn_v;
    int16_t  rc[4]; uint8_t sticks, app_gone;
    int      lost, arg, disarmed, cause, record; uint32_t t_lost;
    int      stopped, stopped_arg, out, out_arg; uint32_t t_out;
} sim_t;
static sim_t S;
static float s_out[8];
static uint8_t s_motors;
static uint8_t s_batt;                          /* the test gives the battery level */
void motors_set(const float d[MOTORS_N]) { memcpy(s_out, d, sizeof s_out); }
static float s_slope;                                       /* rad: roll of the ground */
void batt_read(batt_state_t *b) { memset(b, 0, sizeof *b); b->present = 1u; b->cells = 4u; b->cell_v = VCELL; }
static void arm_hook(uint8_t on) { s_motors = on; if (!on) memset(s_out, 0, sizeof s_out); }
static uint8_t esc_amps(float a[2], uint32_t *ms) { a[0] = S.amps[0]; a[1] = S.amps[1]; *ms = S.amps_ms; return S.amps_ms != 0u; }
static uint8_t esc_tlm(uint8_t motor, esc_tlm_t *v) { *v = S.v[motor - 1u]; return (uint8_t)(v->ms != 0u && S.t - v->ms <= ETL_OLD_MS); }
static float gauss(void) { float s = 0.0f; for (int i = 0; i < 12; ++i) s += (float)rand() / (float)RAND_MAX; return s - 6.0f; }
static void cmd(uint8_t op, const void *p, uint8_t n) { fc_cmd_t c; memset(&c, 0, sizeof c); c.op = op; c.len = n; if (n) memcpy(c.p, p, n); (void)fc_post(&c); }
static void set(uint8_t id, float v) { uint8_t why; CHECK(params_set(id, v, &why) == PV2_ACK_OK, "parameter %u = %g", id, (double)v); }
static fc_state_t state(void) { fc_state_t st; fc_snapshot(&st); return st; }

static uint8_t s_no_rc;                                     /* the app sends its heartbeat, but no sticks */
static void app_send(void)
{
    uint8_t b[11] = { PV2_OP_HEARTBEAT, 0 };
    if (s_no_rc || (!S.sticks && !state().in_air)) { appl_on_cmd_write(b, 2, S.t); return; }
    b[0] = PV2_OP_RC;
    if (S.sticks) memcpy(&b[2], S.rc, 8);
    appl_on_cmd_write(b, sizeof b, S.t);
}

/* tw: thrust-to-weight with every motor at full throttle, 4.2 V per cell */
static void init_tlm(uint8_t layout, const uint8_t *map, float tw, uint8_t with_tlm)
{
    memset(&S, 0, sizeof S);
    memset(s_out, 0, sizeof s_out); s_motors = 0u;
    S.tlm = with_tlm;
    plant_init_b1(&S.pl, 1.2f, VCELL);
    S.r = real_of(layout); S.eff = 1.0f;
    S.pl.J[0] = S.pl.J[1] = 8e-3f; S.pl.J[2] = 1.4e-2f; S.pl.arm = 0.16f; S.pl.kappa = 0.012f;
    S.pl.tmax = tw * S.pl.mass * G0 / (float)S.r->n;
    S.pl.J[0] *= tw / 5.0f; S.pl.J[1] *= tw / 5.0f; S.pl.J[2] *= tw / 5.0f;     /* the same loop gain in every run */
    srand(5);
    appl_reset();
    params_defaults();
    test_frame_b1();
    set(80, 1.0f / tw); set(81, 1.0f); set(34, 2.0f); set(30, 100.0f); set(82, 1.0f);
    set(111, layout);
    for (uint8_t i = 0; i < 8u; ++i) set((uint8_t)(112u + i), map ? map[i] : 0.0f);
    (void)ml_boot(8u);
    fc_config_t c; memset(&c, 0, sizeof c);
    c.sensors = PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW; c.batt_monitor = s_batt; c.n_motors = S.r->n; c.motors_built = 1u; c.motors_arm = arm_hook; c.esc_amps = esc_amps; c.esc_tlm = with_tlm ? esc_tlm : NULL;
    fc_init(&c);
    ctrl_init();
    fc_set_ground_info(1, 0, 0);
}

static inline void init(uint8_t layout, const uint8_t *map, float tw) { init_tlm(layout, map, tw, 0u); }

static void plant8(float dt, float *f_g)
{
    plant_t *p = &S.pl;
    float F = 0, M[3] = { 0 };
    for (int i = 0; i < S.r->n; ++i) {
        const uint8_t o = ml_now()->out[i];
        const float u = (S.dead[o > 4u] || S.stop[i]) ? 0.0f : s_out[o - 1u] * VCELL / 4.2f;
        S.T[i] += (S.eff * p->tmax * u * u - S.T[i]) * dt / p->tau;
        const float a = S.r->ang[i] * DEG;
        F += S.T[i];
        M[0] += -sinf(a) * p->arm * S.T[i]; M[1] += -cosf(a) * p->arm * S.T[i]; M[2] += (float)S.r->cw[i] * p->kappa * S.T[i];
    }
    M[0] += -S.cg[1] * F; M[1] += S.cg[0] * F; M[2] -= S.yaw_drag * p->w[2];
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
    if (p->p[2] <= 0.0f && p->v[2] <= 1e-3f) {                                      /* the floor holds it, at its slope */
        f[2] = G0; f[0] = f[1] = 0; if (-p->v[2] > S.t_dn_v) S.t_dn_v = -p->v[2];
        memset(p->v, 0, sizeof p->v); memset(p->w, 0, sizeof p->w); p->p[2] = 0.0f;
        const float yaw = atan2f(2.0f*(p->q[0]*p->q[3] + p->q[1]*p->q[2]), 1.0f - 2.0f*(p->q[2]*p->q[2] + p->q[3]*p->q[3]));
        const float cr = cosf(s_slope/2), sr = sinf(s_slope/2);
        p->q[0] = cosf(yaw/2)*cr; p->q[1] = cosf(yaw/2)*sr; p->q[2] = sinf(yaw/2)*sr; p->q[3] = sinf(yaw/2)*cr;
    }
    for (int i = 0; i < 3; ++i) p->p[i] += p->v[i] * dt;
    memcpy(S.f, f, sizeof S.f);
    *f_g = sqrtf(f[0]*f[0] + f[1]*f[1] + f[2]*f[2]) / G0;
}

/* 4 A per ESC at a hover on all the motors; the current follows thrust^1.5 */
static void currents(void)
{
    if (S.frozen || S.t % 20u) return;
    float a[2] = { 0, 0 };
    const float th = S.pl.mass * G0 / (float)S.r->n;
    for (int i = 0; i < S.r->n; ++i) { const uint8_t e = ml_now()->out[i] > 4u; if (!S.dead[e]) a[e] += powf(fabsf(S.T[i]) / th, 1.5f); }
    for (int e = 0; e < 2; ++e) S.amps[e] = S.unknown[e] ? NAN : (S.wire[e] ? 0.0f : a[e]) + 0.15f * gauss();
    S.amps_ms = S.t;
}

/* one ESC after the other, each one every 24 ms (esc_tlm.c: about 40 Hz) */
static void answers(void)
{
    const uint32_t k = S.t % 24u;
    if (!S.tlm || k % 6u) return;
    for (uint32_t w = 0; w < 2u; ++w) for (int i = 0; i < S.r->n; ++i) {
        if (ml_now()->out[i] != 4u * w + k / 6u + 1u || S.mute[i]) continue;
        S.v[i].erpm = S.stop[i] ? 0u : (uint32_t)(200000.0f * sqrtf(fmaxf(S.T[i], 0.0f) / S.pl.tmax));
        S.v[i].temp_c = 40; S.v[i].wire = (uint8_t)w; S.v[i].ms = S.t;
    }
}

static float tilt(void) { const float *q = S.pl.q, c = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]); return acosf(c > 1 ? 1 : (c < -1 ? -1 : c)) / DEG; }

static void (*s_sensors)(fc_vert_t *v);         /* the test changes what the flight core sees */
static void (*s_on_event)(const fc_event_t *e);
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
    if (s_sensors) s_sensors(&v);
    fc_service(S.t, 1u, &v);
    fc_event_t e;
    while (fc_take_event(&e)) {
        if (s_on_event) s_on_event(&e);
        if (e.code == PV2_E_ESC_LOST) { S.lost++; S.arg = e.arg; S.t_lost = S.t; CHECK(e.level == PV2_EV_CRITICAL, "ESC_LOST is CRITICAL"); }
        if (e.code == PV2_E_MOTOR_STOPPED) { S.stopped++; S.stopped_arg = e.arg; }
        if (e.code == PV2_E_MOTOR_OUT) { S.out++; S.out_arg = e.arg; S.t_out = S.t; CHECK(e.level == PV2_EV_CRITICAL, "MOTOR_OUT is CRITICAL"); }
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
    if (S.t % 40u == 0u && !S.app_gone) app_send();
    currents();
    answers();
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
static inline void fly(uint16_t cm) { arm(); cmd(PV2_OP_TAKEOFF, &cm, 2); run(3000u + 25u * cm); CHECK(state().in_air && S.pl.p[2] > 0.008f * cm, "flying, h %.2f", (double)S.pl.p[2]); S.tilt_max = 0; S.h_min = S.pl.p[2]; }
static void sticks(int thr, int yaw, int pitch, int roll) { S.sticks = 1u; S.rc[0] = (int16_t)thr; S.rc[1] = (int16_t)yaw; S.rc[2] = (int16_t)pitch; S.rc[3] = (int16_t)roll; }

#endif /* MULTI_SIM_H */
