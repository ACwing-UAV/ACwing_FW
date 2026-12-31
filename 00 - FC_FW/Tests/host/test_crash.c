/**
 * Crash and grab detection (crash_detect.c) in closed loop: fc_core, cascade law and mixer on the 6-DOF plants of
 * plant6.h, with a floor, wind, blocked motors and a hand. Two frames: the 1S bench vehicle (hover 0.51) and
 * Mech B1 (hover 0.2, plant ASSUMED). The attitude is the true one with a constant error and gyro vibration: the
 * errors of the real estimator are not covered here.
 *
 *   1. flights that must NOT stop: the largest share of each limit reached is the margin
 *   2. real crashes and grabs: they must stop, in the time given
 *
 * crash_test -v prints every run.
 */
#include "app_link.h"
#include "test_frame.h"
#include "control_hooks.h"
#include "crash_detect.h"
#include "ctl_io.h"
#include "fc_core.h"
#include "flip.h"
#include "floor_near.h"
#include "mixer.h"
#include "params.h"
#include "plant6.h"
#include "proto_v2.h"
#include <stdio.h>
#include <stdlib.h>

static int s_fail, s_pass, s_verbose;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define DEG 0.017453292519943295f
enum { BENCH = 0, B1 = 1 };
static uint8_t s_in;          /* 1 = rules of the room (short times), 0 = outdoors */
#define LIMIT_TILT (s_in ? CD_TILT_MS : CD_OUTDOOR_MS)
#define LIMIT (s_in ? CD_INDOOR_MS : CD_OUTDOOR_MS)

typedef struct {
    plant_t  pl;
    float    foot;                    /* m: arm of the four contact points and height of the drone above and below it */
    uint32_t t;                       /* ms */
    uint8_t  app, sticks;             /* the app sends; RC instead of heartbeats */
    int16_t  rc[4];                   /* thr, yaw, pitch, roll */
    float    wind[3], cop;            /* m/s; m: height of the point where the wind pushes, above the centre of mass */
    float    torque[2];               /* N m, external, body roll and pitch */
    float    eff[4];                  /* thrust of each motor, 1 healthy, 0 blocked propeller */
    float    slope;                   /* rad, floor inclined about y */
    uint8_t  held; float hold_q[4];   /* a hand holds the drone at this attitude */
    float    att_err;                 /* rad, constant error of the roll estimate */
    float    vib;                     /* rad/s, 1-sigma gyro vibration */
    float    vcell, v_peak;
    float    h_err, h_drift;          /* m, m/s: error of the height estimate */
    uint32_t blind;                   /* ms without the attitude estimator */
    uint8_t  dirt;                    /* the ToF lens is covered: "on the floor" at any height */
    fn_t     fn; 
    cd_t     cd;                      /* a second detector on the same inputs: how close to its limits */
    uint32_t tilt_peak, blocked_peak, spin_peak; /* ms */
    uint32_t tilt_pc, blocked_pc, spin_pc, near_pc;       /* % of the limit in force: shorter near the floor */
    float    err_peak, push_peak, h_peak, hov;
    uint32_t t_stop; int stops, arg, disarmed, cause;
} sim_t;

static uint8_t s_motors;
static void motors_arm(uint8_t on) { s_motors = on; }
static float gauss(void)
{
    float s = 0.0f;
    for (int i = 0; i < 12; ++i) s += (float)rand() / (float)RAND_MAX;
    return s - 6.0f;
}
static void cmd(uint8_t op, const void *p, uint8_t n)
{
    fc_cmd_t c; memset(&c, 0, sizeof c);
    c.op = op; c.len = n; if (n) memcpy(c.p, p, n);
    (void)fc_post(&c);
}
static void set(uint8_t id, float v) { uint8_t why; CHECK(params_set(id, v, &why) == PV2_ACK_OK, "parameter %u = %g", id, v); }
static void mode(uint8_t m) { cmd(PV2_OP_SET_MODE, &m, 1); }

static void app_send(const sim_t *s)
{
    uint8_t b[11] = { PV2_OP_HEARTBEAT, 0 };
    fc_state_t st; fc_snapshot(&st);
    if (!s->sticks && !st.in_air) { appl_on_cmd_write(b, 2, s->t); return; }
    b[0] = PV2_OP_RC;                                            /* sticks left alone in the air: centred */
    if (s->sticks) memcpy(&b[2], s->rc, 8);
    appl_on_cmd_write(b, sizeof b, s->t);
}

static void sim_init(sim_t *s, int frame)
{
    memset(s, 0, sizeof *s);
    s->vcell = 4.0f;
    if (frame == B1) { plant_init_b1(&s->pl, PLANT_B1_MASS, 4.2f); s->foot = 0.0605f; }
    else             { plant_init(&s->pl, 0.51f * 4.0f * 0.343f / G0, 4.2f); s->foot = 0.028f; }
    s->app = 1u;
    for (int i = 0; i < 4; ++i) s->eff[i] = 1.0f;
    s->vib = 0.2f; s->att_err = 2.0f * DEG;
    srand(11);
    s_motors = 0u;
    appl_reset();
    fc_config_t c; memset(&c, 0, sizeof c);
    c.sensors = PV2_S_IMU | PV2_S_BARO | PV2_S_TOF | PV2_S_FLOW; c.n_motors = 4; c.motors_arm = motors_arm;
    fc_init(&c);
    params_defaults();
    test_frame(FRAME_BENCH);
    set(80, frame == B1 ? 0.17f : 0.51f);
    set(34, s_in ? 1.0f : 2.0f);                         /* flightArea */
    set(4, 45.0f); set(5, 360.0f);                       /* maxTilt, maxYawRate: the highest; a room has its own limits (indoor_rules.h) */
    set(30, 100.0f);                                     /* gfMaxAlt out of the way */
    fc_set_ground_info(1, 0, 0);
    cd_reset(&s->cd); fn_reset(&s->fn, 0.0f);
}

/* springs at the four arm tips, above and below: hard landings, a slope, a tip-over, upside down on the floor */
static void floor_contact(sim_t *s, float dt)
{
    plant_t *p = &s->pl;
    const float k = p->mass * 1500.0f, d = p->mass * 40.0f, nx = sinf(s->slope), nz = cosf(s->slope);
    float F[3] = { 0 }, M[3] = { 0 };
    for (int i = 0; i < 8; ++i) {
        const float r[3] = { (i & 1) ? s->foot : -s->foot, (i & 2) ? s->foot : -s->foot, (i & 4) ? 0.015f : -0.015f };
        float rw[3], wr[3], vw[3];
        rot(p->q, r, rw);
        const float vb[3] = { p->w[1]*r[2] - p->w[2]*r[1], p->w[2]*r[0] - p->w[0]*r[2], p->w[0]*r[1] - p->w[1]*r[0] };
        rot(p->q, vb, wr);
        for (int j = 0; j < 3; ++j) vw[j] = p->v[j] + wr[j];
        const float pen = -(nx * (p->p[0] + rw[0]) + nz * (p->p[2] + rw[2] - 0.015f));
        if (pen <= 0.0f) continue;
        const float vn = nx * vw[0] + nz * vw[2];
        float N = k * pen - d * vn; if (N < 0.0f) N = 0.0f;
        const float vt[3] = { vw[0] - vn * nx, vw[1], vw[2] - vn * nz };
        const float sp = sqrtf(vt[0]*vt[0] + vt[1]*vt[1] + vt[2]*vt[2]) + 0.05f;
        const float f[3] = { N * nx - 0.5f * N * vt[0] / sp, -0.5f * N * vt[1] / sp, N * nz - 0.5f * N * vt[2] / sp };
        const float mw[3] = { rw[1]*f[2] - rw[2]*f[1], rw[2]*f[0] - rw[0]*f[2], rw[0]*f[1] - rw[1]*f[0] };
        const float qc[4] = { p->q[0], -p->q[1], -p->q[2], -p->q[3] };
        float mb[3]; rot(qc, mw, mb);
        for (int j = 0; j < 3; ++j) { F[j] += f[j]; M[j] += mb[j]; }
    }
    for (int j = 0; j < 3; ++j) { p->v[j] += F[j] / p->mass * dt; p->w[j] += M[j] / p->J[j] * dt; }
}

static void environment(sim_t *s, float dt)
{
    plant_t *p = &s->pl;
    const float qc[4] = { p->q[0], -p->q[1], -p->q[2], -p->q[3] };
    float fw[3], fb[3];
    for (int j = 0; j < 3; ++j) { fw[j] = 0.3f * p->mass * (s->wind[j] - p->v[j]); p->v[j] += 0.3f * s->wind[j] * dt; }
    rot(qc, fw, fb);
    p->w[0] += (s->torque[0] - s->cop * fb[1]) / p->J[0] * dt;
    p->w[1] += (s->torque[1] + s->cop * fb[0]) / p->J[1] * dt;
    if (s->held) {
        memcpy(p->q, s->hold_q, sizeof p->q);
        memset(p->w, 0, sizeof p->w); memset(p->v, 0, sizeof p->v);
    }
}

static void quat_rp(float roll, float pitch, float q[4])
{
    const float a[4] = { cosf(pitch / 2), 0, sinf(pitch / 2), 0 }, b[4] = { cosf(roll / 2), sinf(roll / 2), 0, 0 };
    qmul(a, b, q);
}
static float tilt(const sim_t *s)
{
    const float c = 1.0f - 2.0f * (s->pl.q[1]*s->pl.q[1] + s->pl.q[2]*s->pl.q[2]);
    return acosf(c > 1 ? 1 : (c < -1 ? -1 : c)) / DEG;
}

static void fc_step(sim_t *s, const float q[4])
{
    const plant_t *p = &s->pl;
    fc_vert_t v; memset(&v, 0, sizeof v);
    v.valid = 1u; v.h = p->p[2] + s->h_err; v.vz = p->v[2];
    v.cos_tilt = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
    v.tof_h = p->p[2]; v.tof_ground = p->p[2] < 0.04f; v.tof_valid = (uint8_t)(!v.tof_ground && v.tof_h < 4.0f && v.cos_tilt > 0.866f);
    /* the estimate drifts while the ToF sees nothing; a reading brings it back */
    s->h_err = (v.tof_ground || v.tof_valid) ? 0.95f * s->h_err : s->h_err + s->h_drift * 0.004f;
    if (s->dirt) { v.tof_ground = v.tof_valid = 1u; v.tof_h = 0.0f; }
    v.flow_q = 80u; v.flow_usable = (uint8_t)(v.tof_valid && p->p[2] > 0.08f);
    v.yaw = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    v.vel_b[0] = cosf(v.yaw) * p->v[0] + sinf(v.yaw) * p->v[1]; v.vel_b[1] = -sinf(v.yaw) * p->v[0] + cosf(v.yaw) * p->v[1];
    v.f_g = 1.0f; v.v_cell = s->vcell;
    memcpy(v.w_b, p->w, sizeof v.w_b);
    v.w = sqrtf(p->w[0]*p->w[0] + p->w[1]*p->w[1] + p->w[2]*p->w[2]);
    /* the shadow detector, on what the core sees at this step */
    fc_state_t st; fc_snapshot(&st);
    fc_setpoint_t sp; fc_setpoint(&sp);
    ctl_cmd_t c; ctl_io_take_cmd(&c);
    cd_in_t in; memset(&in, 0, sizeof in);
    in.exempt = (uint8_t)(st.autom == PV2_AUTO_FLIP || st.autom == PV2_AUTO_LAUNCH || (st.mode == PV2_MODE_ACRO && st.autom == PV2_AUTO_NONE));
    in.flying = (uint8_t)(st.in_air && !(st.autom == PV2_AUTO_TAKEOFF && s->h_peak < 0.10f)); memcpy(in.q, q, sizeof in.q);
    in.roll = sp.roll; in.pitch = sp.pitch; in.torque[0] = c.torque[0]; in.torque[1] = c.torque[1];
    in.thrust = sp.thrust; in.hover = st.hover; in.indoor = s_in; { const mixer_cfg_t mx = { PARAM(P_MOTOR_IDLE), PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL }; in.top = mixer_ceiling(&mx, s->vcell); } memcpy(in.w, p->w, sizeof in.w);
    in.floor = st.armed ? fn_step(&s->fn, 1u, v.h, v.tof_valid, v.tof_ground, v.tof_h, 4u) : FN_FAR;
    if (!st.armed) fn_reset(&s->fn, v.h);
    if (p->p[2] > s->h_peak) s->h_peak = p->p[2];
    if (st.in_air) s->hov = st.hover;
    if (st.armed) {
        (void)cd_step(&s->cd, &in, 4u);
        if (s->cd.tilt_ms > s->tilt_peak) s->tilt_peak = s->cd.tilt_ms;
        if (s->cd.blocked_ms > s->blocked_peak) s->blocked_peak = s->cd.blocked_ms;
        if (s->cd.spin_ms > s->spin_peak) s->spin_peak = s->cd.spin_ms;
        const uint8_t quick = (uint8_t)(s_in || in.floor != FN_FAR);
        const uint32_t lt = quick ? CD_TILT_MS : CD_OUTDOOR_MS, lo = quick ? CD_INDOOR_MS : CD_OUTDOOR_MS;
        if (100u * s->cd.tilt_ms / lt > s->tilt_pc) s->tilt_pc = 100u * s->cd.tilt_ms / lt;
        if (100u * s->cd.blocked_ms / lo > s->blocked_pc) s->blocked_pc = 100u * s->cd.blocked_ms / lo;
        if (100u * s->cd.spin_ms / lo > s->spin_pc) s->spin_pc = 100u * s->cd.spin_ms / lo;
        if (100u * s->cd.near_ms / CD_INDOOR_MS > s->near_pc) s->near_pc = 100u * s->cd.near_ms / CD_INDOOR_MS;
        if (s->cd.err_deg > s->err_peak) s->err_peak = s->cd.err_deg;
        const float u = hypotf(s->cd.torque_lp[0], s->cd.torque_lp[1]); if (u > s->push_peak) s->push_peak = u;
    } else cd_reset(&s->cd);
    fc_service(s->t, s->blind == 0u, &v);
    if (s->blind) s->blind -= 4u;
    fc_event_t e;
    while (fc_take_event(&e)) {
        if (e.code == PV2_E_CRASH_STOP) { s->stops++; s->arg = e.arg; s->t_stop = s->t; CHECK(e.level == PV2_EV_CRITICAL, "CRASH_STOP is CRITICAL"); }
        if (e.code == PV2_E_DISARMED) { s->disarmed++; s->cause = e.arg; }
    }
    ctl_io_feed_cell_voltage(s->vcell);
    ctl_io_feed_attitude(q);
    ctl_io_attitude(0.004f);
}

static void step_1ms(sim_t *s)
{
    s->t++;
    if (s->app && s->t % 40u == 0u) app_send(s);
    float q[4]; const float e[4] = { cosf(s->att_err / 2), sinf(s->att_err / 2), 0, 0 };
    qmul(s->pl.q, e, q);
    if (s->t % 4u == 0u) fc_step(s, q);
    const float g[3] = { s->pl.w[0] + s->vib * gauss(), s->pl.w[1] + s->vib * gauss(), s->pl.w[2] + s->vib * gauss() };
    ctl_io_feed_rates(g);
    ctl_io_rate(0.001f);
    mixer_out_t o; memset(&o, 0, sizeof o);
    ctl_cmd_t c; ctl_io_take_cmd(&c);
    fc_setpoint_t sp; fc_setpoint(&sp);
    if (s_motors && !sp.motors_off && c.kind == CTL_CMD_THRUST_TORQUE) {
        const mixer_cfg_t m = { PARAM(P_MOTOR_IDLE), PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL };
        mixer_run(c.collective, c.torque, s->vcell, &m, &o);
    }
    s->pl.vcell = s->vcell;
    for (int i = 0; i < 4; ++i) o.duty[i] *= sqrtf(s->eff[i]);
    for (int i = 0; i < 2; ++i) { plant_step(&s->pl, o.duty, 0.5e-3f); environment(s, 0.5e-3f); if (s->pl.p[2] < 0.4f || s->slope > 0) floor_contact(s, 0.5e-3f); }
}
static void run(sim_t *s, uint32_t ms) { while (ms--) step_1ms(s); }
static void run_until_stop(sim_t *s, uint32_t ms) { while (ms-- && !s->disarmed) step_1ms(s); }

static void arm(sim_t *s)
{
    const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
    run(s, 300); cmd(PV2_OP_ARM, m, 2); run(s, 100);
}
static void fly(sim_t *s, uint16_t cm) { arm(s); cmd(PV2_OP_TAKEOFF, &cm, 2); run(s, 3000u + 25u * cm); }
static void sticks(sim_t *s, int thr, int yaw, int pitch, int roll) { s->sticks = 1u; s->rc[0] = (int16_t)thr; s->rc[1] = (int16_t)yaw; s->rc[2] = (int16_t)pitch; s->rc[3] = (int16_t)roll; }

/* the margins of a flight that must not stop: at most `lim` % of the time of a rule */
static void no_stop(sim_t *s, const char *name, int frame, uint32_t lim)
{
    const uint32_t a = s->tilt_pc, b = s->blocked_pc, c = s->spin_pc, d = s->near_pc;
    if (s_verbose) printf("  %-44s %-5s tilt %3u %%  blocked %3u %%  spin %3u %%  near the floor %3u %%  (error %5.1f deg, torque %.3f)\n", name, frame ? "B1" : "bench", (unsigned)a, (unsigned)b, (unsigned)c, (unsigned)d, s->err_peak, s->push_peak);
    CHECK(s->stops == 0, "%s, %s: FALSE STOP, rule %d value %d", name, frame ? "B1" : "bench", s->arg >> 8, s->arg & 0xFF);
    CHECK(a <= lim && b <= lim && c <= lim && d <= lim, "%s, %s: margin (%u %%, %u %%, %u %%, %u %%)", name, frame ? "B1" : "bench", (unsigned)a, (unsigned)b, (unsigned)c, (unsigned)d);
}
static void clear_peaks(sim_t *s) { s->tilt_peak = s->blocked_peak = s->spin_peak = s->tilt_pc = s->blocked_pc = s->spin_pc = s->near_pc = 0u; s->err_peak = s->push_peak = 0.0f; }

/* ------------------------------------------------------------ 1. flights that must not stop */
#define LIM 70u         /* % of the time of a rule that a normal flight may use */

static void gusts(sim_t *s, float mean, float sd, uint32_t ms)
{
    float g[3] = { 0 };
    for (uint32_t k = 0; k < ms; ++k) {
        if (k % 4u == 0u) for (int j = 0; j < 3; ++j) { g[j] += -g[j] * 0.004f / 0.5f + sd * sqrtf(2.0f * 0.004f / 0.5f) * gauss(); s->wind[j] = (j == 0 ? mean : 0.0f) + (j == 2 ? 0.5f : 1.0f) * g[j]; }
        step_1ms(s);
    }
}

static void test_normal(int frame)
{
    sim_t s;
    sim_init(&s, frame); fly(&s, 150); run(&s, 3000); cmd(PV2_OP_LAND, NULL, 0); run(&s, 9000);
    CHECK(s.disarmed == 1 && s.cause == PV2_DISARM_LANDED, "%d: take-off, hover, landing (%d, cause %d)", frame, s.disarmed, s.cause);
    no_stop(&s, "take-off, hover, landing", frame, LIM);

    sim_init(&s, frame); s.slope = 10.0f * DEG; fly(&s, 150); no_stop(&s, "take-off from a 10 deg slope", frame, LIM);

    /* hover thrust set for the other vehicle: too little, it climbs late; too much, it jumps */
    sim_init(&s, frame); set(80, frame == B1 ? 0.51f : 0.20f); fly(&s, 150); run(&s, 4000); cmd(PV2_OP_LAND, NULL, 0); run(&s, 6000);
    if (s_verbose) printf("  (hoverThr %.2f: hover found %.2f, height reached %.2f m)\n", frame == B1 ? 0.51f : 0.20f, s.hov, s.h_peak);
    no_stop(&s, "hoverThr of the other vehicle", frame, LIM);

    /* wind: the frame's drag at 2 cm above the centre of mass */
    sim_init(&s, frame); s.cop = 0.02f; fly(&s, 300); mode(PV2_MODE_POS_HOLD);
    gusts(&s, 0.0f, 0.0f, 1000); s.wind[0] = 8.0f; run(&s, 5000); s.wind[0] = -8.0f; run(&s, 5000);
    no_stop(&s, "wind steps +8 / -8 m/s", frame, LIM);
    sim_init(&s, frame); s.cop = 0.02f; fly(&s, 300); gusts(&s, 5.0f, 3.0f, 20000); no_stop(&s, "wind 5 m/s with gusts, 3 m/s rms", frame, LIM);

    /* off-centre battery: a constant torque, 30 % of the arm */
    sim_init(&s, frame); s.torque[0] = s.torque[1] = 0.21f * s.pl.arm * s.pl.mass * G0; fly(&s, 200); run(&s, 5000);
    no_stop(&s, "centre of mass 30 % of the arm off", frame, LIM);

    /* vibration five times the normal one */
    sim_init(&s, frame); s.vib = 1.0f; fly(&s, 200); sticks(&s, 0, 0, 800, 0); run(&s, 1500); sticks(&s, 0, 0, -800, 0); run(&s, 1500);
    no_stop(&s, "vibration 1 rad/s rms", frame, LIM);
}

static void test_aggressive(int frame)
{
    static const uint16_t period[] = { 150, 250, 400, 700, 1500 };
    static const float vcell[] = { 4.0f, 3.4f };
    for (int b = 0; b < 2; ++b) {
        for (unsigned i = 0; i < sizeof period / sizeof period[0]; ++i) {
            sim_t s; sim_init(&s, frame); fly(&s, 300);
            mode(PV2_MODE_ANGLE);
            if (b) { s.pl.mass *= 1.15f; run(&s, 3000); s.vcell = vcell[b]; }      /* heavy and a low battery: the bench vehicle has 1.12 x its weight */
            clear_peaks(&s);
            s.pl.p[2] = 300.0f; sticks(&s, 300, 0, 0, 0); run(&s, 100);
            for (int k = 0; k < 10000 / period[i]; ++k) { const int d = (k & 1) ? -1000 : 1000; sticks(&s, k % 3 ? 1000 : -400, (k / 4) & 1 ? 1000 : -1000, d, (k & 2) ? d : -d); run(&s, period[i]); }
            char n[64]; snprintf(n, sizeof n, "ANGLE at the limits, reversals %u ms, %.1f V", period[i], vcell[b]);
            no_stop(&s, n, frame, LIM);
        }
    }
    /* saturated: full collective, then stick at the bottom in the air (idle motors, little control) with full stick */
    sim_t s; sim_init(&s, frame); fly(&s, 300); mode(PV2_MODE_ANGLE);
    s.pl.p[2] = 300.0f; sticks(&s, 1000, 0, 1000, 1000); run(&s, 1500); sticks(&s, -1000, 0, -1000, -1000); run(&s, 1500); sticks(&s, 1000, 0, 0, 0); run(&s, 1500);
    no_stop(&s, "full collective, then none, with full stick", frame, LIM);
}

/* hard landings: fallen from height at a tilt, motors at hover or idle; the pilot has not disarmed */
static void test_hard_landing(int frame)
{
    static const float h[] = { 0.3f, 0.8f, 1.5f };
    for (int i = 0; i < 3; ++i) for (int a = 0; a <= 30; a += 15) {
        sim_t s; sim_init(&s, frame); fly(&s, 200); mode(PV2_MODE_ANGLE); sticks(&s, -1000, 0, 0, 0); 
        s.pl.p[2] = h[i]; s.pl.v[2] = 0.0f; quat_rp(a * DEG, 0.0f, s.pl.q); s.pl.v[1] = -0.5f; run(&s, 3000);
        char n[64]; snprintf(n, sizeof n, "falls from %.1f m, %d deg", h[i], a);
        no_stop(&s, n, frame, LIM);
        CHECK(tilt(&s) < 10.0f, "%s: on its feet", n);
    }
}

/* a hit that the drone survives: how long the rules see it */
static float hit(int frame, int axis, float rate, sim_t *out)
{
    sim_t s; sim_init(&s, frame); fly(&s, 300); s.pl.p[2] = 10.0f; clear_peaks(&s);
    sticks(&s, 0, 0, 0, 0); mode(PV2_MODE_ANGLE); run(&s, 40);
    s.pl.w[axis] += rate;
    float mx = 0.0f;
    for (int k = 0; k < 2500; ++k) { step_1ms(&s); if (tilt(&s) > mx) mx = tilt(&s); }
    *out = s;
    return mx;
}
static void test_hits(int frame)
{
    for (int ax = 0; ax < 3; ax += 2) for (float r = 5.0f; r <= 45.0f; r += 5.0f) {
        sim_t s; const float mx = hit(frame, ax, r, &s);
        if (s_verbose) printf("  hit on the %s of %2.0f rad/s                      %-5s max tilt %5.1f deg, tilt %3u ms, blocked %3u ms, spin %3u ms%s\n", ax ? "yaw " : "roll", r, frame ? "B1" : "bench", mx, (unsigned)s.tilt_peak, (unsigned)s.blocked_peak, (unsigned)s.spin_peak, s.stops ? "  STOP" : "");
        CHECK(s.stops == 0, "hit of %.0f rad/s on axis %d, tilt %.0f deg: recovers, no stop", r, ax, mx);
    }
}

/* attitudes the pilot or an automatic action asked for: ACRO, the way back from ACRO, the flip */
static void test_exempt(int frame)
{
    sim_t s;
    sim_init(&s, frame); fly(&s, 300); s.pl.p[2] = 60.0f; mode(PV2_MODE_ACRO); sticks(&s, 0, 0, 0, 700); run(&s, 4000);
    no_stop(&s, "ACRO, rolling", frame, 0u);
    for (int how = 0; how < 3; ++how) for (int k = 0; k < 6; ++k) {
        sim_init(&s, frame); fly(&s, 300); s.pl.p[2] = 60.0f; mode(PV2_MODE_ACRO); sticks(&s, 0, 0, 0, 0); run(&s, 100);
        quat_rp((150.0f + 10.0f * k) * DEG, 0.1f, s.pl.q); memset(s.pl.w, 0, sizeof s.pl.w);
        run(&s, 500);                                     /* inverted, held by the pilot */
        if (how == 0) mode(PV2_MODE_ANGLE);
        if (how == 1) cmd(PV2_OP_LAND, NULL, 0);
        if (how == 2) s.app = 0u;                         /* silence: neutral sticks, then HOLD */
        run(&s, 3000);
        CHECK(s.stops == 0 && tilt(&s) < 60.0f, "from ACRO upside down (%d, %d): recovers (stops %d, tilt %.0f)", how, k, s.stops, tilt(&s));
    }
    if (frame == B1) {
        const uint8_t axis = FL_ROLL_RIGHT;
        sim_init(&s, frame); fly(&s, 300); s.pl.p[2] = 6.0f; cmd(PV2_OP_SET_MODE, (const uint8_t[1]){ PV2_MODE_ALT_HOLD }, 1); sticks(&s, 0, 0, 0, 0); run(&s, 1500);
        cmd(PV2_OP_FLIP, &axis, 1);
        float mx = 0.0f; for (int k = 0; k < 2500; ++k) { step_1ms(&s); if (tilt(&s) > mx) mx = tilt(&s); }
        CHECK(mx > 170.0f, "the flip turns over (%.0f deg)", mx);
        no_stop(&s, "FLIP", frame, LIM);
    }
}

/* ------------------------------------------------------------ 2. crashes and grabs: they must stop */
static void stops_within(sim_t *s, const char *name, int frame, uint32_t t0, uint32_t max_ms)
{
    run_until_stop(s, 4000);
    if (s_verbose) printf("  %-44s %-5s rule %d value %3d after %4u ms\n", name, frame ? "B1" : "bench", s->arg >> 8, s->arg & 0xFF, s->stops ? (unsigned)(s->t_stop - t0) : 9999u);
    CHECK(s->stops == 1 && s->disarmed == 1 && s->cause == PV2_DISARM_CRASH && !s_motors, "%s, %s: stopped (%d, cause %d)", name, frame ? "B1" : "bench", s->stops, s->cause);
    CHECK(s->stops && s->t_stop - t0 <= max_ms, "%s, %s: in %u ms", name, frame ? "B1" : "bench", (unsigned)(s->t_stop - t0));
}

static void test_crash(int frame)
{
    static const int held_deg[] = { 20, 30, 45, 90, 150, 180 };
    for (unsigned i = 0; i < sizeof held_deg / sizeof held_deg[0]; ++i) for (int m = 0; m < 2; ++m) {
        sim_t s; sim_init(&s, frame); fly(&s, 150);
        if (m) { mode(PV2_MODE_ANGLE); sticks(&s, 0, 0, 0, 0); run(&s, 200); }
        quat_rp(held_deg[i] * DEG, 0.0f, s.hold_q); s.held = 1u;
        char n[64]; snprintf(n, sizeof n, "held by hand at %d deg, %s", held_deg[i], m ? "ANGLE" : "POS_HOLD");
        stops_within(&s, n, frame, s.t, held_deg[i] > 70 ? LIMIT_TILT + 20u : LIMIT + 300u);
    }
    for (int land = 0; land < 2; ++land) {   /* caught in flight, or during a landing; the hand moves +-8 deg at 1 Hz */
        sim_t s; sim_init(&s, frame); fly(&s, 150);
        if (land) { cmd(PV2_OP_LAND, NULL, 0); run(&s, 1000); }
        const uint32_t t0 = s.t; s.held = 1u;
        for (uint32_t k = 0; k < 4000u && !s.disarmed; ++k) { quat_rp((30.0f + 8.0f * sinf(6.283f * 1e-3f * (float)k)) * DEG, 0.0f, s.hold_q); step_1ms(&s); }
        stops_within(&s, land ? "caught by hand during LAND" : "caught by hand, moving", frame, t0, LIMIT + 1000u);
    }
    for (int m = 0; m < 4; ++m) {
        /* it falls 1.5 m, turning over: stopped on the floor, unless it comes to rest on its feet (nothing to detect) */
        sim_t s; sim_init(&s, frame); fly(&s, 150); s.eff[m] = 0.0f;
        char n[64]; snprintf(n, sizeof n, "propeller %d blocked in flight", m + 1);
        s.h_drift = s_in ? -0.25f : 0.25f;                /* the estimate drifts while it tumbles */
        const uint32_t t0 = s.t; uint32_t seen = s.t;     /* since when it has been over, or spinning, without a break */
        for (int k = 0; k < 4000 && !s.stops; ++k) {
            step_1ms(&s);
            if (!s.stops && fabsf(s.pl.w[2]) <= CD_SPIN_RATE && tilt(&s) <= CD_TILT_DEG) seen = s.t;
        }
        if (s_verbose) printf("  %-44s %-5s rule %d value %3d after %4u ms (tilt %.0f deg)\n", n, frame ? "B1" : "bench", s.arg >> 8, s.arg & 0xFF, s.stops ? (unsigned)(s.t_stop - t0) : 9999u, tilt(&s));
        CHECK(s.stops == 1 && s.t_stop - t0 <= 1500u, "%s, %d: stopped in %u ms, 0.7 s of them falling", n, frame, (unsigned)(s.t_stop - t0));
        /* it may slide on its feet for a while before it spins: the time counts from the spin, not from the fault */
        if (s.stops && s.arg >> 8 != CD_BLOCKED) CHECK(s.t_stop - seen <= LIMIT + 20u, "%s, %d: %u ms after it turned over or spun", n, frame, (unsigned)(s.t_stop - seen));
    }
    {   /* lands upside down after a hit on a wall */
        sim_t s; sim_init(&s, frame); fly(&s, 50); quat_rp(170.0f * DEG, 0.0f, s.pl.q); s.pl.p[2] = 0.05f;
        stops_within(&s, "upside down on the floor", frame, s.t, LIMIT_TILT + 100u);
    }
    if (frame == BENCH) {   /* a foot caught at take-off, until it tips over (B1 has the thrust to hold it up) */
        sim_t s; sim_init(&s, frame); arm(&s); const uint16_t cm = 150; cmd(PV2_OP_TAKEOFF, &cm, 2);
        s.torque[0] = 1.2f * s.pl.arm * s.pl.mass * G0; const uint32_t t0 = s.t;
        stops_within(&s, "tips over at take-off", frame, t0, s_in ? 1500u : 4000u);
    }
    {   /* armed, on the ground, turned over by hand */
        sim_t s; sim_init(&s, frame); arm(&s); quat_rp(0.0f, 120.0f * DEG, s.hold_q); s.held = 1u;
        stops_within(&s, "armed on the ground, turned over", frame, s.t, LIMIT_TILT + 20u);
    }
}

/* near the floor the times are short: what must not stop there, and a ToF that lies high up */
static void test_floor(int frame)
{
    for (int m = 0; m < 2; ++m) for (int e = 0; e < 2; ++e) {        /* manual take-off, hover thrust set far too low */
        sim_t s; sim_init(&s, frame); set(80, frame == B1 ? 0.12f : 0.20f); arm(&s); mode(m ? PV2_MODE_ALT_HOLD : PV2_MODE_ANGLE);
        for (int k = 0; k <= 40; ++k) { sticks(&s, m ? 300 : -1000 + 25 * k, 0, e ? 200 : 0, 0); run(&s, 100); }
        char n[64]; snprintf(n, sizeof n, "slow take-off, hoverThr too low, %s%s", m ? "ALT_HOLD" : "ANGLE", e ? ", stick" : "");
        no_stop(&s, n, frame, LIM);
    }
    {   /* 30 cm over the floor, quick stick */
        sim_t s; sim_init(&s, frame); fly(&s, 50); clear_peaks(&s);
        for (int k = 0; k < 20; ++k) { const int d = (k & 1) ? -700 : 700; sticks(&s, 0, d, d, (k & 2) ? d : -d); run(&s, 300); }
        no_stop(&s, "low flight, quick stick", frame, LIM);
    }
    {   /* touch and go: pushed onto the floor from the hover, then up again */
        sim_t s; sim_init(&s, frame); fly(&s, 100); mode(PV2_MODE_ALT_HOLD); clear_peaks(&s);
        for (int k = 0; k < 4; ++k) { sticks(&s, -600, 0, 0, 0); run(&s, 1800); sticks(&s, 800, 0, 0, 0); run(&s, 1500); }
        no_stop(&s, "touch and go", frame, LIM);
    }
    if (!s_in) {   /* dirt on the lens at 20 m: "on the floor". Full speed against the wind is thrust and torque for seconds */
        sim_t s; sim_init(&s, frame); s.cop = frame == B1 ? 0.05f : 0.02f; fly(&s, 300); mode(PV2_MODE_ANGLE); s.pl.p[2] = 20.0f; sticks(&s, 0, 0, 0, 0); run(&s, 200); s.dirt = 1u; clear_peaks(&s);
        s.wind[0] = -8.0f; s.torque[0] = (frame == B1 ? 0.95f : 0.38f) * s.pl.arm * s.pl.mass * G0; sticks(&s, 400, 0, 800, 0); run(&s, 3000);
        no_stop(&s, "ToF lens covered at 20 m", frame, LIM);
        CHECK(s.push_peak > CD_TORQUE, "lens covered: the torque is there (%.2f), only the height says no", s.push_peak);
        /* the estimator stops for a moment, 20 m up: the floor must not move there. Turned over for 0.9 s: the long time */
        for (int dirt = 0; dirt < 2; ++dirt) {
            sim_init(&s, frame); fly(&s, 300); s.pl.p[2] = 20.0f; run(&s, 200); s.dirt = (uint8_t)dirt; s.blind = 40u; run(&s, 60);
            quat_rp(100.0f * DEG, 0.0f, s.hold_q); s.held = 1u; run(&s, 900);
            CHECK(s.stops == 0, "turned over for 0.9 s at 20 m, after a pause of the estimator (%d): no stop", dirt);
        }
    }
}

/* the distance from the floor alone */
static void test_floor_near(void)
{
    fn_t f; fn_reset(&f, 5.0f);
    CHECK(fn_step(&f, 1u, 5.02f, 1u, 1u, 0.0f, 4u) == FN_CONTACT, "armed on the floor");
    CHECK(fn_step(&f, 1u, 6.5f, 1u, 0u, 1.5f, 4u) == FN_FAR, "1.5 m: far");
    CHECK(fn_step(&f, 1u, 5.4f, 0u, 0u, 1.5f, 4u) == FN_NEAR, "0.4 m, no reading: near by the estimate");
    CHECK(fn_step(&f, 1u, 6.5f, 1u, 1u, 0.0f, 4u) == FN_FAR && fn_step(&f, 1u, 6.5f, 1u, 0u, 0.0f, 4u) == FN_FAR, "contact reading at 1.5 m: far");
    CHECK(fabsf(f.floor_h - 5.0f) < 1e-4f, "and the floor has not moved");
    CHECK(fn_step(&f, 1u, 6.5f, 1u, 0u, 0.3f, 4u) == FN_NEAR, "a table under it, seen from 0.3 m: near");
    CHECK(fn_step(&f, 0u, 6.3f, 0u, 1u, 0.0f, 4u) == FN_FAR, "no height: far");
    CHECK(fn_step(&f, 1u, NAN, 0u, 1u, 0.0f, 4u) == FN_FAR, "a height that is not a number: far");
    int k = 0; while (fn_step(&f, 1u, 6.3f, 0u, 0u, 0.0f, 4u) == FN_NEAR && k < 5000) k++;
    CHECK(k * 4 > 2900 && k * 4 < 3050, "no reading for 3 s: far again (%d ms)", k * 4);
    CHECK(fn_step(&f, 1u, 6.25f, 0u, 1u, 0.0f, 4u) == FN_CONTACT, "a contact where the floor was: contact, however long");
}

/* the module alone: the limits, the reset of the timers, the wait after an exempt phase */
static void test_module(void)
{
    cd_t c; cd_in_t in; cd_reset(&c); memset(&in, 0, sizeof in);
    in.q[0] = 1.0f; in.thrust = in.hover = 0.5f; in.flying = 1u; in.indoor = 1u; in.top = 1.0f;
    quat_rp(69.0f * DEG, 0.0f, in.q);
    int n = 0; for (int k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u) != CD_NONE;
    CHECK(n == 0, "69 deg for 4 s: nothing");
    quat_rp(71.0f * DEG, 0.0f, in.q);
    for (int k = 0; k < 99; ++k) n += cd_step(&c, &in, 4u);
    quat_rp(60.0f * DEG, 0.0f, in.q); n += cd_step(&c, &in, 4u);
    CHECK(n == 0 && c.tilt_ms == 0u, "71 deg for 396 ms: nothing, and the time starts again");
    quat_rp(71.0f * DEG, 0.0f, in.q);
    int k = 0; while (cd_step(&c, &in, 4u) == CD_NONE && k < 1000) k++;
    CHECK(k == 99 && cd_value(&c, CD_TILT) == 71u, "71 deg: at 400 ms (%d), value %u", (k + 1) * 4, cd_value(&c, CD_TILT));

    /* torque without an attitude error, and pushing away from the wanted attitude: not blocked */
    cd_reset(&c); in.q[0] = 1.0f; in.q[1] = in.q[2] = in.q[3] = 0.0f; in.torque[0] = 0.5f; n = 0;
    for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "full torque, attitude as wanted: nothing");
    quat_rp(-30.0f * DEG, 0.0f, in.q); in.torque[0] = -0.5f;
    for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "torque the other way: nothing");
    in.torque[0] = 0.5f; k = 0; while (cd_step(&c, &in, 4u) == CD_NONE && k < 1000) k++;
    CHECK(k > 120 && k < 150, "30 deg off with the torque towards level: blocked (%d ms)", (k + 1) * 4);
    /* the motor limit counts as the battery does: no room left for torque, not judged */
    in.top = 0.55f; n = 0; cd_reset(&c); for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "collective 0.50 under a motor limit of 0.55: not judged");
    in.top = 1.0f;
    in.flying = 0u; n = 0; for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "not flying: not judged");
    /* pitch, with a heading: the same */
    { const float h[4] = { cosf(1.0f), 0, 0, sinf(1.0f) }; float p[4]; quat_rp(0.0f, 30.0f * DEG, p); qmul(h, p, in.q); }
    in.flying = 1u; in.torque[0] = 0.0f; in.torque[1] = -0.2f; cd_reset(&c);
    k = 0; while (cd_step(&c, &in, 4u) != CD_BLOCKED && k < 1000) k++;
    CHECK(k > 120 && k < 165 && fabsf(c.err_deg - 30.0f) < 0.1f, "pitch at a heading of 115 deg: blocked (%d ms, %.1f deg)", (k + 1) * 4, c.err_deg);

    /* a spin; the times outdoors; the exempt phases start the times again */
    cd_reset(&c); memset(&in, 0, sizeof in); in.q[0] = 1.0f; in.indoor = 1u; in.w[2] = -14.0f; n = 0;
    for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "yaw rate of 14 rad/s: nothing");
    in.w[2] = -16.0f; k = 0; while (cd_step(&c, &in, 4u) != CD_SPIN && k < 1000) k++;
    CHECK(k == 124 && cd_value(&c, CD_SPIN) == 16u, "yaw rate of 16 rad/s: at 500 ms (%d)", (k + 1) * 4);
    in.exempt = 1u; for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "exempt: nothing");
    in.exempt = in.indoor = 0u; in.w[2] = 0.0f; quat_rp(180.0f * DEG, 0.0f, in.q);
    k = 0; while (cd_step(&c, &in, 4u) != CD_TILT && k < 1000) k++;
    CHECK(k == 374, "outdoors, upside down after an exempt phase: 1.5 s to recover (%d ms)", (k + 1) * 4);
    in.floor = FN_NEAR; cd_reset(&c); k = 0; while (cd_step(&c, &in, 4u) != CD_TILT && k < 1000) k++;
    CHECK(k == 99, "the same near the floor: 0.4 s (%d ms)", (k + 1) * 4);
    /* level on the floor, pushing */
    cd_reset(&c); memset(&in, 0, sizeof in); in.q[0] = 1.0f; in.flying = 1u; in.hover = 0.5f; in.thrust = 0.6f; in.top = 1.0f; in.torque[1] = -0.2f;
    in.floor = FN_CONTACT; n = 0; for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "has not left the floor yet: a take-off");
    in.floor = FN_NEAR; n += cd_step(&c, &in, 4u); in.floor = FN_CONTACT;
    k = 0; while (cd_step(&c, &in, 4u) != CD_BLOCKED && k < 1000) k++;
    CHECK(n == 0 && k == 124, "back on the floor and pushing: 0.5 s (%d ms)", (k + 1) * 4);
    in.thrust = 0.52f; n = 0; for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    in.thrust = 0.6f; in.torque[1] = 0.05f; for (k = 0; k < 1000; ++k) n += k > 50 ? cd_step(&c, &in, 4u) : (cd_step(&c, &in, 4u), 0);
    CHECK(n == 0, "less thrust, or no torque: nothing");
    in.flying = 0u; n = cd_step(&c, &in, 4u); in.flying = 1u; in.torque[1] = 0.2f; for (k = 0; k < 1000; ++k) n += cd_step(&c, &in, 4u);
    CHECK(n == 0, "landed, then a new take-off: not judged until it leaves the floor");
}

int main(int argc, char **argv)
{
    s_verbose = argc > 1;
    test_module(); test_floor_near();
    for (int f = BENCH; f <= B1; ++f) for (s_in = 0; s_in < 2; ++s_in) {
        if (s_verbose) printf("%s, %s\n", f ? "Mech B1 (assumed plant)" : "bench vehicle", s_in ? "indoors" : "outdoors");
        test_normal(f); test_aggressive(f); test_hard_landing(f); test_hits(f);
        if (!s_in) test_exempt(f);
        test_crash(f); test_floor(f);
    }
    printf("crash: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
