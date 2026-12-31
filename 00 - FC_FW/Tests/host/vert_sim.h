/**
 * Vertical simulation shared by test_vert.c and test_land.c: fc_core, cascade law, mixer, hover estimate and altitude
 * filter with noisy sensors on the plants of plant6.h (level, vertical axis only).
 */
#ifndef VERT_SIM_H
#define VERT_SIM_H

#include "alt_ctrl.h"
#include "test_frame.h"
#include "alt_est.h"
#include "app_link.h"
#include "control_hooks.h"
#include "ctl_io.h"
#include "fc_core.h"
#include "hover_est.h"
#include "mixer.h"
#include "params.h"
#include "plant6.h"
#include "proto_v2.h"
#include <stdio.h>
#include <stdlib.h>

static int s_fail, s_pass;
static __attribute__((unused)) int s_verbose;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define VCELL    4.0f
#define BARO     1u
#define TOF      2u
#define PILOT    INT16_MIN      /* sticks left alone: heartbeats on the ground, centred RC in the air */
#define NO_RC    (INT16_MIN + 1) /* heartbeats only, always */

typedef struct {
    plant_t   pl;
    alt_est_t est;
    uint32_t  t;                /* ms */
    uint8_t   src;              /* sources that still answer: BARO | TOF */
    uint8_t   app;              /* the app sends */
    int16_t   thr;              /* RC throttle, PILOT = heartbeats only */
    uint8_t   armed, was_armed, contact;
    uint8_t   sat;               /* a sample of the 4 ms was saturated */
    float     floor, baro_off;  /* m: the floor below the drone, error of the barometer */
    float     true_h, a_sum, a_lp, v_contact, h_max, thrust;
    uint32_t  t_contact, t_disarm;
    int       n_landed, n_disarmed, n_aborted, cause;
} sim_t;

static uint8_t s_motors;
static void  (*s_on_event)(const fc_event_t *e);               /* every event, as the flight core raises it */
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
static uint8_t set(uint8_t id, float v) { uint8_t why; return params_set(id, v, &why); }

static void app_send(const sim_t *s)
{
    uint8_t b[11] = { PV2_OP_HEARTBEAT, 0 };
    fc_state_t st; fc_snapshot(&st);
    if (s->thr == NO_RC || (s->thr == PILOT && !st.in_air)) { appl_on_cmd_write(b, 2, s->t); return; }
    const int16_t thr = (s->thr == PILOT) ? 0 : s->thr;
    b[0] = PV2_OP_RC; memcpy(&b[2], &thr, 2);
    appl_on_cmd_write(b, sizeof b, s->t);
}

/* hover: true normalised hover thrust; seed: parameter hoverThr; fitted: sensors in CAPS */
static void sim_init(sim_t *s, float hover, float seed, uint8_t fitted)
{
    memset(s, 0, sizeof *s);
    plant_init_b1(&s->pl, 1.0f, VCELL);
    if (hover > 0.4f) plant_init(&s->pl, 1.0f, VCELL);          /* the bench vehicle */
    s->pl.mass = hover * 4.0f * s->pl.tmax / G0;
    s->src = fitted; s->app = 1u; s->thr = PILOT;
    alt_est_cfg_t ac; alt_est_default_cfg(&ac); alt_est_init(&s->est, &ac);
    srand(7);
    s_motors = 0u;
    appl_reset();
    fc_config_t c; memset(&c, 0, sizeof c);
    c.sensors = (uint16_t)(PV2_S_IMU | ((fitted & BARO) ? PV2_S_BARO : 0u) | ((fitted & TOF) ? PV2_S_TOF : 0u));
    c.n_motors = 4; c.motors_arm = motors_arm; c.on_event = s_on_event;
    fc_init(&c);
    params_defaults();
    test_frame();
    (void)set(80, seed);                                         /* refused when out of range: the default stays */
    (void)set(10, 1.0f);                                         /* fsAppShort = LAND */
    (void)set(34, 2.0f);                                         /* flightArea: outdoor, some of these drones have no ToF */
    fc_set_ground_info(1, 0, 0);
}

static void sensors(sim_t *s, fc_vert_t *v)
{
    float a = s->a_sum / 4.0f;                                   /* mean of the 4 ms */
    s->a_sum = 0.0f;
    a += 0.05f + 0.4f * gauss();                                 /* a small bias, vibration */
    alt_est_predict(&s->est, a, 0.004f);
    if (s->sat) alt_est_saturated(&s->est, a);
    s->sat = 0u;
    s->a_lp += 0.2f * (a - s->a_lp);
    const float h = s->pl.p[2];
    if ((s->src & BARO) && s->t % 20u == 0u)
        alt_est_baro(&s->est, 101325.0f * powf(1.0f - (h + s->baro_off + 0.15f * gauss()) / 44330.0f, 1.0f / 0.190295f));
    if ((s->src & TOF) && s->t % 32u == 0u) {
        const float r = h - s->floor + 0.0113f + 0.005f * gauss();
        alt_est_tof(&s->est, r, (uint8_t)(r > 0.04f), 1.0f);
    }
    memset(v, 0, sizeof *v);
    v->valid = s->est.valid; v->h = alt_est_h(&s->est); v->vz = alt_est_vz(&s->est);
    v->tof_valid = s->est.tof_valid; v->tof_ground = s->est.tof_ground; v->tof_h = s->est.tof_h;
    v->cos_tilt = 1.0f; v->flow_q = 0xFFu; v->v_cell = VCELL; v->f_g = 1.0f;
    v->a_up = s->a_lp - s->est.x[3];
}

static void step_1ms(sim_t *s)
{
    s->t++;
    if (s->app && s->t % 40u == 0u) app_send(s);
    if (s->t % 4u == 0u) {
        fc_vert_t v; sensors(s, &v);
        fc_service(s->t, 1u, &v);
        { fc_setpoint_t sp; fc_setpoint(&sp); s->est.flying = sp.in_air; }
        fc_event_t e;
        while (fc_take_event(&e)) {
            if (e.code == PV2_E_LANDED) s->n_landed++;
            if (e.code == PV2_E_TAKEOFF_ABORTED) s->n_aborted++;
            if (e.code == PV2_E_DISARMED) { s->n_disarmed++; s->cause = e.arg; s->t_disarm = s->t; }
        }
        fc_setpoint_t sp; fc_setpoint(&sp); s->thrust = sp.thrust;
        ctl_io_feed_cell_voltage(VCELL);
        ctl_io_attitude(0.004f);
    }
    ctl_io_rate(0.001f);
    mixer_out_t o; memset(&o, 0, sizeof o);
    if (s_motors) {
        ctl_cmd_t c; ctl_io_take_cmd(&c);
        const mixer_cfg_t m = { PARAM(P_MOTOR_IDLE), PARAM(P_THR_CURVE), PARAM(P_MOTOR_MAX), NULL };
        const float level[3] = { 0.0f, 0.0f, 0.0f };
        mixer_run(c.collective, level, VCELL, &m, &o);
    }
    const float v0 = s->pl.v[2];
    plant_step(&s->pl, o.duty, 1e-3f);
    if (s->pl.p[2] <= s->floor && s->pl.v[2] <= 0.0f) {              /* the floor */
        if (v0 < -0.05f) { s->contact = 1u; s->t_contact = s->t; s->v_contact = -v0; }
        s->pl.p[2] = s->floor; s->pl.v[2] = 0.0f;
    }
    const float acc = (s->pl.v[2] - v0) * 1e3f;
    if (acc > 147.0f) s->sat = 1u;                               /* the accelerometer range is 16 g, every sample */
    s->a_sum += (acc > 147.0f) ? 147.0f : acc;
    if (s->pl.p[2] > s->h_max) s->h_max = s->pl.p[2];
}
static __attribute__((unused)) void run(sim_t *s, uint32_t ms) { while (ms--) step_1ms(s); }

static void arm(sim_t *s)
{
    const uint8_t m[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
    run(s, 1500);
    cmd(PV2_OP_ARM, m, 2);
    run(s, 100);
}
static __attribute__((unused)) void takeoff(sim_t *s, uint16_t cm) { cmd(PV2_OP_TAKEOFF, &cm, 2); }

/* flight by hand without any height: the test is the pilot, on the true height */
static __attribute__((unused)) void fly_by_hand(sim_t *s, float h, uint32_t ms)
{
    const uint8_t angle = PV2_MODE_ANGLE;
    s->thr = -1000; run(s, 100);
    cmd(PV2_OP_SET_MODE, &angle, 1);
    arm(s);
    float trim = 0.0f;                                           /* a pilot trims a wrong hover out with the stick */
    for (uint32_t k = 0; k < ms; ++k) {
        float vz = 1.2f * (h - s->pl.p[2]); vz = vz > 0.8f ? 0.8f : (vz < -0.8f ? -0.8f : vz);
        const float e = vz - s->pl.v[2];
        trim += 0.4f * e * 1e-3f;
        const float u = 0.4f * e + trim;
        s->thr = (int16_t)(1000.0f * (u > 0.5f ? 0.5f : (u < -0.85f ? -0.85f : u)));
        step_1ms(s);
    }
}

#endif
