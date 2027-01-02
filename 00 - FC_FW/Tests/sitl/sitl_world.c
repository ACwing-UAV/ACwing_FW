/**
 * @file  sitl_world.c
 * @brief The simulated Mech B1: the rigid body of plant6.h, with the thrust curve of its motors, wind, a floor and a battery.
 */
#include "sitl.h"
#include "battery.h"
#include <math.h>
#include <string.h>

#define CURVE       0.35f            /* thrust curve, as thrCurve of the Mech B1 in frame.c (maker's table) */
#define DRAG        0.3f             /* 1/s, as in plant6.h */
#define CELLS       4.0f
#define CAPACITY_AH 0.55f
#define R_CELL      0.012f           /* ohm, ASSUMED */
#define AMPS_BOARDS 0.4f             /* ASSUMED */
#define AMPS_HOVER  0.9f             /* of one motor at 0.6 N, ASSUMED; grows with thrust^1.5 */
#define TIPPED_DEG  45.0f            /* beyond it a contact does not put the drone back on its feet */

sitl_world_t  g_world;
sitl_faults_t g_faults;

void sw_init(void)
{
    memset(&g_world, 0, sizeof g_world);
    memset(&g_faults, 0, sizeof g_faults);
    for (unsigned i = 0; i < SITL_MOTORS; ++i) g_faults.thrust[i] = 1.0f;
    g_faults.cell_v = 4.1f;
    g_faults.tof = g_faults.flow = g_faults.compass = 1u;
    plant_init_b1(&g_world.p, PLANT_B1_MASS, g_faults.cell_v);
    g_world.ground = 1u;
    g_world.f_b[2] = 1.0f;
    g_world.vcell = g_faults.cell_v;
}

void sw_to_body(const float w[3], float b[3])
{
    const float *q = g_world.p.q, inv[4] = { q[0], -q[1], -q[2], -q[3] };
    rot(inv, w, b);
}

float sw_tilt_deg(void)
{
    const float *q = g_world.p.q, c = 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]);
    return acosf(fminf(1.0f, fmaxf(-1.0f, c))) * 57.29578f;
}

/* plant_step() has a quadratic thrust: the duty that gives there the thrust of the real curve here */
static float equivalent_duty(float duty, float healthy)
{
    const float u = duty * g_world.p.vcell / 4.2f;
    const float thrust = healthy * (CURVE * u * u + (1.0f - CURVE) * u);
    return sqrtf(fmaxf(thrust, 0.0f)) * 4.2f / g_world.p.vcell;
}

static void battery(float dt)
{
    float amps = AMPS_BOARDS;
    for (unsigned i = 0; i < SITL_MOTORS; ++i) amps += AMPS_HOVER * powf(fmaxf(g_world.p.T[i], 0.0f) / 0.6f, 1.5f);
    g_world.amps = amps;
    /* slope of the discharge curve of the firmware between 3.5 and 4.1 V */
    g_faults.cell_v -= amps * dt / 3600.0f / CAPACITY_AH * 0.6f;
    g_world.vcell = fmaxf(g_faults.cell_v - amps * R_CELL, 2.8f);
    g_world.p.vcell = g_world.vcell;
}

/* no sliding and no bounce. Upright it stands level with its heading; tipped over it stays as it fell */
static void floor_contact(void)
{
    plant_t *p = &g_world.p;
    g_world.hit = fmaxf(g_world.hit, -p->v[2]);
    p->p[2] = 0.0f;
    memset(p->v, 0, sizeof p->v);
    memset(p->w, 0, sizeof p->w);
    if (sw_tilt_deg() > TIPPED_DEG) return;
    const float *q = p->q, yaw = atan2f(2.0f * (q[0]*q[3] + q[1]*q[2]), 1.0f - 2.0f * (q[2]*q[2] + q[3]*q[3]));
    p->q[0] = cosf(0.5f * yaw); p->q[1] = p->q[2] = 0.0f; p->q[3] = sinf(0.5f * yaw);
}

void sw_step(const float duty[SITL_MOTORS], float dt)
{
    plant_t *p = &g_world.p;
    float d[SITL_MOTORS];
    for (unsigned i = 0; i < SITL_MOTORS; ++i) d[i] = equivalent_duty(duty[i], g_faults.thrust[i]);
    const float v0[3] = { p->v[0], p->v[1], p->v[2] };
    plant_step(p, d, dt);
    for (int i = 0; i < 2; ++i) p->v[i] += DRAG * g_faults.wind[i] * dt;
    g_world.ground = (uint8_t)(p->p[2] <= 0.0f && p->v[2] <= 0.0f);
    float f[3] = { 0.0f, 0.0f, 1.0f };
    if (g_world.ground) floor_contact();
    else for (int i = 0; i < 3; ++i) f[i] = (p->v[i] - v0[i]) / dt / G0 + (i == 2 ? 1.0f : 0.0f);
    sw_to_body(f, g_world.f_b);
    battery(dt);
}
