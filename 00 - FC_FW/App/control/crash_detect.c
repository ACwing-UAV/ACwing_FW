/**
 * @file  crash_detect.c
 * @brief Crash and grab detection (see crash_detect.h).
 */
#include "crash_detect.h"
#include "floor_near.h"
#include <math.h>
#include <string.h>

#define RAD2DEG 57.29578f

/* the body z axis asked for, seen in body axes: (0, 0, 1) when the drone is where it should be. The heading is free,
 * as in the tilt loop (att_ctrl.c) */
static void wanted_z_body(const cd_in_t *in, float z[3])
{
    const float w = in->q[0], x = in->q[1], y = in->q[2], k = in->q[3];
    const float psi = atan2f(2.0f * (w * k + x * y), 1.0f - 2.0f * (y * y + k * k));
    const float cy = cosf(psi), sy = sinf(psi), cr = cosf(in->roll), sr = sinf(in->roll);
    const float cp = cosf(in->pitch), sp = sinf(in->pitch);
    const float d[3] = { cy * sp * cr + sy * sr, sy * sp * cr - cy * sr, cp * cr };
    z[0] = (1.0f - 2.0f * (y * y + k * k)) * d[0] + 2.0f * (x * y + w * k) * d[1] + 2.0f * (x * k - w * y) * d[2];
    z[1] = 2.0f * (x * y - w * k) * d[0] + (1.0f - 2.0f * (x * x + k * k)) * d[1] + 2.0f * (y * k + w * x) * d[2];
    z[2] = 2.0f * (x * k + w * y) * d[0] + 2.0f * (y * k - w * x) * d[1] + (1.0f - 2.0f * (x * x + y * y)) * d[2];
}

static float tilt_deg(const float q[4])
{
    const float c = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    return acosf(c > 1.0f ? 1.0f : (c < -1.0f ? -1.0f : c)) * RAD2DEG;
}

/* torque and rate that turn the drone towards the wanted attitude; returns how far it is, deg */
static float towards(const cd_t *c, const cd_in_t *in, float *torque, float *rate)
{
    float z[3];
    wanted_z_body(in, z);
    const float s = sqrtf(z[0] * z[0] + z[1] * z[1]);
    const float ax = s > 1e-4f ? -z[1] / s : 0.0f, ay = s > 1e-4f ? z[0] / s : 0.0f;
    *torque = ax * c->torque_lp[0] + ay * c->torque_lp[1];
    *rate = ax * in->w[0] + ay * in->w[1];
    return atan2f(s, z[2]) * RAD2DEG;
}

static uint8_t held(uint32_t *t, uint8_t cond, uint32_t dt, uint32_t limit)
{
    *t = cond ? *t + dt : 0u;
    return (uint8_t)(*t >= limit);
}

/* the motors can still turn the drone: the collective leaves room below the most they give now */
static uint8_t torque_room(const cd_in_t *in)
{
    return (uint8_t)(in->thrust > CD_MIN_THR_K * in->hover && in->thrust + CD_TORQUE < in->top);
}

/* on its feet and pushing to leave the floor, with a torque that turns nothing: a propeller does not turn */
static uint8_t stuck_on_floor(const cd_t *c, const cd_in_t *in)
{
    return (uint8_t)(c->been_up && in->floor == FN_CONTACT && in->thrust > CD_FLOOR_THR_K * in->hover &&
                     sqrtf(c->torque_lp[0] * c->torque_lp[0] + c->torque_lp[1] * c->torque_lp[1]) > CD_TORQUE);
}

/* near the floor, after it has been up: the three conditions together, whichever holds now. A drone that bounces with a
 * propeller blocked goes from one to the other, and none of them lasts. A break counts back, it does not start again */
static uint8_t tumbling(cd_t *c, const cd_in_t *in, uint8_t any, uint32_t dt)
{
    if (in->floor == FN_FAR || !c->been_up) { c->near_ms = 0u; return 0u; }
    c->near_ms = any ? c->near_ms + dt : (c->near_ms > dt ? c->near_ms - dt : 0u);
    return (uint8_t)(c->near_ms >= CD_INDOOR_MS);
}

void cd_reset(cd_t *c) { memset(c, 0, sizeof *c); }

uint8_t cd_step(cd_t *c, const cd_in_t *in, uint32_t dt)
{
    const float a = (float)dt * 1e-3f / (CD_TORQUE_TAU + (float)dt * 1e-3f);
    for (int i = 0; i < 2; ++i) c->torque_lp[i] += a * (in->torque[i] - c->torque_lp[i]);
    c->tilt_deg = tilt_deg(in->q);
    c->yaw_rate = fabsf(in->w[2]);
    float push, rate;
    c->err_deg = towards(c, in, &push, &rate);
    if (!in->flying) c->been_up = 0u;
    else if (in->floor != FN_CONTACT) c->been_up = 1u;
    if (in->exempt) { c->tilt_ms = c->blocked_ms = c->spin_ms = c->near_ms = 0u; return CD_NONE; }
    const uint8_t quick = (uint8_t)(in->indoor || in->floor != FN_FAR);
    const uint32_t limit = quick ? CD_INDOOR_MS : CD_OUTDOOR_MS;
    const uint8_t blocked = (uint8_t)(in->flying && ((torque_room(in) && c->err_deg > CD_ERR_DEG && push > CD_TORQUE &&
                                                      rate < CD_STILL_RATE) || stuck_on_floor(c, in)));
    const uint8_t spins = (uint8_t)(c->yaw_rate > CD_SPIN_RATE && !in->turns), over = (uint8_t)(c->tilt_deg > CD_TILT_DEG);
    const uint8_t b = held(&c->blocked_ms, blocked, dt, limit);
    const uint8_t s = held(&c->spin_ms, spins, dt, limit);
    const uint8_t t = held(&c->tilt_ms, over, dt, quick ? CD_TILT_MS : CD_OUTDOOR_MS);
    if (tumbling(c, in, (uint8_t)(blocked || spins || over), dt)) return over ? CD_TILT : (blocked ? CD_BLOCKED : CD_SPIN);
    return t ? CD_TILT : (b ? CD_BLOCKED : (s ? CD_SPIN : CD_NONE));
}

uint8_t cd_value(const cd_t *c, uint8_t rule)
{
    const float t = sqrtf(c->torque_lp[0] * c->torque_lp[0] + c->torque_lp[1] * c->torque_lp[1]);
    const float v = rule == CD_TILT ? c->tilt_deg : (rule == CD_SPIN ? c->yaw_rate : 100.0f * t);
    return (uint8_t)(v > 254.5f ? 255.0f : v + 0.5f);
}
