/**
 * @file  guided.c
 * @brief Guided mode (see guided.h).
 */
#include "guided.h"
#include "clampf.h"
#include <math.h>
#include <string.h>

#define PI  3.14159265f
#define RAD (PI / 180.0f)

static void to_world(float yaw, const float h[2], float w[2])
{
    const float c = cosf(yaw), s = sinf(yaw);
    w[0] = c * h[0] - s * h[1];
    w[1] = s * h[0] + c * h[1];
}

static float wrap(float a) { return remainderf(a, 2.0f * PI); }

void gd_start(gd_t *g, const gd_in_t *in)
{
    memset(g, 0, sizeof *g);
    g->yaw = g->heading = in->yaw;
}

/* the order in the world, from the last goal; w must not be g->goal */
static void goal_of(const gd_t *g, float fwd, float left, float w[2])
{
    const float h[2] = { fwd, left };
    to_world(g->heading, h, w);
    w[0] += g->goal[0]; w[1] += g->goal[1];
}

float gd_reach(const gd_t *g, float fwd, float left)
{
    float w[2];
    goal_of(g, fwd, left, w);
    return hypotf(w[0] - g->org[0], w[1] - g->org[1]);
}

void gd_order(gd_t *g, float fwd, float left, float turn, float v)
{
    float w[2];
    goal_of(g, fwd, left, w);
    g->togo = g->togo_lag = hypotf(fwd, left);
    g->v_lag = 0.0f;
    for (int k = 0; k < 2; ++k) {
        g->dir[k] = (g->togo > 0.0f) ? (w[k] - g->goal[k]) / g->togo : 0.0f;
        g->goal[k] = w[k];
    }
    g->turn += turn * RAD;
    g->heading = wrap(g->heading + turn * RAD);
    g->v = v;
    g->v_now = 0.0f;
    g->best = INFINITY;
    g->near_ms = g->stuck_ms = 0u;
    g->runs = 1u;
}

/* dead reckoning, then the measured position; when that one jumps, or comes and goes, everything moves with it */
static void where(gd_t *g, const gd_in_t *in)
{
    g->turn -= wrap(in->yaw - g->yaw);
    g->yaw = in->yaw;
    if (in->vel_ok) {
        float w[2];
        to_world(in->yaw, in->vel, w);
        const float dt = (float)in->dt_ms * 1e-3f, a = dt / (GD_REST_S + dt);
        for (int k = 0; k < 2; ++k) { g->p[k] += w[k] * dt; g->rest[k] += a * (w[k] - g->rest[k]); }
    }
    if (in->pos_ok) {
        const uint8_t moved = (uint8_t)(!g->had_pos || in->epoch != g->epoch);
        for (int k = 0; k < 2; ++k) {
            const float d = in->pos[k] - g->p[k];
            if (moved) { g->goal[k] += d; g->org[k] += d; }
            g->p[k] = in->pos[k];
        }
    }
    g->had_pos = in->pos_ok; g->epoch = in->epoch;
}

/* the moving point, one step; returns its acceleration */
static float point(gd_t *g, float v_max, float dt)
{
    const float was = g->v_now;
    if (g->togo <= 0.0f || dt <= 0.0f) { g->v_now = 0.0f; return 0.0f; }
    g->v_now = fminf(fminf(was + GD_ACC * dt, fminf(g->v, v_max)), sqrtf(2.0f * GD_ACC * g->togo));
    g->togo -= g->v_now * dt;
    if (g->togo < 1e-3f) g->togo = 0.0f;
    return clampf((g->v_now - was) / dt, -GD_ACC, GD_ACC);
}

static void lag(gd_t *g, float dt)
{
    const float k = dt / (GD_LAG_S + dt);
    g->togo_lag += k * (g->togo - g->togo_lag);
    g->v_lag += k * (g->v_now - g->v_lag);
}

/* velocity and yaw rate to ask for; returns the distance from the goal */
static float ask(gd_t *g, const gd_in_t *in)
{
    const float a = point(g, in->v_max, (float)in->dt_ms * 1e-3f);
    lag(g, (float)in->dt_ms * 1e-3f);
    const float aw[2] = { g->dir[0] * a, g->dir[1] * a };
    float e[2], w[2];
    for (int k = 0; k < 2; ++k) e[k] = g->goal[k] - g->dir[k] * g->togo_lag - g->p[k];
    const float d = hypotf(e[0], e[1]), c = GD_KP * fminf(1.0f, GD_KP_VMAX / (GD_KP * d + 1e-6f));
    for (int k = 0; k < 2; ++k) w[k] = g->dir[k] * g->v_lag + c * e[k];
    const float n = hypotf(w[0], w[1]), lim = (n > in->v_max) ? in->v_max / n : 1.0f;
    w[0] *= lim; w[1] *= lim;
    to_world(-in->yaw, w, g->vel);
    to_world(-in->yaw, aw, g->acc);
    const float r = fminf(GD_YAW_DPS * RAD, in->yaw_max);
    g->yaw_rate = clampf(GD_KP_YAW * g->turn, -r, r);
    return hypotf(g->goal[0] - g->p[0], g->goal[1] - g->p[1]);
}

static uint8_t progress(gd_t *g, const gd_in_t *in, float d)
{
    const float h = fabsf(in->climb), t = fabsf(g->turn);
    const uint8_t near = (uint8_t)(g->togo_lag < GD_AT_M && d < in->near_m && hypotf(g->rest[0], g->rest[1]) < in->near_v && h < GD_NEAR_H && t < GD_NEAR_DEG * RAD);
    g->near_ms = near ? g->near_ms + in->dt_ms : 0u;
    if (g->near_ms >= GD_NEAR_MS) { g->runs = 0u; return GD_DONE; }
    const float togo = d + h + t;
    if (togo < g->best - 0.05f) { g->best = togo; g->stuck_ms = 0u; }
    else g->stuck_ms += in->dt_ms;
    return (g->stuck_ms > GD_STUCK_MS) ? GD_STUCK : GD_RUNS;
}

uint8_t gd_step(gd_t *g, const gd_in_t *in)
{
    where(g, in);
    if (!in->vel_ok) {
        g->vel[0] = g->vel[1] = g->acc[0] = g->acc[1] = g->yaw_rate = g->v_now = 0.0f;
        g->blind_ms += in->dt_ms;
        return (g->blind_ms > GD_BLIND_MS) ? GD_NO_POSITION : GD_RUNS;
    }
    g->blind_ms = 0u;
    const float d = ask(g, in);
    return g->runs ? progress(g, in, d) : GD_RUNS;
}
