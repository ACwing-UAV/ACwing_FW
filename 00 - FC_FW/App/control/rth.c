/**
 * @file  rth.c
 * @brief Return to home (see rth.h).
 */
#include "rth.h"
#include <math.h>
#include <string.h>

static float dist(const rth_in_t *in)  { return sqrtf(in->home[0] * in->home[0] + in->home[1] * in->home[1]); }
static float speed(const rth_in_t *in) { return fminf(RTH_SPEED, in->v_max); }

static float height_home(const rth_in_t *in)
{
    return fmaxf(in->h, fminf(in->h_home + in->alt, in->h_top - RTH_TOP_M));
}

static void phase(rth_t *r, uint8_t p) { r->phase = p; r->best = INFINITY; r->stuck_s = 0.0f; }
static void land(rth_t *r, uint8_t why) { r->phase = RTH_LAND; r->why = why; r->vel[0] = r->vel[1] = 0.0f; }

void rth_start(rth_t *r, const rth_in_t *in)
{
    memset(r, 0, sizeof *r);
    r->h_go = height_home(in);
    r->h_sp = in->h;
    phase(r, RTH_CLIMB);
    if (in->pos_ok && dist(in) < RTH_NEAR_M) land(r, RTH_HOME);
}

/* m still to go in this phase; the time counts also without a position */
static uint8_t stuck(rth_t *r, float togo, float dt)
{
    if (togo < r->best - RTH_STUCK_M) { r->best = togo; r->stuck_s = 0.0f; }
    else r->stuck_s += dt;
    return (uint8_t)(r->stuck_s > RTH_STUCK_S);
}

static void fly(rth_t *r, const rth_in_t *in, float d)
{
    const float v = fminf(speed(in), RTH_SLOW_K * d);
    for (int k = 0; k < 2; ++k) r->vel[k] = (d > 0.1f) ? in->home[k] / d * v : 0.0f;
}

void rth_step(rth_t *r, const rth_in_t *in)
{
    if (r->phase == RTH_LAND) return;
    if (!in->h_ok) { land(r, RTH_NO_HEIGHT); return; }
    r->vel[0] = r->vel[1] = 0.0f;
    if (!in->pos_ok) {
        if (r->blind_s <= 0.0f) r->h_sp = in->h;             /* hover here until the position is back */
        r->blind_s += in->dt;
        if (r->blind_s > in->wait_s || stuck(r, INFINITY, in->dt)) land(r, RTH_NO_POSITION);
        return;
    }
    r->blind_s = 0.0f;
    const float d = dist(in), low = in->h_home + RTH_FAST_H;
    float togo = d;
    switch (r->phase) {
    case RTH_CLIMB:
        r->h_sp = r->h_go;
        togo = r->h_go - in->h;
        if (togo < 0.5f) { phase(r, RTH_FLY); return; }
        break;
    case RTH_FLY:
        r->h_sp = r->h_go;
        fly(r, in, d);
        if (d < RTH_AT_M && in->speed < RTH_AT_V) { phase(r, RTH_DOWN); return; }
        break;
    default:
        r->h_sp = low;
        fly(r, in, d);
        togo = in->h - low;
        if (togo < 0.5f) { land(r, RTH_HOME); return; }
        break;
    }
    if (r->phase == RTH_FLY && togo > r->best + RTH_AWAY_M) land(r, RTH_AWAY);
    else if (stuck(r, togo, in->dt)) land(r, RTH_STUCK);
}

float rth_eta(const rth_in_t *in, float land_vz)
{
    const float d = dist(in), up = in->h - in->h_home;
    if (d < RTH_NEAR_M) return fmaxf(up, 0.0f) / land_vz;
    const float go = height_home(in), high = go - in->h_home;
    return (go - in->h) / in->vz_up + d / speed(in) + fmaxf(high - RTH_FAST_H, 0.0f) / RTH_FAST_VZ
         + fmaxf(fminf(high, RTH_FAST_H), 0.0f) / land_vz;
}
