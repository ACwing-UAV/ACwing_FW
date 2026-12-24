/**
 * @file  alt_ctrl.c
 */
#include "alt_ctrl.h"

static float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

void alt_ctrl_init(alt_ctrl_t *c, float hover)
{
    c->hover = hover;
    c->kp_h = 1.2f;
    c->thr_max = AC_THR_MAX;                   /* normalised thrust (ADR 0010 §4); the mixer duty is the real limit */
    c->integ = 0.0f;
}

void alt_ctrl_reset(alt_ctrl_t *c, float integ) { c->integ = clampf(integ, -AC_I_LIM_K * c->hover, AC_I_LIM_K * c->hover); }

float alt_ctrl_thr_min(const alt_ctrl_t *c) { return AC_THR_MIN_K * c->hover; }

float alt_ctrl_vz_sp(const alt_ctrl_t *c, float h_sp, float h, float up, float dn)
{
    return clampf(c->kp_h * (h_sp - h), -dn, up);
}

float alt_ctrl_step(alt_ctrl_t *c, float vz_sp, float vz, float ct, float dt)
{
    const float e = vz_sp - vz;
    const float thr_min = alt_ctrl_thr_min(c), i_lim = AC_I_LIM_K * c->hover;
    const float raw = c->hover * (1.0f + AC_KP_V_K * e) + c->integ;
    const float lim = clampf(raw / (ct > 0.5f ? ct : 0.5f), thr_min, c->thr_max);
    /* the hover term is the live estimate: the integrator covers only the model error. Anti-windup: integrate only
     * when not saturated in the error direction */
    if (!((lim >= c->thr_max && e > 0.0f) || (lim <= thr_min && e < 0.0f)))
        c->integ = clampf(c->integ + AC_KI_V_K * c->hover * e * dt, -i_lim, i_lim);
    return lim;
}
