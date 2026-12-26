/**
 * @file  flow_tof.c
 * @brief See flow_tof.h.
 */
#include "flow_tof.h"
#include "app_config.h"
#include "params.h"
#include "ext_sens.h"
#include "proto_v2.h"
#include <string.h>

void ftof_init(flow_tof_t *f)
{
    memset(f, 0, sizeof *f);
    f->flow_q = 0xFFu;
    f->tof_mm = 0xFFFFu;
}

static void take_tof(flow_tof_t *f, alt_est_t *alt, const ext_sample_t *x, uint32_t now, float cos_tilt)
{
    alt_est_tof(alt, (float)x->tof_mm * 1e-3f, (uint8_t)(x->status == 0u), cos_tilt);
    f->tof_mm = (x->status == 0u) ? x->tof_mm : 0xFFFFu;
    f->tof_ms = now;
}

static void flow_quality(flow_tof_t *f, const ext_sample_t *x)
{
    f->flow_ok = (uint8_t)((x->status & 0x01u) != 0u);
    uint32_t q = (uint32_t)x->squal * 100u / 120u;              /* SQUAL ~120 on a good floor */
    if (!f->flow_ok) q = 0u;
    f->flow_q = (uint8_t)(q > 100u ? 100u : q);
}

/* height gate: the PMW3901 works from 80 mm; the ToF gives the height above the floor (no valid ToF = no height =
 * flow not usable) */
static void height_gate(flow_tof_t *f, const alt_est_t *alt)
{
    if (!f->flow_ok || !alt->tof_valid || alt->tof_ground || alt->tof_h < APP_FLOW_MIN_H) f->flow_usable = 0u;
    else if (alt->tof_h >= APP_FLOW_MIN_H + 0.02f) f->flow_usable = f->flow_ok;
}

/* Flow rate without the part of the body rotation, times the height, is the ground speed. Nose down (+y) turns the camera
 * to the back, as a movement backwards would: + omega y; right wing down (+x) turns it to the left: - omega x. Axis
 * signs (APP_FLOW_SIGN_*) follow the frame-C2 mounting, to be confirmed on the first board. */
static void ground_speed(flow_tof_t *f, const alt_est_t *alt, const ext_sample_t *x, const float omega[3])
{
    const float k = FTOF_RAD_PER_COUNT * PARAM(P_FLOW_SCALE) / x->dt_s;
    const float fx = APP_FLOW_SIGN_X * (float)x->dy * k;      /* about body y -> x motion */
    const float fy = APP_FLOW_SIGN_Y * (float)x->dx * k;
    const float h  = alt->tof_h;
    float v[2] = { (fx + omega[1]) * h, (fy - omega[0]) * h };
    for (int i = 0; i < 2; ++i) {
        f->v[i] += 0.3f * (v[i] - f->v[i]);
        f->dist[i] += v[i] * x->dt_s;
    }
}

static void take_flow(flow_tof_t *f, const alt_est_t *alt, const ext_sample_t *x, uint32_t now, const float omega[3])
{
    f->flow_ms = now;
    flow_quality(f, x);
    height_gate(f, alt);
    if (!f->flow_usable) { f->v[0] = f->v[1] = 0.0f; return; }
    if (x->dt_s <= 1e-3f) return;                               /* status only */
    ground_speed(f, alt, x, omega);
}

static void silence(flow_tof_t *f, uint32_t now)
{
    if (f->flow_ms && (now - f->flow_ms) > FTOF_SILENT_MS) {    /* bridge silent */
        f->flow_q = 0u; f->flow_ok = 0u; f->flow_usable = 0u;
        f->v[0] = f->v[1] = 0.0f;
    }
    if (!(ext_sensors() & PV2_S_FLOW)) { f->flow_q = 0xFFu; f->flow_ok = 0u; f->flow_usable = 0u; }
    if (f->tof_ms && (now - f->tof_ms) > FTOF_SILENT_MS) f->tof_mm = 0xFFFFu;
}

void ftof_step(flow_tof_t *f, alt_est_t *alt, uint32_t now, float cos_tilt, const float omega[3])
{
    ext_sample_t x;
    while (ext_take(&x)) {
        if (x.kind == EXT_TOF)       take_tof(f, alt, &x, now, cos_tilt);
        else if (x.kind == EXT_FLOW) take_flow(f, alt, &x, now, omega);
    }
    silence(f, now);
}
