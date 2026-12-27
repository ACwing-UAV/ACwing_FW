/**
 * @file  log_nav.c
 */
#include "log_nav.h"
#include "log_format.h"
#include "log_queue.h"
#include <math.h>

static int16_t  i16(float v) { return (int16_t)lrintf(fminf(fmaxf(v, -32768.0f), 32767.0f)); }
static uint16_t u16(float v) { return (uint16_t)lrintf(fminf(fmaxf(v, 0.0f), 65535.0f)); }
static int32_t  i32(float v) { return (int32_t)lrintf(fminf(fmaxf(v, -2.0e9f), 2.0e9f)); }
#define CDEG 5729.578f

void logf_nav(uint32_t t, const gnss_pos_t *g, const fc_vert_t *v)
{
    const pos_est_t *const e = &g->e;
    if (!log_q_active() || !e->running) return;
    log_nav_t r;
    r.t_ms = t;
    r.lat0_e7 = e->lat0; r.lon0_e7 = e->lon0;
    for (int k = 0; k < 2; ++k) {
        r.p_cm[k] = i32(e->p[k] * 100.0f); r.v_cms[k]  = i16(e->v[k] * 100.0f);
        r.z_cm[k] = i32(e->z[k] * 100.0f); r.zv_cms[k] = i16(e->zv[k] * 100.0f);
    }
    r.sd_cm = u16(v->pos_sd * 100.0f);
    r.decl_cdeg = i16(e->decl * CDEG);
    r.heading_cdeg = i16(hw_error(&g->w) * CDEG);
    r.refused = e->refused;
    r.flags = (uint8_t)((v->gnss_ok ? 1u : 0u) | (g->heading_ok ? 2u : 0u) | (g->w.bad ? 4u : 0u) | (e->good ? 8u : 0u));
    (void)log_q_put(LOG_SRC_IMU, LR_NAV, &r, sizeof r);
}
