/**
 * @file  gnss_pos.c
 */
#include "gnss_pos.h"
#include <math.h>
#include <string.h>

#define FLOW_MS 100u             /* the flow is filtered: more often would count the same movement twice */

void gp_init(gnss_pos_t *g) { memset(g, 0, sizeof *g); pe_init(&g->e); hw_reset(&g->w); }

void gp_heading_restart(gnss_pos_t *g) { hw_reset(&g->w); }

void gp_predict(gnss_pos_t *g, const float a[2], float dt) { pe_predict(&g->e, a, dt); }

static void solution(gnss_pos_t *g, uint8_t armed, uint32_t now)
{
    ext_gnss_t s;
    if (!ext_gnss_read(&s) || s.count == g->count) return;
    g->count = s.count;
    const int32_t age = (int32_t)(now - s.t_ms);
    if (age > (int32_t)EXT_GNSS_SILENT_MS) return;
    const uint8_t epoch = g->e.epoch;
    pe_gnss(&g->e, &s.pvt, age > 0 ? 1e-3f * (float)age : 0.0f, armed);
    if (!g->e.good) return;
    if (g->e.epoch != epoch) { const uint8_t bad = g->w.bad; hw_reset(&g->w); g->w.bad = bad; }   /* a jump is no motion */
    else (void)hw_step(&g->w, g->e.zv, g->e.zu);
}

/* velocity between the heading frame (x forward, y left) and the true north and west; yaw from the true north */
static void to_world(const float h[2], float yaw, float w[2])
{
    const float c = cosf(yaw), s = sinf(yaw);
    w[0] = c * h[0] - s * h[1]; w[1] = s * h[0] + c * h[1];
}

static void flow(gnss_pos_t *g, const fc_vert_t *v, float yaw, uint32_t now)
{
    if (!v->flow_usable || (uint32_t)(now - g->flow_ms) < FLOW_MS) return;
    g->flow_ms = now;
    float w[2];
    to_world(v->vel_b, yaw, w);
    pe_flow(&g->e, w);
}

void gp_service(gnss_pos_t *g, fc_vert_t *v, uint8_t armed, uint8_t heading_ok, uint32_t now)
{
    if (!armed) {
        g->heading_ok = heading_ok;
        if (g->w.bad) hw_reset(&g->w);
    }
    solution(g, armed, now);
    v->decl = g->e.decl;
    const float yaw = v->yaw - g->e.decl;
    flow(g, v, yaw, now);
    v->heading_bad = g->w.bad;
    v->gnss_ok = (uint8_t)(g->e.ok && g->heading_ok && !g->w.bad);
    v->pos_epoch = g->e.epoch;
    v->pos[0] = g->e.p[0]; v->pos[1] = g->e.p[1];
    v->pos_sd = g->e.running ? pe_sigma(&g->e) : 0.0f;
    to_world(g->e.v, -yaw, v->vel_h);
}
