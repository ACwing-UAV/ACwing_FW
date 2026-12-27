/**
 * @file  imu_spare.c
 * @brief See imu_spare.h.
 */
#include "imu_spare.h"
#include "proto_v2.h"
#include <math.h>
#include <string.h>

static float size(const float v[3]) { return sqrtf(v[0]*v[0] + v[1]*v[1] + v[2]*v[2]); }

void isp_init(isp_t *s, uint8_t have, uint8_t up, uint32_t now_ms)
{
    memset(s, 0, sizeof *s);
    s->have = have;
    s->up = (uint8_t)(have && up);
    s->window_ms = s->src[0].ms = s->src[1].ms = now_ms;
    if (!s->up) s->src[1].ms -= ISP_DOWN_MS;
}

static void new_window(isp_t *s, uint32_t now_ms)
{
    for (int i = 0; i < 2; ++i) {
        memset(s->src[i].sum, 0, sizeof s->src[i].sum);
        s->src[i].n[0] = s->src[i].n[1] = 0u;
    }
    s->window_ms = now_ms;
}

void isp_forget(isp_t *s)
{
    s->learnt = 0u;
    new_window(s, s->window_ms);
}

void isp_sample(isp_t *s, uint8_t src, uint8_t kind, const float v[3], uint32_t now_ms)
{
    isp_src_t *const p = &s->src[src];
    if (memcmp(p->last[kind], v, sizeof p->last[kind]) != 0) p->same[kind] = 0u;
    else if (p->same[kind] < 0xFFFFu) p->same[kind]++;
    memcpy(p->last[kind], v, sizeof p->last[kind]);
    for (int i = 0; i < 3; ++i) p->sum[kind][i] += v[i];
    p->n[kind]++;
    if (kind == 0u) p->ms = now_ms;
}

static uint8_t frozen(const isp_src_t *p) { return (uint8_t)(p->same[0] >= ISP_FROZEN && p->same[1] >= ISP_FROZEN); }

void isp_correct(const isp_t *s, uint8_t kind, float v[3])
{
    for (int i = 0; i < 3; ++i) v[i] += s->add[kind][i];
}

/* ------------------------------------------------------------ comparison */
/* mean of the window; 0 = too few samples */
static uint8_t mean(const isp_src_t *p, uint8_t kind, float m[3])
{
    if (p->n[kind] < ISP_WINDOW_MS / 4u) return 0u;
    for (int i = 0; i < 3; ++i) m[i] = p->sum[kind][i] / (float)p->n[kind];
    return 1u;
}

static void learn(isp_t *s, float d[2][3])
{
    if (s->learnt < ISP_LEARN) s->learnt++;
    for (int k = 0; k < 2; ++k) for (int i = 0; i < 3; ++i) s->add[k][i] += (d[k][i] - s->add[k][i]) / (float)s->learnt;
}

/* one window; returns the news */
static uint8_t compare(isp_t *s, uint8_t armed)
{
    float a[2][3], b[2][3], d[2][3];
    for (uint8_t k = 0; k < 2u; ++k) if (!mean(&s->src[0], k, a[k]) || !mean(&s->src[1], k, b[k])) return 0u;
    if (fminf(size(a[0]), size(b[0])) > ISP_FAST_RADS) return 0u;
    for (int k = 0; k < 2; ++k) for (int i = 0; i < 3; ++i) d[k][i] = a[k][i] - b[k][i];
    const uint8_t bad = (uint8_t)!(!frozen(&s->src[0]) && !frozen(&s->src[1]) &&
                                   size(d[0]) < ISP_GYRO_RADS * (armed ? ISP_AIR_GYRO : 1.0f) &&
                                   size(d[1]) < (armed ? ISP_ACC_AIR_G : ISP_ACC_G));     /* also when it is not a number */
    if (!bad && !s->differ) learn(s, d);
    s->run = (uint8_t)(bad != s->differ ? s->run + 1u : 0u);
    if (s->run < ISP_WINDOWS) return 0u;
    s->run = 0u;
    s->differ = bad;
    return bad ? PV2_IMU2_DIFFER : PV2_IMU2_GOOD;
}

/* ------------------------------------------------------------ */
static uint8_t spare_news(isp_t *s, uint32_t now_ms)
{
    const uint8_t up = (uint8_t)(s->src[1].n[0] != 0u || (uint32_t)(now_ms - s->src[1].ms) < ISP_DOWN_MS);
    if (up == s->up) return 0u;
    s->up = up;
    isp_forget(s);
    return up ? PV2_IMU2_GOOD : PV2_IMU2_STOPPED;
}

uint8_t isp_step(isp_t *s, uint32_t now_ms, uint8_t armed)
{
    if (!s->have || s->flying) return 0u;
    const uint8_t news = spare_news(s, now_ms);
    if (news || (uint32_t)(now_ms - s->window_ms) < ISP_WINDOW_MS) return news;
    const uint8_t r = compare(s, armed);
    new_window(s, now_ms);
    return r;
}

uint8_t isp_wanted(const isp_t *s, uint32_t now_ms, uint8_t armed)
{
    if (!s->have || !armed || s->flying || s->used || frozen(&s->src[1])) return 0u;
    return (uint8_t)((uint32_t)(now_ms - s->src[0].ms) >= ISP_SILENT_MS || frozen(&s->src[0]));
}

void isp_take(isp_t *s)  { s->flying = s->used = 1u; }
void isp_leave(isp_t *s) { s->flying = 0u; }

uint8_t isp_note(const isp_t *s)
{
    if (!s->have) return 0u;
    if (s->used) return ISP_NOTE_USED;
    if (!s->up) return ISP_NOTE_NO_SPARE;
    return s->differ ? ISP_NOTE_DIFFER : 0u;
}
