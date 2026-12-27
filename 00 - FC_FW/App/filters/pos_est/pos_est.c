/**
 * @file  pos_est.c
 */
#include "pos_est.h"
#include "declination.h"
#include <math.h>
#include <string.h>

#define DEG2RAD  0.017453292519943295f
#define SIG_A    0.35f       /* m/s^2/sqrt(Hz): acceleration, with the errors of the attitude */
#define SIG_B    0.05f       /* m/s^2/sqrt(s): it turns with the drone, so it is not constant */
#define SIG_B0   0.3f
#define GATE     25.0f       /* 5 sigma on two axes */
#define MIN_HACC 1.0f        /* the error of the GNSS moves slowly: many solutions do not average it out */
#define MIN_SACC 0.15f

enum { PP, PV, PB, VV, VB, BB };

void pe_init(pos_est_t *e) { memset(e, 0, sizeof *e); }

float pe_sigma(const pos_est_t *e) { return sqrtf(e->P[PP] > 0.0f ? e->P[PP] : 0.0f); }

void pe_to_true(const pos_est_t *e, const float m[2], float t[2])
{
    const float c = cosf(e->decl), s = sinf(e->decl);
    const float n = c * m[0] + s * m[1], w = -s * m[0] + c * m[1];
    t[0] = n; t[1] = w;
}

/* ================================================================ predict */
static void remember(pos_est_t *e, float dt)
{
    e->h_s += dt;
    if (e->h_s < PE_HIST_S) return;
    e->h_s -= PE_HIST_S;
    e->head = (uint8_t)((e->head + 1u) % PE_HIST);
    memcpy(e->h[e->head].p, e->p, sizeof e->p);
    memcpy(e->h[e->head].v, e->v, sizeof e->v);
    memcpy(e->h[e->head].u, e->u, sizeof e->u);
}

/* P = F P F' + Q, F = [1 dt 0; 0 1 -dt; 0 0 1] (the term dt^2 / 2 of b on p is left out: dt is 4 ms) */
static void grow(float *P, float dt)
{
    P[PP] += dt * (2.0f * P[PV] + dt * P[VV]);
    P[PV] += dt * (P[VV] - P[PB] - dt * P[VB]);
    P[PB] += dt * P[VB];
    P[VV] += dt * (-2.0f * P[VB] + dt * P[BB]) + SIG_A * SIG_A * dt;
    P[VB] -= dt * P[BB];
    P[BB] += SIG_B * SIG_B * dt;
}

void pe_predict(pos_est_t *e, const float am[2], float dt)
{
    if (!e->running) return;
    float a[2];
    pe_to_true(e, am, a);
    for (int k = 0; k < 2; ++k) {
        const float ak = a[k] - e->b[k];
        e->p[k] += dt * (e->v[k] + 0.5f * dt * ak);
        e->v[k] += dt * ak;
        e->u[k] += dt * a[k];
    }
    grow(e->P, dt);
    remember(e, dt);
    e->since_s += dt;
    if (e->since_s > PE_LOST_S) e->ok = 0u;
}

/* ================================================================ correct */
/* state k (0 p, 1 v) measured with the error d on the two axes and the variance r; 0 = refused */
static uint8_t correct(pos_est_t *e, int k, const float d[2], float r)
{
    float *const P = e->P;
    const float H[3] = { k ? P[PV] : P[PP], k ? P[VV] : P[PV], k ? P[VB] : P[PB] };     /* P H' */
    const float s = H[k] + r;
    if ((d[0] * d[0] + d[1] * d[1]) / s > GATE) return 0u;
    const float K[3] = { H[0] / s, H[1] / s, H[2] / s };
    for (int a = 0; a < 2; ++a) {
        const float dp = K[0] * d[a], dv = K[1] * d[a];
        e->p[a] += dp; e->v[a] += dv; e->b[a] += K[2] * d[a];
        for (unsigned i = 0; i < PE_HIST; ++i) { e->h[i].p[a] += dp; e->h[i].v[a] += dv; }
    }
    P[PP] -= K[0] * H[0]; P[PV] -= K[0] * H[1]; P[PB] -= K[0] * H[2];
    P[VV] -= K[1] * H[1]; P[VB] -= K[1] * H[2]; P[BB] -= K[2] * H[2];
    return 1u;
}

/* index of the history `late` seconds ago */
static unsigned then(const pos_est_t *e, float late)
{
    int n = (int)((late - e->h_s) / PE_HIST_S + 0.5f);
    n = n < 0 ? 0 : (n > (int)PE_HIST - 1 ? (int)PE_HIST - 1 : n);
    return (e->head + PE_HIST - (unsigned)n) % PE_HIST;
}

/* ================================================================ solutions */
static void new_origin(pos_est_t *e, const gnss_pvt_t *s)
{
    const float lat = (float)s->lat_e7 * 1e-7f;
    const float sl = sinf(lat * DEG2RAD), w2 = 1.0f - 0.00669438f * sl * sl, w = sqrtf(w2);     /* WGS84 */
    e->lat0 = s->lat_e7; e->lon0 = s->lon_e7;
    e->m_lat = 1e-7f * DEG2RAD * 6378137.0f * 0.99330562f / (w2 * w);
    e->m_lon = 1e-7f * DEG2RAD * 6378137.0f * cosf(lat * DEG2RAD) / w;
    e->decl = declination(lat, (float)s->lon_e7 * 1e-7f);
    e->has_origin = 1u;
}

/* 1e-7 deg from b to a, the short way round; 360 deg do not fit in 32 bits */
#define HALF_TURN 1800000000
static int32_t lon_diff(int32_t a, int32_t b)
{
    if (a > 0 && b < a - HALF_TURN) return (a - HALF_TURN) - (b + HALF_TURN);
    if (a < 0 && b > a + HALF_TURN) return (a + HALF_TURN) - (b - HALF_TURN);
    return a - b;
}

static void place(const pos_est_t *e, const gnss_pvt_t *s, float z[2])
{
    z[0] = (float)(s->lat_e7 - e->lat0) * e->m_lat;
    z[1] = -(float)lon_diff(s->lon_e7, e->lon0) * e->m_lon;
}

static void start(pos_est_t *e, const float z[2], const float v[2], float hacc, float sacc)
{
    memcpy(e->p, z, sizeof e->p);
    memcpy(e->v, v, sizeof e->v);
    e->b[0] = e->b[1] = 0.0f;
    memset(e->P, 0, sizeof e->P);
    e->P[PP] = hacc * hacc; e->P[VV] = sacc * sacc; e->P[BB] = SIG_B0 * SIG_B0;
    for (unsigned i = 0; i < PE_HIST; ++i) {
        memcpy(e->h[i].p, z, sizeof e->p); memcpy(e->h[i].v, v, sizeof e->v);
    }
    e->running = 1u; e->bad_s = 0.0f; e->epoch++;
}

/* accuracy within the limits, with hysteresis */
static uint8_t accurate(const pos_est_t *e, const gnss_pvt_t *s)
{
    if (!gnss_pvt_usable(s) || s->h_acc_mm == GNSS_ACC_UNKNOWN || s->s_acc_mms == GNSS_ACC_UNKNOWN) return 0u;
    const float h = 1e-3f * (float)s->h_acc_mm, v = 1e-3f * (float)s->s_acc_mms;
    return (uint8_t)(e->good ? (h <= PE_HACC_OUT && v <= PE_SACC_OUT) : (h <= PE_HACC_IN && v <= PE_SACC_IN));
}

void pe_gnss(pos_est_t *e, const gnss_pvt_t *s, float age_s, uint8_t keep_origin)
{
    e->good = accurate(e, s);
    if (!e->good) { e->n_good = 0u; return; }        /* `ok` ends by itself after PE_LOST_S */
    if (!e->has_origin) new_origin(e, s);
    place(e, s, e->z);
    if (!keep_origin && e->z[0] * e->z[0] + e->z[1] * e->z[1] > PE_FAR_M * PE_FAR_M) {
        new_origin(e, s); place(e, s, e->z); e->running = 0u;
    }
    e->zv[0] = 1e-3f * (float)s->vel_ned_mms[0]; e->zv[1] = -1e-3f * (float)s->vel_ned_mms[1];
    const float hacc = fmaxf(1e-3f * (float)s->h_acc_mm, MIN_HACC), sacc = fmaxf(1e-3f * (float)s->s_acc_mms, MIN_SACC);

    /* after a long silence the old estimate is worth nothing */
    if (!e->running || e->since_s > 10.0f) start(e, e->z, e->zv, hacc, sacc);
    const unsigned i = then(e, PE_GNSS_LATE_S + age_s);
    memcpy(e->zu, e->h[i].u, sizeof e->zu);
    const float dp[2] = { e->z[0] - e->h[i].p[0], e->z[1] - e->h[i].p[1] };
    const uint8_t fits = correct(e, 0, dp, hacc * hacc);
    const float dv[2] = { e->zv[0] - e->h[i].v[0], e->zv[1] - e->h[i].v[1] };
    if (fits && correct(e, 1, dv, sacc * sacc)) e->bad_s = 0.0f;
    else {
        if (e->refused < 0xFFFFu) e->refused++;
        e->bad_s += 0.2f;                            /* one solution */
        if (e->bad_s < PE_JUMP_S - 0.01f) return;
        start(e, e->z, e->zv, hacc, sacc);
    }
    e->since_s = 0.0f;
    if (e->n_good < 255u) e->n_good++;
    if (e->n_good >= PE_FIRST) e->ok = 1u;
}

void pe_flow(pos_est_t *e, const float v[2])
{
    if (!e->running) return;
    const float d[2] = { v[0] - e->v[0], v[1] - e->v[1] };
    const float s = 0.25f + 0.1f * sqrtf(v[0] * v[0] + v[1] * v[1]);      /* its scale is known within some 10 % */
    (void)correct(e, 1, d, s * s);
}
