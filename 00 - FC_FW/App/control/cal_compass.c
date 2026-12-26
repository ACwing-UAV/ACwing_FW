/**
 * @file  cal_compass.c
 * @brief See cal_compass.h.
 */
#include "cal_compass.h"
#include <math.h>
#include <string.h>

void cc_start(cal_compass_fit_t *f) { memset(f, 0, sizeof *f); }

static void bin(cal_compass_fit_t *f, int ring, float a, float b)
{
    if (sqrtf(a*a + b*b) < 0.3f) return;      /* direction too close to the ring axis */
    int k = (int)((atan2f(b, a) + 3.14159265f) * (12.0f / 6.2831853f));
    if (k < 0) k = 0;
    if (k > 11) k = 11;
    const int i = ring * 12 + k;
    f->cov[i >> 3] |= (uint8_t)(1u << (i & 7));
}

uint8_t cc_count(const uint8_t cov[5])
{
    uint8_t n = 0;
    for (unsigned i = 0; i < CC_SECTORS; ++i) n += (uint8_t)((cov[i >> 3] >> (i & 7u)) & 1u);
    return n;
}

/* Gaussian elimination with partial pivoting, 6x6 */
static int solve6(double A6[6][6], double b6[6], double x[6])
{
    double M[6][7];
    for (int i = 0; i < 6; ++i) { for (int j = 0; j < 6; ++j) M[i][j] = A6[i][j]; M[i][6] = b6[i]; }
    for (int c = 0; c < 6; ++c) {
        int p = c;
        for (int r = c + 1; r < 6; ++r) if (fabs(M[r][c]) > fabs(M[p][c])) p = r;
        if (fabs(M[p][c]) < 1e-12) return -1;
        if (p != c) for (int j = 0; j < 7; ++j) { const double t = M[c][j]; M[c][j] = M[p][j]; M[p][j] = t; }
        for (int r = c + 1; r < 6; ++r) {
            const double f = M[r][c] / M[c][c];
            for (int j = c; j < 7; ++j) M[r][j] -= f * M[c][j];
        }
    }
    for (int i = 5; i >= 0; --i) {
        double s = M[i][6];
        for (int j = i + 1; j < 6; ++j) s -= M[i][j] * x[j];
        x[i] = s / M[i][i];
    }
    return 0;
}

int cc_finish(cal_compass_fit_t *f, cal_compass_t *out)
{
    double p[6];
    if (solve6(f->N, f->b, p) != 0 || p[0] <= 0.0 || p[1] <= 0.0 || p[2] <= 0.0) return -1;
    /* p0 x^2 + p1 y^2 + p2 z^2 + p3 x + p4 y + p5 z = 1
     * -> centre c_i = -p_{3+i} / (2 p_i), radius r_i = sqrt(G / p_i), G = 1 + sum p_i c_i^2 */
    double c[3], r[3], Gs = 1.0;
    for (int i = 0; i < 3; ++i) { c[i] = -p[3 + i] / (2.0 * p[i]); Gs += p[i] * c[i] * c[i]; }
    if (Gs <= 0.0) return -1;
    double rm = 0.0;
    for (int i = 0; i < 3; ++i) { r[i] = sqrt(Gs / p[i]); rm += r[i] / 3.0; }
    for (int i = 0; i < 3; ++i) {
        const double sc = rm / r[i];
        if (r[i] < 15.0 || r[i] > 150.0 || sc < 0.7 || sc > 1.4) return -1;
        out->hi[i] = (float)c[i];
        out->scale[i] = (float)sc;
    }
    /* residual: spread of the corrected field magnitude over the kept samples */
    double s1 = 0.0, s2 = 0.0;
    for (uint16_t k = 0; k < f->nkeep; ++k) {
        double n2 = 0.0;
        for (int i = 0; i < 3; ++i) {
            const double v = out->scale[i] * (f->keep[k][i] - c[i]);
            n2 += v * v;
        }
        const double n = sqrt(n2);
        s1 += n; s2 += n * n;
    }
    const double mean = s1 / f->nkeep, var = s2 / f->nkeep - mean * mean;
    const double rel = (var > 0 ? sqrt(var) : 0.0) / (mean > 1e-6 ? mean : 1.0);
    const double q = 100.0 - 1000.0 * rel;                 /* 1 % spread -> 90 */
    f->qual   = (uint8_t)(q < 0.0 ? 0.0 : (q > 100.0 ? 100.0 : q));
    f->interf = (uint8_t)(rel * 100.0 > 100.0 ? 100.0 : rel * 100.0 + 0.5);
    return 0;
}

uint8_t cc_ready(const cal_compass_fit_t *f)
{
    return (uint8_t)(cc_count(f->cov) == CC_SECTORS && f->n >= CC_MIN_SAMPLES);
}

/* coverage: direction of the field corrected with the calibration in effect */
static void cover(cal_compass_fit_t *f, const float m[3], const cal_compass_t *now)
{
    float u[3], n = 0.0f;
    for (int i = 0; i < 3; ++i) { u[i] = now->scale[i] * (m[i] - now->hi[i]); n += u[i]*u[i]; }
    n = sqrtf(n);
    if (n < 1e-3f) return;
    for (int i = 0; i < 3; ++i) u[i] /= n;
    bin(f, 0, u[0], u[1]);       /* ring 0: rotation about the vertical (spin flat)  */
    bin(f, 1, u[0], u[2]);       /* ring 1: nose up / down                           */
    bin(f, 2, u[1], u[2]);       /* ring 2: roll left / right                        */
}

void cc_add(cal_compass_fit_t *f, const float m[3], const cal_compass_t *now)
{
    cover(f, m, now);
    const double phi[6] = { (double)m[0]*m[0], (double)m[1]*m[1], (double)m[2]*m[2], m[0], m[1], m[2] };
    for (int i = 0; i < 6; ++i) {
        f->b[i] += phi[i];
        for (int j = 0; j < 6; ++j) f->N[i][j] += phi[i] * phi[j];
    }
    f->n++;
    memcpy(f->keep[f->kidx], m, sizeof f->keep[0]);
    f->kidx = (uint16_t)((f->kidx + 1u) % CC_KEEP);
    if (f->nkeep < CC_KEEP) f->nkeep++;
}
