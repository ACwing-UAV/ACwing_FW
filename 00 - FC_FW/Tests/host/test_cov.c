/*
 * Covariance algebra of the attitude IEKF in 3x3 blocks (iekf_cov.c) against the full 6x6 matrices.
 *
 *   1. one step from random covariances, rotations, directions and gains: propagation, innovation and Joseph update give
 *      the same result as F P F' + Q, H P H' and (I-KH) P (I-KH)' + r K K' in double precision;
 *   2. ten minutes of filter (960 Hz, two directions): the blocks stay as close to the double precision result as the
 *      full matrices in single precision, which the firmware used before, and P stays symmetric and positive.
 *
 * so3.c, not under test, gives the rotations.
 */
#include "iekf_cov.h"
#include "so3.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint64_t s_rng = 88172645463325252ull;
static double u(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17; return (double)(s_rng >> 11) * (2.0 / 9007199254740992.0) - 1.0; }

/* ---- full matrices, in the two precisions ---- */
#define FULL(T, X) \
static void mul_##X(const T *A, int n, int m, const T *B, int p, T *C) \
{ \
    for (int r = 0; r < n; ++r) for (int c = 0; c < p; ++c) { T s = 0; for (int k = 0; k < m; ++k) s += A[r*m + k] * B[k*p + c]; C[r*p + c] = s; } \
} \
static void tr_##X(const T *A, int n, int m, T *B) { for (int r = 0; r < n; ++r) for (int c = 0; c < m; ++c) B[c*n + r] = A[r*m + c]; } \
static void sym_##X(T *P) { for (int r = 0; r < 6; ++r) for (int c = r + 1; c < 6; ++c) P[r*6 + c] = P[c*6 + r] = (P[r*6 + c] + P[c*6 + r]) / 2; } \
static void prop_##X(T *P, const float *E, float h, float qa, float qb, int bias) \
{ \
    T F[36] = { 0 }, Ft[36], A[36]; \
    for (int i = 0; i < 6; ++i) F[i*7] = 1; \
    for (int r = 0; r < 3; ++r) { for (int c = 0; c < 3; ++c) F[r*6 + c] = (T)E[c*3 + r]; if (bias) F[r*6 + 3 + r] = -(T)h; } \
    mul_##X(F, 6, 6, P, 6, A); tr_##X(F, 6, 6, Ft); mul_##X(A, 6, 6, Ft, 6, P); \
    for (int i = 0; i < 3; ++i) { P[i*7] += (T)qa; if (bias) P[(i + 3)*7] += (T)qb; } \
    sym_##X(P); \
} \
static void innov_##X(const T *P, const float *y, T *M, T *S) \
{ \
    const T H[18] = { 0, -(T)y[2], (T)y[1], 0, 0, 0,  (T)y[2], 0, -(T)y[0], 0, 0, 0,  -(T)y[1], (T)y[0], 0, 0, 0, 0 }; \
    T Ht[18]; \
    tr_##X(H, 3, 6, Ht); mul_##X(P, 6, 6, Ht, 3, M); mul_##X(H, 3, 6, M, 3, S); \
} \
static void joseph_##X(T *P, const T *K, const float *y, float re) \
{ \
    const T H[18] = { 0, -(T)y[2], (T)y[1], 0, 0, 0,  (T)y[2], 0, -(T)y[0], 0, 0, 0,  -(T)y[1], (T)y[0], 0, 0, 0, 0 }; \
    T A[36], At[36], B[36]; \
    mul_##X(K, 6, 3, H, 6, A); \
    for (int i = 0; i < 36; ++i) A[i] = -A[i]; \
    for (int i = 0; i < 6; ++i) A[i*7] += 1; \
    mul_##X(A, 6, 6, P, 6, B); tr_##X(A, 6, 6, At); mul_##X(B, 6, 6, At, 6, P); \
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) for (int k = 0; k < 3; ++k) P[r*6 + c] += (T)re * K[r*3 + k] * K[c*3 + k]; \
    sym_##X(P); \
} \
static void gain_##X(const T *M, const T *S0, float re, T *K) \
{ \
    T S[9], B[9]; \
    memcpy(S, S0, sizeof S); \
    for (int i = 0; i < 3; ++i) S[i*4] += (T)re; \
    const T a = S[4]*S[8] - S[5]*S[7], b = S[5]*S[6] - S[3]*S[8], c = S[3]*S[7] - S[4]*S[6], d = S[0]*a + S[1]*b + S[2]*c; \
    const T I[9] = { a, S[2]*S[7] - S[1]*S[8], S[1]*S[5] - S[2]*S[4], b, S[0]*S[8] - S[2]*S[6], S[2]*S[3] - S[0]*S[5], \
                     c, S[1]*S[6] - S[0]*S[7], S[0]*S[4] - S[1]*S[3] }; \
    for (int i = 0; i < 9; ++i) B[i] = I[i] / d; \
    mul_##X(M, 6, 3, B, 3, K); \
}
FULL(double, d)
FULL(float, f)

/* largest difference of an element from the reference, relative to the variances of its row and column */
static double worst(const float *P, const double *R)
{
    double w = 0.0;
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) {
        const double scale = sqrt(R[r*7] * R[c*7]);
        const double e = fabs((double)P[r*6 + c] - R[r*6 + c]) / (scale > 0.0 ? scale : 1.0);
        if (e > w) w = e;
    }
    return w;
}

static int symmetric(const float *P)
{
    for (int r = 0; r < 6; ++r) for (int c = 0; c < r; ++c) if (P[r*6 + c] != P[c*6 + r]) return 0;
    return 1;
}

static int positive(const float *P)                      /* Cholesky */
{
    double L[36] = { 0 };
    for (int r = 0; r < 6; ++r) for (int c = 0; c <= r; ++c) {
        double s = P[r*6 + c];
        for (int k = 0; k < c; ++k) s -= L[r*6 + k] * L[c*6 + k];
        if (r == c) { if (s <= 0.0) return 0; L[r*7] = sqrt(s); } else L[r*6 + c] = s / L[c*7];
    }
    return 1;
}

static void direction(float y[3]) { do { for (int i = 0; i < 3; ++i) y[i] = (float)u(); } while (vec3_norm(y) < 0.1f); (void)vec3_normalize(y); }

static void random_cov(float P[36], int bias)            /* A A' of the size met in flight */
{
    double A[36], At[36], R[36];
    for (int r = 0; r < 6; ++r) for (int c = 0; c < 6; ++c) A[r*6 + c] = u() * (r < 3 ? 0.03 : 2e-3) * (r < 3 || bias);
    tr_d(A, 6, 6, At); mul_d(A, 6, 6, At, 6, R); sym_d(R);
    for (int i = 0; i < 36; ++i) P[i] = (float)R[i];
}

static void to_d(const float *a, double *b, int n) { for (int i = 0; i < n; ++i) b[i] = a[i]; }

static void test_one_step(void)
{
    double wp = 0.0, wi = 0.0, wj = 0.0;
    for (int n = 0; n < 20000; ++n) {
        const uint8_t bias = (uint8_t)(n % 4 != 0);
        float P[36], E[9], phi[3], y[3], M[18], S[9], K[18];
        double D[36], Md[18], Sd[9], Kd[18];
        random_cov(P, bias);
        for (int i = 0; i < 3; ++i) phi[i] = (float)(u() * 0.3);
        so3_exp(phi, E);
        const float h = (float)(0.01 + 0.09 * fabs(u()));       /* long: the terms with h must weigh */
        to_d(P, D, 36);
        cov_propagate(P, E, h, 1e-7f, 1e-10f, bias);
        prop_d(D, E, h, 1e-7f, 1e-10f, bias);
        wp = fmax(wp, worst(P, D));
        if (!symmetric(P)) { CHECK(0, "propagation %d: not symmetric", n); return; }

        direction(y);
        to_d(P, D, 36);
        cov_innovation(P, y, M, S);
        innov_d(D, y, Md, Sd);
        double big = 0.0;
        for (int i = 0; i < 9; ++i) big = fmax(big, fabs(Sd[i]));
        for (int i = 0; i < 9; ++i) wi = fmax(wi, fabs((double)S[i] - Sd[i]) / big);

        const float r = (float)pow(10.0, -4.0 + 2.0 * u());
        gain_d(Md, Sd, r, Kd);
        for (int i = 0; i < 18; ++i) { if (n % 3 == 0) Kd[i] *= 1.0 + 0.5 * u(); K[i] = (float)Kd[i]; Kd[i] = K[i]; }   /* any gain */
        cov_joseph(P, K, M, y, r);
        joseph_d(D, Kd, y, r);
        wj = fmax(wj, worst(P, D));
        if (!symmetric(P)) { CHECK(0, "update %d: not symmetric", n); return; }
    }
    CHECK(wp < 2e-6, "propagation: %.2e", wp);
    CHECK(wi < 2e-6, "innovation: %.2e", wi);
    CHECK(wj < 2e-4, "Joseph: %.2e", wj);
    printf("one step, worst relative difference: propagation %.1e, innovation %.1e, update %.1e\n", wp, wi, wj);
}

static void test_long_run(void)
{
    const float h = 1.0f / 480.0f, qa = 0.0087f * 0.0087f * h, qb = 1e-8f * h;
    float P[36] = { 0 }, F[36] = { 0 };
    double D[36] = { 0 };
    for (int i = 0; i < 3; ++i) { P[i*7] = 1e-2f; P[(i + 3)*7] = 1e-4f; }
    memcpy(F, P, sizeof F); to_d(P, D, 36);
    double wb = 0.0, wf = 0.0;
    for (int n = 0; n < 600 * 480; ++n) {
        const float t = (float)n * h;
        const float phi[3] = { 2.0f * sinf(3.0f * t) * h, 1.5f * cosf(2.0f * t) * h, 0.5f * h };
        float E[9], M[18], S[9], K[18], y[3] = { 0.2f * sinf(t), 0.2f * cosf(1.3f * t), 1.0f };
        so3_exp(phi, E);
        cov_propagate(P, E, h, qa, qb, 1u);
        prop_f(F, E, h, qa, qb, 1);
        prop_d(D, E, h, qa, qb, 1);
        if (n % 2) continue;
        if (n % 10 == 4) { y[0] = 0.5f; y[1] = 0.1f; y[2] = -0.8f; }      /* the other direction */
        (void)vec3_normalize(y);
        const float r = (n % 10 == 4) ? 2.5e-3f : 1e-4f;
        cov_innovation(P, y, M, S);
        gain_f(M, S, r, K);
        cov_joseph(P, K, M, y, r);
        innov_f(F, y, M, S);
        gain_f(M, S, r, K);
        joseph_f(F, K, y, r);
        double Md[18], Sd[9], Kd[18];
        innov_d(D, y, Md, Sd);
        gain_d(Md, Sd, r, Kd);
        joseph_d(D, Kd, y, r);
        if (n % 4800 == 0) {
            wb = fmax(wb, worst(P, D)); wf = fmax(wf, worst(F, D));
            if (!symmetric(P) || !positive(P)) { CHECK(0, "%.0f s: P not symmetric and positive", (double)t); return; }
        }
    }
    CHECK(wb < 1e-3 && wb < 3.0 * wf, "10 min: blocks %.2e, full matrices %.2e from double precision", wb, wf);
    printf("10 min, worst relative difference from double precision: blocks %.1e, full matrices %.1e\n", wb, wf);
}

int main(void)
{
    test_one_step();
    test_long_run();
    printf("covariance: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
