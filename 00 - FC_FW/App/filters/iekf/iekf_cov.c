/**
 * @file  iekf_cov.c
 * @brief Covariance algebra of the attitude IEKF (see iekf_cov.h).
 */
#include "iekf_cov.h"
#include "so3.h"

#define N  COV_N
#define P_(r, c) P[(r) * N + (c)]

/* E' X for the 3x3 block of P that starts at column c0, rows 0..2 */
static void rotate_block(const float *P, int c0, const float E[9], float out[9])
{
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            out[3*r + c] = E[r]*P_(0, c0 + c) + E[3 + r]*P_(1, c0 + c) + E[6 + r]*P_(2, c0 + c);
}

void cov_propagate(float P[N * N], const float E[9], float h, float qa, float qb, uint8_t bias)
{
    float A[9], B[9] = { 0.0f };
    rotate_block(P, 0, E, A);                                 /* E' P_aa */
    if (bias) rotate_block(P, 3, E, B);                       /* E' P_ab */

    for (int r = 0; r < 3; ++r)
        for (int c = r; c < 3; ++c) {                         /* E' P_aa E - h (E' P_ab + its transpose) + h^2 P_bb */
            float v = A[3*r]*E[c] + A[3*r + 1]*E[3 + c] + A[3*r + 2]*E[6 + c];
            if (bias) v += h * (h * P_(3 + r, 3 + c) - (B[3*r + c] + B[3*c + r]));
            P_(r, c) = P_(c, r) = v;
        }
    for (int i = 0; i < 3; ++i) P_(i, i) += qa;
    if (!bias) return;
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)                           /* E' P_ab - h P_bb */
            P_(r, 3 + c) = P_(3 + c, r) = B[3*r + c] - h * P_(3 + r, 3 + c);
    for (int i = 3; i < N; ++i) P_(i, i) += qb;
}

void cov_innovation(const float P[N * N], const float yhat[3], float M[N * 3], float S0[9])
{
    for (int r = 0; r < N; ++r) vec3_cross(yhat, &P_(r, 0), &M[3*r]);      /* [yhat]x p = yhat x p */
    for (int c = 0; c < 3; ++c) {
        const float col[3] = { M[c], M[3 + c], M[6 + c] };
        float s[3];
        vec3_cross(yhat, col, s);
        S0[c] = s[0]; S0[3 + c] = s[1]; S0[6 + c] = s[2];
    }
}

void cov_joseph(float P[N * N], const float K[N * 3], const float M[N * 3], const float yhat[3], float r)
{
    /* W = (I - K H) P = P - K M'. In the bias rows, only what the second step reads: not below the diagonal of P_bb */
    for (int i = 0; i < N; ++i)
        for (int j = 0; j < N; ++j)
            if (j < 3 || j >= i)
                P_(i, j) -= K[3*i]*M[3*j] + K[3*i + 1]*M[3*j + 1] + K[3*i + 2]*M[3*j + 2];

    /* W (I - K H)' + r K K' = W - (W H' - r K) K' */
    float T[N * 3];
    for (int i = 0; i < N; ++i) {
        vec3_cross(yhat, &P_(i, 0), &T[3*i]);
        for (int k = 0; k < 3; ++k) T[3*i + k] -= r * K[3*i + k];
    }
    for (int i = 0; i < N; ++i)
        for (int j = i; j < N; ++j)
            P_(i, j) = P_(j, i) = P_(i, j) - (T[3*i]*K[3*j] + T[3*i + 1]*K[3*j + 1] + T[3*i + 2]*K[3*j + 2]);
}
