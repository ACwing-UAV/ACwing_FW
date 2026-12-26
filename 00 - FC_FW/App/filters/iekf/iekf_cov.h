/**
 * @file  iekf_cov.h
 * @brief Covariance algebra of the attitude IEKF, in 3x3 blocks.
 *
 * P is 6x6, row-major, symmetric: attitude (0..2), gyro bias (3..5). The matrices of the filter are mostly zeros and
 * identities, and the products here leave those terms out:
 *
 *   F = | E'  -h I |      H = | [yhat]x  0 |
 *       | 0     I  |
 *
 * Same equations as with the full matrices (test_cov.c), about a quarter of the multiplications. Every function writes
 * P exactly symmetric.
 */
#ifndef IEKF_COV_H
#define IEKF_COV_H

#include <stdint.h>

#define COV_N 6

/** P = F P F' + diag(qa, qa, qa, qb, qb, qb); E = rotation of the step, h = its length in seconds.
 *  bias = 0: the bias is not estimated, its blocks are zero and stay so */
void cov_propagate(float P[COV_N * COV_N], const float E[9], float h, float qa, float qb, uint8_t bias);

/** M = P H' (6x3) and S0 = H P H' (3x3), for the predicted direction yhat */
void cov_innovation(const float P[COV_N * COV_N], const float yhat[3], float M[COV_N * 3], float S0[9]);

/** Joseph form, valid for any gain K (6x3): P = (I-KH) P (I-KH)' + r K K'. M from cov_innovation() */
void cov_joseph(float P[COV_N * COV_N], const float K[COV_N * 3], const float M[COV_N * 3], const float yhat[3], float r);

#endif /* IEKF_COV_H */
