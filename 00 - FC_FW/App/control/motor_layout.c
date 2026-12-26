/**
 * @file  motor_layout.c
 * @brief Motor layouts (see motor_layout.h).
 */
#include "motor_layout.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

/* sqrt(2) * sin or cos of the angle of the arm */
#define A0   1.414214f    /*  0 deg   */
#define A22  1.306563f    /* 22.5 deg */
#define A30  1.224745f    /* 30 deg   */
#define A60  0.707107f    /* 60 deg   */
#define A67  0.541196f    /* 67.5 deg */

static const ml_layout_t k_layout[ML_COUNT] = {
    { ML_QUAD_X, 4u,
      { -1.0f, -1.0f, +1.0f, +1.0f },
      { +1.0f, -1.0f, +1.0f, -1.0f },
      { +1.0f, -1.0f, -1.0f, +1.0f }, { 1u, 2u, 3u, 4u } },
    { ML_HEXA_X, 6u,
      { -A60, -A60, +A60, +A60, -A0, +A0 },
      { +A30, -A30, +A30, -A30, 0.0f, 0.0f },
      { -1.0f, -1.0f, +1.0f, +1.0f, +1.0f, -1.0f }, { 1u, 2u, 3u, 4u, 5u, 6u } },
    { ML_OCTO_X, 8u,
      { -A67, -A22, -A22, -A67, +A67, +A22, +A22, +A67 },
      { -A22, -A67, +A67, +A22, +A22, +A67, -A67, -A22 },
      { +1.0f, -1.0f, +1.0f, -1.0f, +1.0f, -1.0f, +1.0f, -1.0f }, { 1u, 2u, 5u, 6u, 3u, 4u, 7u, 8u } },
    { ML_Y6, 6u,
      { 0.0f, -A30, +A30, 0.0f, -A30, +A30 },
      { +A0, -A60, -A60, +A0, -A60, -A60 },
      { -1.0f, +1.0f, +1.0f, +1.0f, -1.0f, -1.0f }, { 1u, 2u, 3u, 4u, 5u, 6u } },
    { ML_X8, 8u,
      { -1.0f, -1.0f, +1.0f, +1.0f, -1.0f, -1.0f, +1.0f, +1.0f },
      { +1.0f, -1.0f, +1.0f, -1.0f, +1.0f, -1.0f, +1.0f, -1.0f },
      { +1.0f, -1.0f, -1.0f, +1.0f, -1.0f, +1.0f, +1.0f, -1.0f }, { 1u, 2u, 3u, 4u, 5u, 6u, 7u, 8u } },
};

const ml_layout_t *ml_get(uint8_t id) { return (id < ML_COUNT) ? &k_layout[id] : NULL; }

uint8_t ml_map(const ml_layout_t *l, const uint8_t user[ML_MOTORS_MAX], uint8_t outputs, uint8_t out[ML_MOTORS_MAX])
{
    uint8_t own = 0u;
    uint16_t used = 0u;
    for (unsigned i = 0; i < l->n; ++i) if (user[i]) own = 1u;
    memset(out, 0, ML_MOTORS_MAX);
    for (unsigned i = 0; i < l->n; ++i) {
        const uint8_t o = own ? user[i] : l->out[i];
        if (o < 1u || o > outputs || o > ML_MOTORS_MAX || (used & (1u << o))) return 0u;
        used |= (uint16_t)(1u << o);
        out[i] = o;
    }
    return 1u;
}

/* ------------------------------------------------------------------ one ESC lost */
#define LEFT      4u
#define FACTOR_MAX 5.0f       /* above: an axis with no arm (the flat octo has 3.7 on its weak one) */

/* a = [E | rhs], 4 equations with 4 right-hand sides: rhs becomes the solution. 0 = singular */
static uint8_t solve(float a[LEFT][2u * LEFT])
{
    for (unsigned c = 0; c < LEFT; ++c) {
        unsigned p = c;
        for (unsigned r = c + 1u; r < LEFT; ++r) if (fabsf(a[r][c]) > fabsf(a[p][c])) p = r;
        const float d = a[p][c];
        if (fabsf(d) < 1e-3f) return 0u;
        for (unsigned k = 0; k < 2u * LEFT; ++k) { const float t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
        for (unsigned k = 0; k < 2u * LEFT; ++k) a[c][k] /= d;
        for (unsigned r = 0; r < LEFT; ++r) {
            const float f = a[r][c];
            if (r != c) for (unsigned k = 0; k < 2u * LEFT; ++k) a[r][k] -= f * a[c][k];
        }
    }
    return 1u;
}

/* the motors on the other ESC; returns how many */
static unsigned survivors(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc, ml_left_t *left)
{
    unsigned n = 0;
    memset(left, 0, sizeof *left);
    for (unsigned i = 0; i < l->n; ++i) {
        if (!out[i] || (out[i] > 4u) == (esc != 0u)) continue;
        left->out[n] = out[i];
        left->motor[n++] = (uint8_t)(i + 1u);
    }
    return n;
}

/* The mixer of the whole layout gives, for a command c on one axis, the sum of the squares of the factors = n times c. The
 * motors left must give the same: E t = n c, with E their thrust and factors. */
uint8_t ml_without_esc(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc, ml_left_t *left)
{
    if (survivors(l, out, esc, left) != LEFT || l->n <= LEFT) return 0u;
    float a[LEFT][2u * LEFT];
    memset(a, 0, sizeof a);
    for (unsigned k = 0; k < LEFT; ++k) {
        const unsigned m = left->motor[k] - 1u;
        a[0][k] = 1.0f; a[1][k] = l->r[m]; a[2][k] = l->p[m]; a[3][k] = l->y[m];
        a[k][LEFT + k] = (float)l->n;
    }
    if (!solve(a)) return 0u;
    ml_layout_t *const t = &left->layout;
    t->id = l->id; t->n = LEFT;
    left->gain = (float)l->n / (float)LEFT;
    for (unsigned k = 0; k < LEFT; ++k) {
        const float *const x = &a[k][LEFT];
        if (fabsf(x[0] - left->gain) > 0.01f) return 0u;            /* the hover is not the same thrust on each motor */
        for (unsigned j = 1u; j < LEFT; ++j) if (fabsf(x[j]) > FACTOR_MAX) return 0u;
        t->r[k] = x[1]; t->p[k] = x[2]; t->y[k] = x[3]; t->out[k] = left->out[k];
    }
    return 1u;
}
