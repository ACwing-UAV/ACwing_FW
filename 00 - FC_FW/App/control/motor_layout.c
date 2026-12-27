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

/* ------------------------------------------------------------------ motors lost */
#define AXES       4u         /* thrust, roll, pitch, yaw */
#define FACTOR_MAX 5.0f       /* above: an axis with no arm (the flat octo on one ESC has 3.7 on its weak one) */
#define C_MIN      0.2f       /* a motor that carries less in a hover has no room to go down */
#define C_ZERO     1e-3f

typedef float axes_t[AXES][ML_MOTORS_MAX];       /* thrust and factors of each motor left */

/* a = [G | I]: I becomes the inverse. 0 = singular */
static uint8_t invert(float a[AXES][2u * AXES])
{
    for (unsigned c = 0; c < AXES; ++c) {
        unsigned p = c;
        for (unsigned r = c + 1u; r < AXES; ++r) if (fabsf(a[r][c]) > fabsf(a[p][c])) p = r;
        const float d = a[p][c];
        if (fabsf(d) < 1e-3f) return 0u;
        for (unsigned k = 0; k < 2u * AXES; ++k) { const float t = a[c][k]; a[c][k] = a[p][k]; a[p][k] = t; }
        for (unsigned k = 0; k < 2u * AXES; ++k) a[c][k] /= d;
        for (unsigned r = 0; r < AXES; ++r) {
            const float f = a[r][c];
            if (r != c) for (unsigned k = 0; k < 2u * AXES; ++k) a[r][k] -= f * a[c][k];
        }
    }
    return 1u;
}

/* The mixer of the whole layout gives, for a command c on one axis, the sum of the squares of the factors = n times c. The
 * motors left must give the same: E t = n c. Smallest t: t = n E' (E E')^-1 c, one column of x for each axis.
 * use: bit k = motor left k may be used; axes: the first 3 (no yaw) or all 4 */
static uint8_t smallest(axes_t e, unsigned m, uint8_t use, unsigned axes, float n, axes_t x)
{
    float a[AXES][2u * AXES];
    memset(a, 0, sizeof a);
    memset(x, 0, sizeof(axes_t));
    for (unsigned i = 0; i < AXES; ++i) {
        a[i][AXES + i] = 1.0f;
        if (i >= axes) { a[i][i] = 1.0f; continue; }
        for (unsigned j = 0; j < axes; ++j)
            for (unsigned k = 0; k < m; ++k) if (use & (1u << k)) a[i][j] += e[i][k] * e[j][k];
    }
    if (!invert(a)) return 0u;
    for (unsigned c = 0; c < axes; ++c)
        for (unsigned k = 0; k < m; ++k) if (use & (1u << k)) {
            for (unsigned i = 0; i < axes; ++i) x[c][k] += n * e[i][k] * a[i][AXES + c];
            if (c && fabsf(x[c][k]) > FACTOR_MAX) return 0u;
        }
    return 1u;
}

/* the motors left; returns how many */
static unsigned survivors(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t lost, ml_left_t *left, axes_t e)
{
    unsigned m = 0;
    memset(left, 0, sizeof *left);
    for (unsigned i = 0; i < l->n; ++i) {
        if (!out[i] || (lost & (1u << i))) continue;
        e[0][m] = 1.0f; e[1][m] = l->r[i]; e[2][m] = l->p[i]; e[3][m] = l->y[i];
        left->out[m] = left->layout.out[m] = out[i];
        left->motor[m++] = (uint8_t)(i + 1u);
    }
    left->layout.id = l->id; left->layout.n = (uint8_t)m;
    return m;
}

/* bit k = motor left k carries thrust in the hover; -1 = a motor that neither stops nor has room: no flight */
static int carry(const float *hover, unsigned m)
{
    int use = 0;
    for (unsigned k = 0; k < m; ++k) {
        if (hover[k] >= C_MIN) use |= 1 << k;
        else if (fabsf(hover[k]) > C_ZERO) return -1;
    }
    return use;
}

uint8_t ml_without(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t lost, ml_left_t *left)
{
    axes_t e, all, tilt;
    const unsigned m = survivors(l, out, lost, left, e);
    const float n = (float)l->n;
    if (m < AXES || m >= l->n || !smallest(e, m, 0xFFu, 4u, n, all)) return 0u;
    const int use = carry(all[0], m);
    if (use < 0) return 0u;
    left->yaw = (uint8_t)(use == (1 << m) - 1);
    if (!left->yaw && !smallest(e, m, (uint8_t)use, 3u, n, tilt)) return 0u;
    for (unsigned k = 0; k < m; ++k) {
        left->c[k] = (use >> k) & 1 ? all[0][k] : 0.0f;
        if (left->c[k] > left->gain) left->gain = left->c[k];
        left->layout.r[k] = left->yaw ? all[1][k] : tilt[1][k];
        left->layout.p[k] = left->yaw ? all[2][k] : tilt[2][k];
        left->layout.y[k] = all[3][k];
    }
    return 1u;
}

uint8_t ml_on_esc(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc)
{
    uint8_t m = 0u;
    for (unsigned i = 0; i < l->n; ++i) if (out[i] && (out[i] > 4u) == (esc != 0u)) m |= (uint8_t)(1u << i);
    return m;
}

uint8_t ml_without_esc(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc, ml_left_t *left)
{
    if (!ml_without(l, out, ml_on_esc(l, out, esc), left) || left->layout.n != AXES || !left->yaw) return 0u;
    for (unsigned k = 0; k < AXES; ++k) if (fabsf(left->c[k] - left->gain) > 0.01f) return 0u;    /* the hover is not the same thrust on each motor */
    return 1u;
}
