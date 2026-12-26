/**
 * @file  motor_layout.c
 * @brief Motor layouts (see motor_layout.h).
 */
#include "motor_layout.h"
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
