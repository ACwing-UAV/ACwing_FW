/**
 * @file  frame.c
 * @brief Frame profiles (see frame.h).
 */
#include "frame.h"
#include "params.h"
#include <stddef.h>

/* Mech B1: 243 g, 4S, brushless, 3.5" propellers, 3.43 N per motor (maker's table, nothing measured). Link lost: land where it
 * is, for the first flights; the factory value is a return, which first climbs to rthAlt, 30 m */
static const frame_param_t k_b1[] = {
    { P_HOVER_THR, 0.17f }, { P_THR_CURVE, 0.35f }, { P_MOTOR_MAX, 0.80f }, { P_BATT_CELLS, 4.0f },
    { P_FS_APP_LONG, 1.0f }, { P_FS_RADIO, 1.0f } };
/* bench: 8520 brushed motors, 1S, T400 frame (ADR 0010); heavier frames: change hoverThr */
static const frame_param_t k_bench[] = {
    { P_HOVER_THR, 0.51f }, { P_THR_CURVE, 1.0f }, { P_MOTOR_MAX, 1.0f }, { P_BATT_CELLS, 1.0f } };

const frame_param_t *frame_values(uint8_t frame, uint8_t *n)
{
    switch (frame) {
    case FRAME_B1:    *n = sizeof k_b1 / sizeof k_b1[0]; return k_b1;
    case FRAME_BENCH: *n = sizeof k_bench / sizeof k_bench[0]; return k_bench;
    default:          *n = 0u; return NULL;
    }
}

uint8_t frame_ready(float frame, float cells, float v_cell)
{
    return (uint8_t)(frame > 0.5f && cells > 0.5f && v_cell < FRAME_CELL_V_MAX);
}
