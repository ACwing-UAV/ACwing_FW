/**
 * @file  frame.c
 * @brief Frame profiles (see frame.h).
 */
#include "frame.h"
#include "params.h"
#include <stddef.h>

/* Mech B1: 243 g, 4S, brushless, 3.5" propellers, 3.43 N per motor (maker's table, nothing measured) */
static const frame_param_t k_b1[FRAME_N_PARAMS] = {
    { P_HOVER_THR, 0.17f }, { P_THR_CURVE, 0.35f }, { P_MOTOR_MAX, 0.80f }, { P_BATT_CELLS, 4.0f } };
/* bench: 8520 brushed motors, 1S, T400 frame (ADR 0010); heavier frames: change hoverThr */
static const frame_param_t k_bench[FRAME_N_PARAMS] = {
    { P_HOVER_THR, 0.51f }, { P_THR_CURVE, 1.0f }, { P_MOTOR_MAX, 1.0f }, { P_BATT_CELLS, 1.0f } };

const frame_param_t *frame_values(uint8_t frame)
{
    return (frame == FRAME_B1) ? k_b1 : ((frame == FRAME_BENCH) ? k_bench : NULL);
}

uint8_t frame_ready(float frame, float cells, float v_cell)
{
    return (uint8_t)(frame > 0.5f && cells > 0.5f && v_cell < FRAME_CELL_V_MAX);
}
