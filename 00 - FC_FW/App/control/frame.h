/**
 * @file  frame.h
 * @brief Frame profile (parameter `frame`): the numbers that belong to the airframe and that no sensor can find.
 *
 * Choosing a profile writes them in the parameters; each can still be changed after. Without a profile the drone does
 * not arm: the hover thrust of one frame on another is a jump to the ceiling or a drone that does not lift off, and
 * the cell count cannot be told from the voltage (a 4S at 3.20 V per cell is a 3S at 4.27 V).
 *
 * Pure logic. No HAL, no RTOS.
 */
#ifndef FRAME_H
#define FRAME_H

#include <stdint.h>

enum { FRAME_NONE = 0, FRAME_B1 = 1, FRAME_BENCH = 2, FRAME_CUSTOM = 3 };

#define FRAME_N_PARAMS 4u

/** one value of a profile, by parameter index */
typedef struct { uint8_t param; float value; } frame_param_t;

/** the values of a profile: FRAME_N_PARAMS entries, or NULL (none, custom: nothing is written) */
const frame_param_t *frame_values(uint8_t frame);
/** above this voltage per cell the number of cells is wrong: a LiHV cell just charged has 4.35 V */
#define FRAME_CELL_V_MAX 4.50f

/** 1 = the parameters describe a frame: a profile is chosen, the number of cells is set, and the pack does not deny it.
 *  v_cell: pack voltage / cells, 0 = not known */
uint8_t frame_ready(float frame, float cells, float v_cell);

#endif /* FRAME_H */
