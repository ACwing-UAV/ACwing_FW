/**
 * @file  batt_board.h
 * @brief The battery monitor of the shared code (batt_task.h) on this board: voltage, and the current of the two ESCs.
 */
#ifndef BATT_BOARD_H
#define BATT_BOARD_H

#include <stdint.h>
#include "calib_mgr.h"

/** Before the scheduler, after the motor layout. The task starts also when the ADC does not answer: the battery is then
 *  unknown, and the drone does not arm. */
void batt_board_start(const cal_set_t *saved);
/** The current of each ESC, for whoever must see one of them stop. 50 Hz, no filter: 20 ms old at most */
typedef struct {
    float    amps[2];       /**< ESC A, B; NAN = unknown, or no motor on that ESC */
    uint32_t ms;            /**< time of the sample */
} esc_current_t;

/** 0 = *out written; -1 = no sample yet, or caught during a write: keep the one before. From any task, never waits. */
int batt_board_esc(esc_current_t *out);

/** One line on the console */
void batt_board_report(void);

#endif /* BATT_BOARD_H */
