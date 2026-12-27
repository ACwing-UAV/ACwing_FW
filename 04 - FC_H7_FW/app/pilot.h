/**
 * @file  pilot.h
 * @brief The AppTask of the shared code on this board: the protocol of the app (app_task.h). With the battery monitor (batt_board.h) if BATT_ENABLE.
 *        The commands come from the BLE bridge and from USB; the second ones never fly the drone (ADR 0009).
 */
#ifndef PILOT_H
#define PILOT_H

#include <stdint.h>

/** Before the scheduler starts, before the flight loop: parameters, name and calibrations from the flash */
void pilot_load(void);
/** mem_health and restart: as in app_task_cfg_t. Starts the task of the radio receiver too (rc_task.h) */
void pilot_start(void (*mem_health)(uint16_t *heap, uint16_t *stack, char task[4]), uint32_t restart);

#endif /* PILOT_H */
