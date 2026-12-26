/**
 * @file  pilot.h
 * @brief The AppTask of the shared code on this board: the protocol of the app (app_task.h). With the battery monitor (batt_board.h) if BATT_ENABLE; without log
 *        and USB, which are still to be written: the checks say so to the phone.
 */
#ifndef PILOT_H
#define PILOT_H

#include <stdint.h>

/** Before the scheduler starts, before the flight loop: parameters, name and calibrations from the flash */
void pilot_load(void);
/** mem_health: as in app_task_cfg_t */
void pilot_start(void (*mem_health)(uint16_t *heap, uint16_t *stack, char task[4]));

#endif /* PILOT_H */
