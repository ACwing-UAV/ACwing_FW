/**
 * @file  sens_task.h
 * @brief The task of the barometer and the compass (sens_app.h on I2C2), and its line on the console.
 */
#ifndef SENS_TASK_H
#define SENS_TASK_H

#include "cmsis_os2.h"

/** Not in the watchdog: a sensor that fails must not reset the board. The flight core sees that the samples stop. */
void sens_task_start(osThreadId_t *id);
void sens_report(void);

#endif /* SENS_TASK_H */
