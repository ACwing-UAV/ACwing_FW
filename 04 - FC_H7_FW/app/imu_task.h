/**
 * @file  imu_task.h
 * @brief The task of the flight loop: IMU1, estimator, flight core and control, without motors (no_arm.h) or, for the bench, with them (with_motors.h).
 *
 * Without the IMU the task tries again every 200 ms and keeps reporting to the watchdog: the board stays up and says so.
 * If the IMU stops later, the loop starts it again; after 5 s without it the watchdog resets the board once, and then
 * the case above applies.
 */
#ifndef IMU_TASK_H
#define IMU_TASK_H

#include <stdint.h>
#include "cmsis_os2.h"
#include "imu_app.h"

#define IMU_TASK_STACK   4096u
#define IMU_TASK_LIMIT   100u      /**< ms between two reports to the watchdog, at most */

/** For the console and for the debugger (g_imu): the flight board has no console */
typedef struct {
    uint8_t  link;                  /**< imu_link_t of the last attempt                      */
    uint8_t  id;                    /**< WHO_AM_I: 0x70 right, 0xFF nothing connected       */
    uint8_t  in_loop;               /**< the flight loop is running                         */
    uint32_t attempts;              /**< to start the IMU                                    */
    uint32_t lost, back;            /**< times that the IMU stopped, and came back           */
} imu_info_t;

extern volatile imu_info_t g_imu;

/** alive: called at least every IMU_TASK_LIMIT ms, and not any more when the board should be reset */
void imu_task_start(osThreadId_t *id, void (*alive)(void));
/** One line on the console, once per second, from any task */
void imu_report(void);

#endif /* IMU_TASK_H */
