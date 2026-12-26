/**
 * @file  sens_app.h
 * @brief Barometer (LPS22DF) and compass (IIS2MDC or LIS2MDL) of the board: start, polling, restart, samples for the
 *        flight loop.
 *
 * No hardware and no RTOS: host-tested (Tests/test_sens.c). sens_step() runs in its own task of low priority (sens_task.c),
 * sens_take() in the flight loop, which has the highest one: a bus that hangs delays only this task.
 *
 * Each sensor alone: the bus is set up again and the sensor configured again, once per second, when it is missing, after 5
 * failed reads in a row, or after 200 ms without a new sample.
 */
#ifndef SENS_APP_H
#define SENS_APP_H

#include <stddef.h>
#include <stdint.h>
#include "imu_lsm6dsv16x.h"

#define SENS_PERIOD_MS  10u        /**< the sensors measure every 20 ms */
#define SENS_RETRY_MS   1000u
#define SENS_ERR_LIMIT  5u
#define SENS_SILENT_MS  200u
#define SENS_OLD_MS     50u        /**< an older sample is not given to the flight loop */
/** Age of a compass sample when the estimator uses it: 0 to 10 ms for this task, 0 to 4 ms for the flight loop */
#define SENS_MAG_LATENCY_S     0.007f
#define SENS_MAG_LATENCY_STD_S 0.0031f

typedef struct {
    int32_t (*read)(uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t len);          /**< 0 = done */
    int32_t (*write)(uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t len);
    void    (*reset)(void);                                                      /**< bus from scratch */
    void    (*delay_ms)(uint32_t ms);
} sens_bus_t;

enum { SENS_BARO = 0, SENS_MAG, SENS_N };

/** for the console and the debugger */
typedef struct {
    uint8_t  ok;                   /**< configured, and it answers    */
    uint32_t samples, errors;      /**< errors: failed reads           */
    uint32_t starts;               /**< successful configurations: more than 1 = it had stopped */
    float    v[3];                 /**< last: Pa and degC, or uT in the axes of the sensor */
} sens_info_t;

void sens_init(const sens_bus_t *bus);
void sens_step(uint32_t now_ms);                          /**< every SENS_PERIOD_MS */
uint8_t sens_tried(void);                                 /**< 1: the first attempt with both is over  */
void sens_info(unsigned which, sens_info_t *out);

/** New samples as events of the IMU driver (Pa and degC; uT, axes of the sensor). At most one of each. Only from a task
 *  above the one of sens_step(). */
size_t sens_take(uint32_t now_ms, imu_event_t *ev, size_t cap);

#endif /* SENS_APP_H */
