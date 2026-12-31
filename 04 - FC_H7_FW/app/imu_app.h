/**
 * @file  imu_app.h
 * @brief The shared flight loop (App/app/flight_loop.h) on the IMU of this board: start of the sensor, rates, restart.
 *
 * No hardware and no RTOS: host-tested with a simulated sensor (Tests/test_imu.c). The task is imu_task.c.
 */
#ifndef IMU_APP_H
#define IMU_APP_H

#include <stdint.h>
#include "flight_loop.h"
#include "imu_spi.h"

/** IMU sample rate: 1920 on the flight board, 960 on the NUCLEO (Makefile). In both cases the rate loop runs at 960 Hz and the
 *  attitude at 240 Hz: with 1920 two gyro samples make one step.
 *
 *  Filters of the sensor. Gyroscope: LPF1 GY_LIGHT in both, 149 Hz at 960 and 155 Hz at 1920 (data sheet, table 64). Delay in
 *  the band of the loops: 2.9 ms at 960; 2.6 ms at 1920, and 0.26 ms for the mean of two samples. Accelerometer: LPF2 is a
 *  fraction of the rate, so its code changes: 9.6 Hz in both. */
#ifndef IMU_ODR
#define IMU_ODR 960
#endif
#if IMU_ODR != 960 && IMU_ODR != 1920
#error "IMU_ODR: 960 or 1920"
#endif

#if IMU_ODR == 1920
#define IMU_XL_LPF2_BW LSM6DSV16X_XL_VERY_STRONG      /**< ODR / 200 */
#else
#define IMU_XL_LPF2_BW APP_XL_LPF2_BW                 /**< ODR / 100 */
#endif

typedef enum {
    IMU_LINK_OK = 0,
    IMU_LINK_ABSENT,             /**< no answer, or not the LSM6DSV16X: see imu_app_id()    */
    IMU_LINK_ERROR,              /**< it answers, but the configuration failed             */
    IMU_LINK_SILENT,             /**< configured, but no samples in the FIFO               */
    IMU_LINK_STARTING,           /**< first attempt not finished                          */
} imu_link_t;

typedef struct {
    imu_spi_xfer_fn xfer;
    void     (*bus_reset)(void);               /**< peripheral and pins of the bus from scratch */
    void     (*delay_ms)(uint32_t ms);         /**< the watchdog is fed inside               */
    uint32_t (*now_ms)(void);
    uint32_t (*cycles)(void);
    uint32_t (*idle_cycles)(void);
    uint8_t  (*wait_samples)(uint32_t timeout_ms, uint32_t *edge_cyc);
    void     (*wdg_feed)(void);
    uint32_t cycles_hz;
    void     (*on_state)(const est_t *e);     /**< telemetry, as in floop_board_t; may be NULL */
    void     (*on_init)(const est_t *e);
    size_t   (*more_events)(imu_event_t *ev, size_t cap);   /**< compass and barometer, see floop_board_t      */
    void     (*raw)(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc);      /**< see floop_board_t; may be NULL */
    const float *imu_map, *mag_map;            /**< 3x3 by rows, axes of each sensor -> body FLU (board_pins.h) */
    /* second IMU, an LSM6DSV32X on its own bus: a spare (App/app/imu_spare.h). xfer2 NULL: none */
    imu_spi_xfer_fn xfer2;
    void     (*bus_reset2)(void);
    uint8_t  (*wait_samples2)(uint32_t timeout_ms, uint32_t *edge_cyc);
    const float *imu2_map;
} imu_app_board_t;

void imu_app_init(const imu_app_board_t *b);
/** One attempt to start the sensor. The flight loop may start only after IMU_LINK_OK: samples have been seen, so a
 *  missing or dead sensor never reaches the watchdog of the flight loop. */
imu_link_t imu_app_start(void);
/** One attempt to start the second IMU, before imu_app_loop_init(). Without it the loop flies on one, tells it, and tries
 *  again on the ground. */
imu_link_t imu_app_start_spare(void);
/** Sensor started: flight loop ready, floop_step() may be called. no_mag: est_config_t.no_mag, a bench without a compass */
void imu_app_loop_init(uint8_t no_mag);

void imu_app_filters(uint8_t *gy_lpf1, uint8_t *xl_lpf2);      /**< codes of the filters written into the sensors */
uint8_t imu_app_id(void);                      /**< last WHO_AM_I read: 0x70 = LSM6DSV16X, 0xFF = nothing connected */

#endif /* IMU_APP_H */
