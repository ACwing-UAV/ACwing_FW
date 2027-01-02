/**
 * @file  floop_board.h
 * @brief A simulated board around the flight loop (floop_board.c). test_flight_loop.c gives the hardware its behaviour (bd_).
 */
#ifndef FLOOP_BOARD_H
#define FLOOP_BOARD_H

#include <stdint.h>
#include "fc_core.h"
#include "imu_lsm6dsv16x.h"
#include "sensor_bus.h"
#include "telemetry.h"

#define BD_OUTPUTS    4u           /**< motor outputs of the simulated board */
#define BD_PWM_TOP    1999u        /**< command 0..1 -> 0..BD_PWM_TOP */
#define BD_CPU_HZ     64000000u    /**< cycle counter; the reference was recorded with it */
#define BD_MAG_AGE_S      (0.5f / 120.0f)          /**< compass read at 120 Hz: 0 to 8.3 ms old */
#define BD_MAG_AGE_STD_S  (0.288675f / 120.0f)     /**< 1/sqrt(12) */

void   board_start(void);                                    /**< modules, configuration, flight core */
void   board_loop(void);                                     /**< the flight task: never returns */
void   board_irq(void);                                      /**< FIFO at the watermark */
size_t board_status(uint8_t *frame, size_t cap);             /**< STATUS frame with the counters of the loop */

uint32_t bd_now_ms(void);
uint32_t bd_cycles(void);
uint8_t  bd_wait_irq(uint32_t timeout_ms);                   /**< 1 = the interrupt came */
void     bd_delay(uint32_t ms);
void     bd_watchdog(uint32_t key);                          /**< start, unlock and feed, in order */
void     bd_led(void);
void     bd_bus(sensor_bus_t *bus);
int      bd_bus_recover(void);
int32_t  bd_fifo_read(uint8_t *raw, uint16_t len, uint32_t timeout_ms);
size_t   bd_events(imu_event_t *ev, size_t cap);              /**< new samples of the compass and of the barometer */
void     bd_frame(const uint8_t *frame, uint16_t len);
void     bd_fc_config(fc_config_t *c);                       /**< optional: more hardware for the flight core (../sitl) */
void     bd_out_start(void);
void     bd_out(unsigned output, uint32_t cmp);

#endif /* FLOOP_BOARD_H */
