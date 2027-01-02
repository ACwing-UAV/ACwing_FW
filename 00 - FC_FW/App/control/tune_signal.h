/**
 * @file  tune_signal.h
 * @brief Autotuning (ADR 0030): test signal of the three axes and the response of the drone at its frequencies.
 *
 * Each axis gets a sum of TUNE_NF sines on the torque command, each axis with its own frequencies, so the three are measured
 * together. A period is TUNE_PERIOD steps of the rate loop, one second at the nominal rate. The frequencies are whole
 * numbers of cycles per period: the sums over whole periods separate them without a window.
 *
 * The first period only brings the drone to its steady motion: its amplitude rises and nothing is summed.
 *
 * Every step of the rate loop: tune_sig_next() gives the torques to add, tune_sig_take() gets the torques that were sent and the gyro
 * of the same step. Not connected to the flight code yet. Host-testable: no HAL, no RTOS.
 */
#ifndef TUNE_SIGNAL_H
#define TUNE_SIGNAL_H

#include <stdint.h>

#define TUNE_NF       9u                     /**< frequencies per axis               */
#define TUNE_PERIOD   960u                   /**< steps of the rate loop per period  */
#define TUNE_MAX_PER  5u                     /**< most periods that are summed       */

typedef struct { float re, im; } tune_c_t;

typedef struct {
    float    amp[3];                         /**< normalised torque, largest value of the sum; 0 = axis at rest                     */
    uint8_t  periods, period;                /**< to sum; the one in progress, 0 = the first, not summed                  */
    uint16_t n;                              /**< step in the period                                                      */
    uint8_t  done;
    tune_c_t rot[3][TUNE_NF], step[3][TUNE_NF];      /**< exp(-j phase) now, and its change per step                      */
    tune_c_t phase[3][TUNE_NF];                      /**< cosine and sine of the phase of each sine               */
    tune_c_t u[3][TUNE_NF][TUNE_MAX_PER];            /**< sums of the torque                                              */
    tune_c_t w[3][TUNE_NF][TUNE_MAX_PER];            /**< sums of the rate, rad/s                                         */
} tune_sig_t;

/** cycles per period of frequency k of an axis */
uint8_t tune_sig_cycles(uint8_t axis, uint8_t k);
void    tune_sig_start(tune_sig_t *s, const float amp[3], uint8_t periods);
/** torques to add in this step; zero when the test is over */
void    tune_sig_next(const tune_sig_t *s, float add[3]);
/** torque: what went to the mixer, test signal included; gyro: rad/s, not filtered. 1 = the test is over */
uint8_t tune_sig_take(tune_sig_t *s, const float torque[3], const float gyro[3]);

#endif /* TUNE_SIGNAL_H */
