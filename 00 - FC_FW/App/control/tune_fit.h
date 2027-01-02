/**
 * @file  tune_fit.h
 * @brief Autotuning (ADR 0030): model of one axis, from the sums of tune_signal.h.
 *
 *   rate / torque = gain * exp(-s delay) / (s (lag s + 1))
 *
 * Gain: rad/s^2 per unit of normalised torque. Lag: of the motors. Delay: of the gyro filter in the sensor, the computation and the ESC.
 * The half step for which the command is held is not part of the delay, the model adds it.
 * Runs in milliseconds: for a task outside the flight loop. Host-testable: no HAL, no RTOS.
 */
#ifndef TUNE_FIT_H
#define TUNE_FIT_H

#include "tune_signal.h"

#define TUNE_LAG_MIN    0.010f
#define TUNE_LAG_MAX    0.070f
#define TUNE_DELAY_MIN  0.001f
#define TUNE_DELAY_MAX  0.012f

typedef struct { float gain, lag, delay; } tune_model_t;       /**< rad/s^2 per torque, s, s */

/** complex product, and response of the model at w (rad/s) with the loop at rate_hz */
tune_c_t tune_mul(tune_c_t a, tune_c_t b);
tune_c_t tune_model_at(const tune_model_t *m, float w, float rate_hz);

/** rate_hz: measured rate of the loop. err: mean relative distance between the measured points and the model.
 *  0 = no model: a sum is zero or not a number, or the best lag or delay is at the end of its range */
uint8_t tune_fit(const tune_sig_t *s, uint8_t axis, float rate_hz, tune_model_t *m, float *err);

#endif /* TUNE_FIT_H */
