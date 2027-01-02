/**
 * @file  tune_design.h
 * @brief Autotuning (ADR 0030): gains of att_ctrl.h from the models of the axes.
 *
 * Rate loops: the highest P for which the peak of the sensitivity stays under TUNE_MS_RATE on models made worse (gain +10 %, delay +0.5 ms),
 * with I = P * crossover / 5 and D between 0 and P * lag. The noise of the gyro is not amplified more than with the factory gains
 * (yaw: twice). Tilt loop: the highest gain with the peak under TUNE_MS_TILT. Roll and pitch have the same gains, so both models must hold.
 * The filters of the gains in use are taken into account and not changed.
 *
 * Takes tens of milliseconds at most: for a task outside the flight loop. Host-testable: no HAL, no RTOS.
 */
#ifndef TUNE_DESIGN_H
#define TUNE_DESIGN_H

#include "att_ctrl.h"
#include "tune_fit.h"

#define TUNE_MS_RATE 1.6f
#define TUNE_MS_TILT 1.35f
#define TUNE_NW      90u                     /**< frequencies of the check, 1.5 to 700 rad/s */

/** work memory, 3 kB: the caller's, not on the stack */
typedef struct { float w[TUNE_NW]; tune_c_t plant[2][TUNE_NW], filt[TUNE_NW], diff[TUNE_NW]; } tune_work_t;

/** m: roll, pitch, yaw. g: gains in use, replaced by the new ones. 0 = none found inside the ranges of the parameters, g unchanged */
uint8_t tune_design(const tune_model_t m[3], att_gains_t *g, tune_work_t *work);

#endif /* TUNE_DESIGN_H */
