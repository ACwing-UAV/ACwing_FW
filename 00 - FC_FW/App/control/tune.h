/**
 * @file  tune.h
 * @brief Autotuning (ADR 0030): from a finished test signal to the next one or to new gains, with the checks that refuse a bad test.
 *
 *   weak test, TUNE_WEAK_PER periods  -> tune_amplitude(): how strong the real test can be on this drone
 *   real test, TUNE_MAX_PER periods   -> tune_solve(): models and gains, or the reason why not
 *
 * Calculation only: who flies the test also watches tilt, sticks and link. On the stand: tune_run.h.
 * Host-testable: no HAL, no RTOS.
 */
#ifndef TUNE_H
#define TUNE_H

#include "tune_design.h"

#define TUNE_WEAK_PER  2u
#define TUNE_ERR_TILT  0.10f                 /**< largest error of the fit, roll and pitch */
#define TUNE_ERR_YAW   0.20f
#define TUNE_SAT_MAX   0.10f                 /**< largest share of steps with a motor at a limit */

typedef enum { TUNE_OK, TUNE_SATURATED, TUNE_NO_MODEL, TUNE_BAD_FIT, TUNE_NO_GAINS } tune_result_t;

typedef struct {
    tune_model_t model[3];
    float        err[3];                     /**< of the fits */
} tune_report_t;

/** amplitudes of the weak test */
void tune_weak(float amp[3]);
/** amplitudes of the real test from the weak one. sat: share of its steps with a motor at a limit */
tune_result_t tune_amplitude(const tune_sig_t *weak, float rate_hz, float sat, float amp[3]);
/** model of one axis alone, as on the stand. m and err are valid with TUNE_OK, err also with TUNE_BAD_FIT */
tune_result_t tune_axis(const tune_sig_t *s, uint8_t axis, float rate_hz, float sat, tune_model_t *m, float *err);
/** g: gains in use (filters included), replaced only with TUNE_OK */
tune_result_t tune_solve(const tune_sig_t *s, float rate_hz, float sat, att_gains_t *g, tune_report_t *r, tune_work_t *work);

#endif /* TUNE_H */
