/**
 * @file  tune_run.h
 * @brief Autotuning (ADR 0030): the test signal in the flying loops, and its result.
 *
 *   flight core   tune_run_start(), tune_run_stop(), tune_run_news()                     250 Hz, ImuTask
 *   control law   tune_run_step(): adds the signal to the torques and collects the sums   960 Hz, ImuTask
 *   actuators     tune_run_limit(): was a motor at a limit in this step                   960 Hz, ImuTask
 *   AppTask       tune_run_calculate(): the model of the axis, some milliseconds of work
 *
 * One axis at a time, as the stand needs it. The gains in use are not changed.
 * No lock: the state says which of the two tasks may touch the rest. Host-testable: no HAL, no RTOS.
 */
#ifndef TUNE_RUN_H
#define TUNE_RUN_H

#include "tune.h"

typedef struct {
    uint8_t       axis;                      /**< 0 roll, 1 pitch */
    tune_result_t result;
    tune_model_t  model;                     /**< with TUNE_OK */
    float         err;                       /**< of the fit */
} tune_news_t;

/** amp: torque of the signal at its peak. 0 = not started, the last one is still being calculated */
uint8_t tune_run_start(uint8_t axis, float amp);
/** nothing is calculated from a test that was cut */
void    tune_run_stop(void);
uint8_t tune_run_on(void);                   /**< 1 = the signal is running */
uint8_t tune_run_free(void);                 /**< 1 = tune_run_start() can start */
/** torque: of the law, replaced by what goes to the mixer. gyro: rad/s, not filtered. dt: measured, s */
void    tune_run_step(float torque[3], const float gyro[3], float dt);
void    tune_run_limit(uint8_t at_limit);
void    tune_run_calculate(void);
/** 1 = a new result, given once */
uint8_t tune_run_news(tune_news_t *n);

#endif /* TUNE_RUN_H */
