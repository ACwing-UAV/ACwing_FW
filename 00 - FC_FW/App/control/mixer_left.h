/**
 * @file  mixer_left.h
 * @brief Mixer for the motors left after a fault (ml_left_t, motor_layout.h).
 *
 * As mixer.h, with one difference: in a hover the motors left do not carry the same thrust, so each one has its own part of
 * the collective:
 *
 *     t_i = T * c_i + roll * R_i + pitch * P_i + yaw * Y_i ,      idle <= t_i <= mixer_ceiling()
 *
 * Same priorities: roll and pitch, then yaw, then the collective. Each one is cut only as much as needed so that some
 * collective T still keeps every motor in its limits. A motor with c_i = 0 is stopped, and turns only to brake the yaw.
 *
 * Host-testable.
 */
#ifndef MIXER_LEFT_H
#define MIXER_LEFT_H

#include "mixer.h"

/** collective and torque: the ones for the whole layout. cfg->layout is not looked at */
void mixer_run_left(float collective, const float torque[3], float v_cell, const mixer_cfg_t *cfg, const ml_left_t *left, mixer_out_t *out);

#endif /* MIXER_LEFT_H */
