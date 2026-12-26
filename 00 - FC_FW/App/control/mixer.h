/**
 * @file  mixer.h
 * @brief Mixer: collective + torques in normalised thrust -> motor duty (phase 3, ADR 0010 §1).
 *
 * The number of motors and their factors R, P, Y come from the motor layout (motor_layout.h). The quad X:
 *
 *              roll   pitch  yaw          roll + : right wing down -> left motors up
 *     M1 RR    -1     +1     +1           pitch +: nose down       -> rear motors up
 *     M2 FR    -1     -1     -1           yaw   +: counter-clockwise -> the CW propellers (M1, M4) up
 *     M3 RL    +1     +1     -1                   (their reaction torque turns the frame CCW)
 *     M4 FL    +1     -1     +1
 *
 * Per motor: t_i = T + roll*R_i + pitch*P_i + yaw*Y_i, in normalised thrust (thrust / maximum thrust at
 * V_ref = 4.2 V per cell). Saturation keeps the attitude first: roll/pitch are scaled only if they alone do not
 * fit, then yaw is scaled to the room left, then the collective is moved (down at full throttle, up at low
 * throttle: "airmode") so that every motor stays in [idle, mixer_ceiling()]. Then each t_i goes through the inverse thrust curve
 * f(u') = theta u'^2 + (1 - theta) u' and the battery compensation V_ref / V_cell, and is clipped to 0..1.
 *
 * Host-testable.
 */
#ifndef MIXER_H
#define MIXER_H

#include "motor_layout.h"
#include <stdint.h>

#define MIXER_MOTORS ML_MOTORS_MAX    /**< room for the largest layout */
#define MIXER_VREF   4.2f       /**< V per cell: the reference of the normalised thrust */

typedef struct {
    float idle;                 /**< normalised thrust of a motor at idle (armed)                    */
    float theta;                /**< thrust curve: 1 quadratic (default), 0 linear (param thrCurve)  */
    float max;                  /**< highest motor command at V_ref, 0..1 (param motorMax)           */
    const ml_layout_t *layout;  /**< NULL = quad X                                                   */
} mixer_cfg_t;

typedef struct {
    float   t[MIXER_MOTORS];    /**< normalised thrust per motor after the saturation               */
    float   duty[MIXER_MOTORS]; /**< PWM duty 0..1                                                  */
    float   collective;         /**< collective after the saturation                                */
    float   batt_k;             /**< battery compensation applied (V_ref / V_cell, 1 if unknown)     */
    uint8_t sat_rp, sat_yaw, sat_col; /**< roll/pitch scaled, yaw scaled, collective moved          */
} mixer_out_t;

/** highest normalised thrust of a motor now: the thrust curve at max / max(1, V_ref / V_cell). The limit of the motor
 *  command holds on a sagging pack too, and it is applied before the priorities: roll and pitch keep theirs at full
 *  throttle. v_cell = 0: not known */
float mixer_ceiling(const mixer_cfg_t *cfg, float v_cell);
/** inverse thrust curve: normalised thrust t (0..1) -> duty at V_ref */
float mixer_curve_inv(float t, float theta);

/** collective T and torques (roll, pitch, yaw) -> out; v_cell = 0: battery not known, no compensation */
void mixer_run(float collective, const float torque[3], float v_cell, const mixer_cfg_t *cfg, mixer_out_t *out);
/** thrust 0..1 of every motor of the layout, from a law with its own allocation (ctl_set_motor_thrust): only the thrust curve and the
 *  battery compensation, as mixer_run() applies them; no idle floor, no priorities */
void mixer_direct(const float *thrust, float v_cell, const mixer_cfg_t *cfg, mixer_out_t *out);

#endif /* MIXER_H */
