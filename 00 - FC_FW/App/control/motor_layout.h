/**
 * @file  motor_layout.h
 * @brief Motor layout (parameter `motorLayout`): how many motors, where they are, which output drives each one.
 *
 * One firmware for every layout. The mixer reads the factors of ml_layout_t; the output map (`motorOut1..8`) says on
 * which ESC output each motor is wired. The choice of the user: motor_select.h.
 *
 * Motor numbers (seen from above, CW = clockwise propeller):
 *   quad X   M1 rear right CW, M2 front right CCW, M3 rear left CCW, M4 front left CW (Betaflight)
 *   hexa X   M1 rear right CCW, M2 front right CCW, M3 rear left CW, M4 front left CW, M5 right CW, M6 left CCW (Betaflight)
 *   Y6       M1 rear CCW, M2 front right CW, M3 front left CW; M4, M5, M6 below them, opposite direction (Betaflight)
 *   X8       M1..M4 above as the quad X; M5..M8 below M1..M4, opposite direction (Betaflight)
 *   octo X   M1..M8 clockwise round the ring from the front right arm (22.5 deg from the nose), M1 CW, then alternate.
 *            NOT the Betaflight order: the default outputs keep the drone controllable when one ESC stops.
 *
 * Factors: sqrt(2) * position of the motor on a circle of radius 1, so that for every layout the sum of the squares is
 * the number of motors. A torque command is then the same fraction of the total thrust as on the quad X.
 *
 * Pure logic. No HAL, no RTOS.
 */
#ifndef MOTOR_LAYOUT_H
#define MOTOR_LAYOUT_H

#include <stdint.h>

#define ML_MOTORS_MAX 8u

/** also CAPS.frame */
enum { ML_QUAD_X = 0, ML_HEXA_X = 1, ML_OCTO_X = 2, ML_Y6 = 3, ML_X8 = 4, ML_COUNT };

typedef struct {
    uint8_t id, n;
    float   r[ML_MOTORS_MAX];      /**< roll +: right wing down                                     */
    float   p[ML_MOTORS_MAX];      /**< pitch +: nose down                                          */
    float   y[ML_MOTORS_MAX];      /**< yaw +: counter-clockwise, the CW propellers have +1         */
    uint8_t out[ML_MOTORS_MAX];    /**< default output of each motor: 1-4 = ESC A, 5-8 = ESC B      */
} ml_layout_t;

/** NULL: no such layout */
const ml_layout_t *ml_get(uint8_t id);

/** user[i] = output of motor i + 1; all 0 = the default map. 1 = every motor has its own output, 1..outputs.
 *  The entries above the number of motors are not looked at. */
uint8_t ml_map(const ml_layout_t *l, const uint8_t user[ML_MOTORS_MAX], uint8_t outputs, uint8_t out[ML_MOTORS_MAX]);

/** What is left of a layout without some of its motors, for mixer_left.h */
typedef struct {
    ml_layout_t layout;               /**< the motors left. Its factors give the torques of the whole layout for the same command */
    float       c[ML_MOTORS_MAX];     /**< collective of each one / the one of the whole layout. 0: stopped, it only brakes the yaw */
    uint8_t     out[ML_MOTORS_MAX];   /**< output of each one                                                      */
    uint8_t     motor[ML_MOTORS_MAX]; /**< its number in the whole layout, 1..n                                    */
    float       gain;                 /**< the largest c: the first motor at its limit                             */
    uint8_t     yaw;                  /**< 0: the heading is not controlled any more                               */
} ml_left_t;

/** lost: bit i = motor i + 1. 1 = the drone still flies on *left, level and at its height; 0 = it does not.
 *
 *  Every axis is controlled if the smallest set of thrusts that hovers without torque has every motor above ML_C_MIN.
 *  If it does not, the heading is given up: roll, pitch and height only (hexa X: the motor opposite to the lost one has to
 *  stop, the four left make no yaw torque in a hover). A quad cannot be kept level on three motors. */
uint8_t ml_without(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t lost, ml_left_t *left);

/** motors on ESC 0 (outputs 1-4) or 1 (outputs 5-8), bit i = motor i + 1 */
uint8_t ml_on_esc(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc);

/** ESC 0 or 1 is lost. 1 = the drone still flies on *left: four motors that hover with the same thrust and control every
 *  axis. 0 = it does not: quad, hexa, Y6, and an octo wired in another way. */
uint8_t ml_without_esc(const ml_layout_t *l, const uint8_t out[ML_MOTORS_MAX], uint8_t esc, ml_left_t *left);

#endif /* MOTOR_LAYOUT_H */
