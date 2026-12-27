/**
 * @file  motor_fault.h
 * @brief Is this motor really gone? Two witnesses: the telemetry of its ESC (spin_watch.h) and the torque of the control.
 *
 * A mixer that gives up a good motor is worse than the fault, and a telemetry wire can lie. When motor k stops, its part of the
 * thrust is missing on its arm. The control asks for a torque, and the drone does not turn as much as that torque should:
 *
 *     missing = torque - w' / gain                    w': angular acceleration, gain: what one unit of torque gives
 *     share_k = n / 2 * (missing / collective - what it was before) . (R_k, P_k)
 *
 * R, P: factors of motor_layout.h, R^2 + P^2 = 2. share_k = 1: all the thrust of motor k is missing; 0: none. A manoeuvre asks
 * for torque and gets its acceleration: nothing is missing.
 *
 *   gain                learned in flight, for each axis, while no motor is suspected. Until the drone has turned a little it is not
 *                       known, and the torque counts as it is
 *   what it was before  average of the last seconds, still while a motor is suspected: a battery out of the centre or a steady
 *                       wind ask for torque too
 *
 * A motor that the telemetry suspects, with share_k above MFT_SHARE for MFT_MS, is gone. The two witnesses must speak together: a
 * suspicion that the torque has not confirmed within MFT_WINDOW_MS (an ESC that has lost only its telemetry) is not looked at
 * again until it has gone away. The two motors of a coaxial arm have the same share: the telemetry says which one.
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef MOTOR_FAULT_H
#define MOTOR_FAULT_H

#include "motor_layout.h"

#define MFT_TAU       0.03f    /**< s, filter of torque and acceleration   */
#define MFT_TAU_MOTOR 0.03f    /**< s, a motor follows its command         */
#define MFT_TAU_REF   2.0f     /**< s, what it was before                  */
#define MFT_TAU_GAIN  10.0f    /**< s, memory of the gain                  */
#define MFT_LEARNED   2e-5f    /**< torque^2 x s: turned enough to know the gain */
#define MFT_SHARE     0.5f
#define MFT_MS        20u
#define MFT_WINDOW_MS 500u
#define MFT_MIN_COL   0.05f    /**< below this collective nothing is judged */

typedef struct {
    float    motor[2], torque[2];     /**< roll, pitch commanded: after the motors, after the filter */
    float    w[2], acc[2];            /**< rate filtered, its derivative                  */
    float    mean[2], xx[2], xy[2];   /**< regression acc = gain * (torque - mean)        */
    float    now[2], ref[2];          /**< missing torque / collective                    */
    uint8_t  have;
    uint16_t ms[ML_MOTORS_MAX];
    uint16_t age[ML_MOTORS_MAX];      /**< of the suspicion */
} mft_t;

typedef struct {
    const ml_layout_t *layout;        /**< the whole one                                       */
    uint8_t suspect;                  /**< bit i: the telemetry says that motor i + 1 is gone  */
    float   torque[2];                /**< roll, pitch commanded                               */
    float   w[2];                     /**< rad/s, roll, pitch rate measured                    */
    float   collective;               /**< commanded, in the unit of the whole layout          */
} mft_in_t;

void    mft_reset(mft_t *m);
/** every step in flight; bit i of the result: motor i + 1 is gone */
uint8_t mft_step(mft_t *m, const mft_in_t *in, uint32_t dt_ms);
/** missing torque / collective, less what it was before: k = 0 roll, 1 pitch */
float   mft_missing(const mft_t *m, int k);
/** how much of the thrust of motor i + 1 is missing */
float   mft_share(const mft_t *m, const ml_layout_t *l, uint8_t i);

#endif /* MOTOR_FAULT_H */
