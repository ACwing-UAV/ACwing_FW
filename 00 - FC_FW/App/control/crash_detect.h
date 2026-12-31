/**
 * @file  crash_detect.h
 * @brief Crash and grab detection (HANDOVER_INDOOR F5): the drone does not follow the control any more, stop the motors.
 *
 * A false trigger in the air makes the drone fall, so a rule needs a condition that no recoverable flight meets,
 * held without a break (near the floor also the three together, see below):
 *
 *   CD_TILT     tilt above CD_TILT_DEG. ANGLE-type flight asks at most 45 deg.
 *   CD_BLOCKED  the attitude loop pushes (torque above CD_TORQUE) towards the wanted attitude, and the attitude stays
 *               more than CD_ERR_DEG away and does not turn back: something holds the drone. The torque alone is not enough: an off-centre
 *               battery or a steady wind needs torque too, with no attitude error. Not judged with the collective at the
 *               limit of the battery or of motorMax: the motors have no torque left to turn even a free drone.
 *               On the floor (floor_near.h, FN_CONTACT) the attitude may be right and the drone still be stuck: a propeller
 *               does not turn, the others push. Collective above CD_FLOOR_THR_K x hover and torque above CD_TORQUE,
 *               without leaving the floor. Only after it has been off the floor: before, it may just be a take-off with
 *               too little thrust.
 *   CD_SPIN     yaw rate above CD_SPIN_RATE, more than twice the fastest one a pilot can ask for: a motor or a
 *               propeller is lost. Not judged when the motors left do not control the heading (motor_layout.h ml_without()):
 *               the drone turns, and is level.
 *
 * Indoors the times are short: the drone is low, and the danger is the propellers. Outdoors they are long: aggressive
 * flight at the limits of the parameters with a low battery keeps a tilt above 70 deg for up to 0.9 s and recovers
 * (test_crash.c), and a stop high up is a fall. Near the floor (floor_near.h) the short times hold outdoors too.
 *
 * Near the floor, after a flight, one more count: 0.5 s of any of the three, whichever holds now; a break counts back. A drone
 * that bounces with a propeller blocked goes from one condition to the other, and none lasts (test_crash.c, Mech B1).
 *
 * Exempt: ACRO, flip, hand launch (the attitude is free). The times start from zero after them.
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef CRASH_DETECT_H
#define CRASH_DETECT_H

#include <stdint.h>

#define CD_TILT_DEG     70.0f
#define CD_TORQUE       0.10f    /**< normalised thrust per motor, roll / pitch, low-passed */
#define CD_TORQUE_TAU   0.050f   /**< s                                                     */
#define CD_ERR_DEG      15.0f
#define CD_STILL_RATE   1.0f     /**< rad/s towards the wanted attitude: a free drone turns back faster   */
#define CD_MIN_THR_K    0.3f     /**< CD_BLOCKED: collective above this x hover: not at idle on the floor */
#define CD_FLOOR_THR_K  1.05f    /**< on the floor: collective above this x hover, a free drone takes off  */
#define CD_SPIN_RATE    15.0f    /**< rad/s                                                 */

/* the condition must hold for this long, without a break */
#define CD_TILT_MS      400u     /**< indoors or near the floor, CD_TILT (HANDOVER_INDOOR test 11: motors off within 0.5 s) */
#define CD_INDOOR_MS    500u     /**< indoors or near the floor, the other rules                        */
#define CD_OUTDOOR_MS   1500u    /**< outdoors away from the floor, every rule                          */

/** the rule that fired; EVENT 47 arg = rule << 8 | value */
enum { CD_NONE = 0, CD_TILT = 1, CD_BLOCKED = 2, CD_SPIN = 3 };

typedef struct {
    uint8_t indoor;         /**< rules of the room (indoor_rules.h)                               */
    uint8_t floor;          /**< FN_* (floor_near.h)                                              */
    uint8_t exempt;         /**< ACRO, flip, hand launch                                          */
    uint8_t turns;          /**< the heading is not controlled any more                          */
    uint8_t flying;         /**< off the ground: CD_BLOCKED may be judged                         */
    float   q[4];           /**< attitude, body -> world                                          */
    float   roll, pitch;    /**< rad, attitude asked for                                          */
    float   torque[2];      /**< roll, pitch torque commanded, normalised thrust per motor        */
    float   w[3];           /**< rad/s, measured body rates                                       */
    float   thrust, hover;  /**< collective commanded, hover thrust                               */
    float   top;            /**< highest thrust of a motor now: battery and motorMax, mixer_ceiling()  */
} cd_in_t;

typedef struct {
    float    torque_lp[2];
    uint8_t  been_up;                        /**< in flight, it has been off the floor     */
    uint32_t tilt_ms, blocked_ms, spin_ms;   /**< the condition has held for                      */
    uint32_t near_ms;                        /**< near the floor: any of the three, breaks count back */
    float    tilt_deg, err_deg, yaw_rate;    /**< last values                                     */
} cd_t;

/** at arm and while disarmed */
void    cd_reset(cd_t *c);
/** every flight-core step while armed: CD_* rule that fired, CD_NONE otherwise */
uint8_t cd_step(cd_t *c, const cd_in_t *in, uint32_t dt_ms);
/** value of the rule for the event: tilt in deg, torque in %, yaw rate in rad/s */
uint8_t cd_value(const cd_t *c, uint8_t rule);

#endif /* CRASH_DETECT_H */
