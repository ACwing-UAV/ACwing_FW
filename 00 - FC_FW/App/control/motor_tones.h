/**
 * @file  motor_tones.h
 * @brief Which tone the ESCs play with the motors, on the ground: what is wrong, or where the drone is.
 *
 *   MTN_SIREN   every 5 s   the app looks for the drone, or a flight ended without a link
 *   MTN_FALL    once        ARM refused
 *   MTN_FALL    every 10 s  a motor is faulty: that motor only, one after the other if more
 *   MTN_FALL    every 10 s  battery critical: all the motors
 *
 * One reason at a time, in this order. The pauses are long because the outputs refuse ARM for 0.5 s after MTN_FALL and for 4 s
 * after MTN_SIREN (dshot_out.h). Only a reason that refuses ARM anyway, or that the pilot must look at before arming, repeats:
 * a battery that is only low does not, the drone can still arm with it.
 *
 * Pure logic, for who knows that the drone is on the ground with the motors stopped (fc_tones.c). No HAL, no RTOS.
 */
#ifndef MOTOR_TONES_H
#define MOTOR_TONES_H

#include <stdint.h>

#define MTN_SIREN_MS  5000u
#define MTN_WARN_MS   10000u
#define MTN_GAP_MS    2000u      /**< between two tones with different reasons, unless a command asks for the second */

typedef enum { MTN_NONE = 0, MTN_FALL, MTN_SIREN } mtn_tone_t;

typedef struct {
    uint8_t find;                /**< the app looks for the drone                                    */
    uint8_t lost;                /**< a flight ended without a link, and there is still none         */
    uint8_t refused;             /**< ARM refused at this step                                       */
    uint8_t batt;                /**< battery critical or worse                                      */
    uint8_t motors;              /**< faulty motors, bit i = motor i + 1                             */
} mtn_in_t;

typedef struct {
    uint8_t  why;                /**< reason of the last tone, 0 = none yet                          */
    uint8_t  motor;              /**< the last faulty motor that had its tone                        */
    uint32_t ms;                 /**< when it was played                                             */
} mtn_t;

typedef struct { mtn_tone_t tone; uint8_t motor; uint8_t why; } mtn_out_t;    /**< motor 0 = all of them */

/** the tone to play now, or MTN_NONE */
mtn_out_t mtn_step(const mtn_t *m, const mtn_in_t *in, uint32_t now_ms);
/** the outputs took it. Not called: the same tone is asked again at the next step */
void      mtn_played(mtn_t *m, const mtn_out_t *o, uint32_t now_ms);

#endif /* MOTOR_TONES_H */
