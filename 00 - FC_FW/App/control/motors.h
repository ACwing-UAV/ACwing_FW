/**
 * @file  motors.h
 * @brief Motor outputs: duty, arming, MOTOR_TEST.
 *
 * MOTORS_ENABLE = 1: 04 - FC_H7_FW/app/motor_out.c, over DShot. MOTORS_ENABLE = 0: the empty functions of motors.c.
 */
#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

/* -DMOTORS_ENABLE (gcc gives it the value 1) or -DMOTORS_ENABLE=1 turns the outputs on; -DMOTORS_ENABLE=0 or nothing
 * keeps them off. No #else here: it would turn an explicit -DMOTORS_ENABLE=0 into 1. */
#ifndef MOTORS_ENABLE
#define MOTORS_ENABLE    0        /**< 1 only with the ESCs connected (the CI also builds it with 1) */
#endif

/** Motor outputs of this board, one line each. How many of them have a motor, and which one, is the
 * motor layout (motor_select.h). Here `motor` and the index of duty[] are OUTPUTS. */
#ifndef MOTORS_N
#define MOTORS_N         4u
#endif
#define MOTORS_MAX       8u       /**< protocol limit */
#if MOTORS_N != 4u && MOTORS_N != 8u
#error "MOTORS_N must be 4 or 8 (one or two 4-in-1 ESCs)"
#endif

void motors_init(void);
void motors_arm(uint8_t armed);              /**< disarmed: duty forced to 0   */
void motors_set(const float duty[MOTORS_N]); /**< 0..1, saturated              */
/** MOTOR_TEST (props off, disarmed): motor 1..MOTORS_N at duty, the others off;
 * motor 0 = all off. Does nothing with MOTORS_ENABLE = 0. */
void motors_test(uint8_t motor, float duty);
/** A tone of the ESCs (motor_tones.h), disarmed: motor 1..MOTORS_N, 0 = all. 1 = it starts with the next frame. */
uint8_t motors_tone(uint8_t motor, uint8_t tone);
/** Pins low without the timers, for good: only before a reset (fault handler). */
void motors_cut(void);

#endif /* MOTORS_H */
