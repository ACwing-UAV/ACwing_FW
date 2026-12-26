/**
 * @file  motors.h
 * @brief PWM for 4 brushed coreless motors (8520, 1S): duty, arming, MOTOR_TEST. Off unless MOTORS_ENABLE = 1.
 *
 * The STM32H743 has its own version of these functions, over DShot: 04 - FC_H7_FW/app/motor_out.c.
 *
 * The outputs are bound per board in bsp/motor_pwm.c: TIM2 CH1..CH4 on PA0..PA3 (bench and ACwing FC rev A),
 * 64 MHz timer clock, ARR = 1999 -> 32 kHz, 2000 levels.
 * The WB55 pins can NOT drive the motors: a power stage is required
 * (low-side logic-level N-MOSFET + freewheeling diode per motor), see
 * 03 - Docs/firmware/architecture.md. On the bench PA0..PA3 are A3, A2, D1, D0 of the Arduino connector.
 */
#ifndef MOTORS_H
#define MOTORS_H

#include <stdint.h>

/* -DMOTORS_ENABLE (gcc gives it the value 1) or -DMOTORS_ENABLE=1 turns the outputs on; -DMOTORS_ENABLE=0 or nothing
 * keeps them off. No #else here: it would turn an explicit -DMOTORS_ENABLE=0 into 1. */
#ifndef MOTORS_ENABLE
#define MOTORS_ENABLE    0        /**< 1 only with the power stage connected (the CI also builds it with 1) */
#endif
#define MOTORS_PWM_TOP   1999u

/** Motor outputs of this board, one PWM each (bsp/motor_pwm.c). How many of them have a motor, and which one, is the
 * motor layout (motor_select.h). Here `motor` and the index of duty[] are OUTPUTS.
 * A board with more outputs raises it and adds its channels in motor_pwm.c. */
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
/** Pins low without the timer, for good: only before a reset (bsp/fault.c). */
void motors_cut(void);

#endif /* MOTORS_H */
