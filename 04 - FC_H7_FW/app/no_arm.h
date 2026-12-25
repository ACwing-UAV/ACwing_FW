/**
 * @file  no_arm.h
 * @brief This firmware must not arm: the flight core runs with permanent reasons to refuse, and is checked every turn.
 *
 *   1. MOTORS_ENABLE must be 0: no motor output is compiled (error below), and make check looks for one in the image;
 *   2. the flight core is told that the battery has failed and that a calibration is in progress: each one alone refuses
 *      every arming. The AppTask writes the same two facts from the real checks: they are written again at every turn;
 *   3. board_refusal, which nobody else can change, refuses ARM, LAUNCH, TAKEOFF and MOTOR_TEST: MOTORS_DISABLED, the
 *      reason that the app shows. The callbacks to the motors are not given;
 *   4. no_arm_ok() after every turn of the loop; 0 = the caller stops the firmware.
 *
 * Remove all of it on purpose, in one change, when the motors come. Host test with the real flight core: Tests/test_imu.c.
 */
#ifndef NO_ARM_H
#define NO_ARM_H

#include <stdint.h>
#include "fc_core.h"

#if defined(MOTORS_ENABLE) && MOTORS_ENABLE != 0
#error "This firmware must not drive motors: MOTORS_ENABLE=0"
#endif

/** fc_init() with the refusals in place. Before the first turn of the flight loop. kill_take, on_event: as in fc_config_t */
void    no_arm_init(uint8_t (*kill_take)(void), void (*on_event)(const fc_event_t *e));
/** Refusals written again; 1 = disarmed. Same task as the flight loop. */
uint8_t no_arm_ok(void);

#endif /* NO_ARM_H */
