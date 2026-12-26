/**
 * @file  with_motors.h
 * @brief The flight core of an image with MOTORS_ENABLE=1: it can arm, over DShot. In place of no_arm.h.
 *
 * For the BENCH, propellers off, and not for flight: this board does not measure the battery yet, has no barometer, no
 * compass and no distance sensor. ARM needs the bridge, a running attitude, a frame profile and, indoors, the ToF: so for
 * now only the outdoor rules let it arm. MOTOR_TEST needs only the bridge.
 */
#ifndef WITH_MOTORS_H
#define WITH_MOTORS_H

#include <stdint.h>
#include "fc_core.h"

/** Outputs and flight core. Before the first turn of the flight loop, in its task. */
void with_motors_init(uint8_t (*kill_take)(void), void (*on_event)(const fc_event_t *e));

#endif /* WITH_MOTORS_H */
