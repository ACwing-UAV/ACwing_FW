/**
 * @file  motors.c
 * @brief The motor functions of a firmware without outputs (MOTORS_ENABLE = 0): nothing reaches a pin.
 */
#include "motors.h"

void motors_init(void) { }
void motors_arm(uint8_t armed) { (void)armed; }
void motors_set(const float duty[MOTORS_N]) { (void)duty; }
void motors_test(uint8_t motor, float duty) { (void)motor; (void)duty; }
uint8_t motors_tone(uint8_t motor, uint8_t tone) { (void)motor; (void)tone; return 0u; }
void motors_cut(void) { }
