/**
 * @file  indoor_rules.h
 * @brief What is refused indoors (HANDOVER_INDOOR.md F11): arming without a working ToF, ACRO, hand launch, flip.
 *
 * Indoors = the parameter flightArea; "auto" means a drone without a GNSS board (the INDOOR model of CAPS).
 * The flight core keeps the answer of the arming until the disarm: a GNSS board found late, or a parameter changed
 * in flight, does not change the rules under the pilot.
 *
 * Pure functions. No HAL, no RTOS. Host-testable.
 */
#ifndef INDOOR_RULES_H
#define INDOOR_RULES_H

#include <stdint.h>

/** parameter flightArea (34) */
enum { INDR_AREA_AUTO = 0, INDR_AREA_INDOOR = 1, INDR_AREA_OUTDOOR = 2 };

/** 1 = the indoor rules apply. sensors: CAPS bits */
uint8_t indr_active(float area, uint16_t sensors);

/** PV2_R_NONE, or why the drone may not arm. tof_ok: ToF fitted, and it measures the height or sees the floor */
uint8_t indr_arm_refusal(uint8_t indoor, uint8_t mode, uint8_t tof_ok);
/** PV2_R_NONE, or PV2_R_INDOOR for ACRO */
uint8_t indr_mode_refusal(uint8_t indoor, uint8_t mode);
/** PV2_R_NONE, or PV2_R_INDOOR: hand launch and flip */
uint8_t indr_stunt_refusal(uint8_t indoor);

#endif /* INDOOR_RULES_H */
