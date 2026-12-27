/**
 * @file  imu_int.h
 * @brief INT1 of IMU1: time stamp of its rising edge, in CPU cycles, taken in the interrupt.
 */
#ifndef IMU_INT_H
#define IMU_INT_H

#include <stdint.h>

/** edge_isr: called in the interrupt (priority 5: FreeRTOS functions for interrupts are allowed) */
void     imu_int_init(void (*edge_isr)(void));
uint32_t imu_int_cycles(void);                /**< DWT->CYCCNT at the last edge */
uint32_t imu_int_count(void);                 /**< edges since the start; it stands still if INT1 is not wired */

/** the same for the second IMU. Its interrupts are counted from the start, so that a missing wire is seen before it is needed */
void     imu_int2_init(void (*edge_isr)(void));
uint32_t imu_int2_cycles(void);
uint32_t imu_int2_count(void);

#endif /* IMU_INT_H */
