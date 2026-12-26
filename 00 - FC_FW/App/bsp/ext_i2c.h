/**
 * @file  ext_i2c.h
 * @brief Binding of the expansion (Qwiic) devices to the buses of the board.
 *
 * STM32WB55 (ext_i2c.c): the HAL on I2C1. Every transaction takes the I2C lock of imu_i2c.c
 * (priority inheritance): on the bench the IMU shares the bus; on the ACwing
 * FC rev A the IMU is on SPI and the lock is uncontended.
 * STM32H743: app/qwiic_board.c of 04 - FC_H7_FW, two ports.
 */
#ifndef EXT_I2C_H
#define EXT_I2C_H

#include "ext_sens.h"

void ext_i2c_buses(ext_buses_t *b);      /**< fills every member; comes in as zeros */

#endif /* EXT_I2C_H */
