/**
 * @file  i2c_sens.h
 * @brief I2C2 at 400 kHz: barometer and compass of the board, polled registers.
 *
 * For one task of low priority. A transaction takes 0.25 ms and always ends: every wait has a limit. Nothing here may be
 * called by the flight loop.
 */
#ifndef I2C_SENS_H
#define I2C_SENS_H

#include <stdint.h>

#define I2C_SENS_MAX 16u      /**< data bytes of a transaction */

/** Peripheral and pins from scratch. A sensor that holds the data line low (reset of the MCU in the middle of a read) is
 *  clocked until it lets go. */
void i2c_sens_reset(void);
/** 0 = done; not 0: no answer, time-out or bus lost, nothing in d can be used */
int32_t i2c_sens_read(uint8_t addr7, uint8_t reg, uint8_t *d, uint16_t len);
int32_t i2c_sens_write(uint8_t addr7, uint8_t reg, const uint8_t *d, uint16_t len);

#endif /* I2C_SENS_H */
