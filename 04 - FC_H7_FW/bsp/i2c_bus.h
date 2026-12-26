/**
 * @file  i2c_bus.h
 * @brief The three I2C buses at 400 kHz, polled registers: sensors of the board (I2C2) and the two Qwiic ports (I2C1, I2C4).
 *
 * One task for each bus, of low priority. Every transaction ends: 3 ms and 50 us for each byte at most. Nothing here may be
 * called by the flight loop.
 */
#ifndef I2C_BUS_H
#define I2C_BUS_H

#include <stdint.h>

typedef enum { I2C_BUS_SENS = 0, I2C_BUS_QWA, I2C_BUS_QWB, I2C_BUS_N } i2c_bus_t;

#define I2C_BUS_MAX 250u      /**< data bytes of a transaction */

/** Peripheral and pins from scratch. A device that holds the data line low (reset of the MCU in the middle of a read) is
 *  clocked until it lets go. The supply of the bus must be on. */
void i2c_bus_reset(i2c_bus_t b);
/** 0 = done; not 0: no answer, time-out or bus lost, nothing in d can be used. reg_size: 1 or 2 bytes, high byte first;
 *  0 in a read = no register number, the device sends its next bytes */
int32_t i2c_bus_read(i2c_bus_t b, uint8_t addr7, uint16_t reg, uint8_t reg_size, uint8_t *d, uint16_t len);
int32_t i2c_bus_write(i2c_bus_t b, uint8_t addr7, uint16_t reg, uint8_t reg_size, const uint8_t *d, uint16_t len);
/** 0 = a device acknowledges this address. No data: no register of the device changes. */
int32_t i2c_bus_ping(i2c_bus_t b, uint8_t addr7);

#endif /* I2C_BUS_H */
