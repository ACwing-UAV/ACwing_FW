/**
 * @file  imu_spi.h
 * @brief The IMU driver of App/ (written for a register bus) on SPI: command byte, then the data, with CS low.
 *
 * No hardware here: the board gives one function for a whole transaction (bsp/spi_imu.c, bsp/spi_imu2.c), a test gives a simulated sensor.
 */
#ifndef IMU_SPI_H
#define IMU_SPI_H

#include <stdint.h>
#include "sensor_bus.h"

#define IMU_SPI_MAX    336u      /**< longest data: the FIFO burst of the driver, 48 words of 7 bytes */
#define IMU_SPI_READ   0x80u     /**< bit 7 of the command byte */

/** One transaction. One of wr and rd is NULL. 0 = done, else nothing in rd can be used. */
typedef int32_t (*imu_spi_xfer_fn)(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len);

typedef struct { imu_spi_xfer_fn xfer; } imu_spi_t;      /**< the wires of one IMU */

/** bus for imu_init(); s is kept by reference */
void imu_spi_make_bus(sensor_bus_t *bus, imu_spi_t *s, bus_delay_fn delay_ms);
int32_t imu_spi_read(const imu_spi_t *s, uint8_t reg, uint8_t *data, uint16_t len);

#endif /* IMU_SPI_H */
