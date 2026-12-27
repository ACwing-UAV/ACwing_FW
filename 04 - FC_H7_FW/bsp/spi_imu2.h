/**
 * @file  spi_imu2.h
 * @brief The second IMU on SPI4: one transaction (command byte, then data) at 6.25 MHz, mode 3, without DMA and without waiting
 *        for another task.
 *
 * The 16 DMA streams of the board are all planned. The loop reads 4 FIFO words at a time, 37 us every 2 ms; the longest
 * transaction, 337 bytes, happens only after a pause and takes 0.43 ms.
 *
 * One caller only, the IMU task.
 */
#ifndef SPI_IMU2_H
#define SPI_IMU2_H

#include <stdint.h>

#define SPI_IMU2_MAX 336u                     /**< data bytes of one transaction */

/** Peripheral and pins from reset; also the recovery after an error */
void    spi_imu2_reset(void);
/** cmd, then len bytes from wr (or 0 if NULL) and into rd (if not NULL). 0 = done, else rd cannot be used. */
int32_t spi_imu2_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len);

#endif /* SPI_IMU2_H */
