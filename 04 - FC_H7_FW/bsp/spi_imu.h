/**
 * @file  spi_imu.h
 * @brief IMU1 on SPI1 (the second IMU: spi_imu2.h): one transaction (command byte, then data) at 6.25 MHz, mode 3.
 *
 * Up to 15 data bytes fit the FIFO of the SPI and are polled: at most 21 us, less than a task switch would be worth.
 * Longer ones (the FIFO of the IMU) use DMA2 streams 0 and 1 through buffers in the D2 memory, which is not cached and
 * which the DMA can reach, unlike the DTCM where the variables of the callers are. Every wait has a limit.
 *
 * One caller only, the IMU task. No RTOS here: the waiting is given by the caller.
 */
#ifndef SPI_IMU_H
#define SPI_IMU_H

#include <stdint.h>

#define SPI_IMU_MAX 336u                      /**< data bytes of one transaction */

typedef struct {
    void    (*start)(void);                   /**< before a DMA transfer: forget an old done_isr */
    void    (*done_isr)(void);                /**< interrupt (priority 6): the DMA has finished, or failed */
    uint8_t (*wait)(uint32_t timeout_ms);     /**< sleeps until done_isr; 0 = time-out */
} spi_imu_wait_t;

/** Peripheral, DMA and pins from reset; also the recovery after an error */
void    spi_imu_reset(const spi_imu_wait_t *w);
/** cmd, then len bytes from wr (or 0 if NULL) and into rd (if not NULL). 0 = done, else rd is not written. */
int32_t spi_imu_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len);

#endif /* SPI_IMU_H */
