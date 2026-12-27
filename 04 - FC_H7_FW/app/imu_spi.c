/**
 * @file  imu_spi.c
 * @brief Registers of the IMU over SPI (see imu_spi.h).
 */
#include "imu_spi.h"
#include <stddef.h>

#define REG_FIFO_STATUS1 0x1Bu

/* A sensor that is not there reads as 0xFF everywhere (pull-up on MISO) and SPI has no acknowledge. In the FIFO status that
 * would be 511 words: the loop would read empty bursts without a pause. Two bits of it are always 0 in a real sensor. */
static uint8_t nobody(uint8_t reg, const uint8_t *data, uint16_t len)
{
    return (uint8_t)(reg == REG_FIFO_STATUS1 && len == 2u && data[0] == 0xFFu && data[1] == 0xFFu);
}

int32_t imu_spi_read(const imu_spi_t *s, uint8_t reg, uint8_t *data, uint16_t len)
{
    if (!s->xfer || len == 0u || len > IMU_SPI_MAX) return -1;
    if (s->xfer((uint8_t)(reg | IMU_SPI_READ), NULL, data, len) != 0) return -1;
    return nobody(reg, data, len) ? -1 : 0;
}

static int32_t rd(void *h, uint8_t reg, uint8_t *data, uint16_t len) { return imu_spi_read(h, reg, data, len); }

static int32_t wr(void *h, uint8_t reg, const uint8_t *data, uint16_t len)
{
    const imu_spi_t *const s = h;
    if (!s->xfer || len == 0u || len > IMU_SPI_MAX) return -1;
    return s->xfer((uint8_t)(reg & ~IMU_SPI_READ), data, NULL, len);
}

void imu_spi_make_bus(sensor_bus_t *bus, imu_spi_t *s, bus_delay_fn delay_ms)
{
    bus->write = wr;
    bus->read = rd;
    bus->delay_ms = delay_ms;
    bus->handle = s;
}
