/**
 * @file  ext_i2c.c
 * @brief HAL binding of the Qwiic devices (see ext_i2c.h).
 */
#include "ext_i2c.h"
#include "flow_bridge.h"
#include "iis2mdc.h"
#include "m10.h"
#include "teseo.h"
#include "imu_i2c.h"
#include "cmsis_os2.h"
#include "main.h"

#define EXT_I2C_TIMEOUT_MS 3u

static int32_t xfer(void *h, uint16_t reg, uint16_t regsz, uint8_t *d, uint16_t len, int write)
{
    const uint16_t a8 = (uint16_t)((uintptr_t)h << 1);
    if (imu_i2c_lock()) return -1;
    const HAL_StatusTypeDef st = write
        ? HAL_I2C_Mem_Write(imu_i2c_handle(), a8, reg, regsz, d, len, EXT_I2C_TIMEOUT_MS)
        : HAL_I2C_Mem_Read (imu_i2c_handle(), a8, reg, regsz, d, len, EXT_I2C_TIMEOUT_MS);
    imu_i2c_unlock();
    return st == HAL_OK ? 0 : -1;
}

static int32_t wr16(void *h, uint16_t reg, const uint8_t *d, uint16_t n) { return xfer(h, reg, I2C_MEMADD_SIZE_16BIT, (uint8_t *)d, n, 1); }
static int32_t rd16(void *h, uint16_t reg, uint8_t *d, uint16_t n)       { return xfer(h, reg, I2C_MEMADD_SIZE_16BIT, d, n, 0); }
static int32_t wr8(void *h, uint8_t reg, const uint8_t *d, uint16_t n)   { return xfer(h, reg, I2C_MEMADD_SIZE_8BIT, (uint8_t *)d, n, 1); }
static int32_t rd8(void *h, uint8_t reg, uint8_t *d, uint16_t n)         { return xfer(h, reg, I2C_MEMADD_SIZE_8BIT, d, n, 0); }
static int32_t recv(void *h, uint8_t *d, uint16_t n)
{
    if (imu_i2c_lock()) return -1;
    const HAL_StatusTypeDef st = HAL_I2C_Master_Receive(imu_i2c_handle(), (uint16_t)((uintptr_t)h << 1), d, n, EXT_I2C_TIMEOUT_MS);
    imu_i2c_unlock();
    return st == HAL_OK ? 0 : -1;
}
static void    dly(uint32_t ms) { osDelay(ms); }

static sensor_bus_t bus8(uint8_t addr7)
{
    return (sensor_bus_t){ .write = wr8, .read = rd8, .delay_ms = dly, .handle = (void *)(uintptr_t)addr7 };
}

void ext_i2c_buses(ext_buses_t *b)
{
    b->tof  = (vl53_bus_t){ .write = wr16, .read = rd16, .delay_ms = dly, .handle = (void *)(uintptr_t)VL53L1X_ADDR_7BIT };
    b->flow = bus8(FLOW_BRIDGE_ADDR_7BIT);
    b->gnss = bus8(M10_ADDR_7BIT);                    /* 8-bit registers: 0xFD / 0xFE / 0xFF */
    b->teseo = bus8(TESEO_ADDR_7BIT);
    b->teseo.recv = recv;
    b->mag  = bus8(IIS2MDC_ADDR_7BIT);
}
