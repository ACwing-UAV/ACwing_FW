/**
 * @file  lps22df.h
 * @brief LPS22DF barometer on a direct bus (flight board: 7-bit address 0x5D, SA0 high).
 *
 * Behind the sensor hub of the IMU (STM32WB55 bench) the same part is configured by imu_lsm6dsv16x.c. Same settings here:
 *
 *   0x0F WHO_AM_I = 0xB4
 *   0x10 CTRL_REG1  ODR bits 6..3, averages bits 2..0
 *   0x11 CTRL_REG2  bit4 low-pass filter (ODR/4), bit3 block data update, bit2 software reset
 *   0x12 CTRL_REG3  bit0 address incremented in a burst
 *   0x27 STATUS     bit0 new pressure
 *   0x28 PRESS_OUT_XL ... 0x2A, i24 LE, 4096 LSB/hPa;  0x2B TEMP_OUT, i16 LE, 0.01 degC
 *
 * 50 Hz, 16 averages, low-pass filter on.
 */
#ifndef LPS22DF_H
#define LPS22DF_H

#include <stdint.h>
#include "sensor_bus.h"

#define LPS22DF_ADDR_7BIT     0x5Du
#define LPS22DF_WHO_AM_I_VAL  0xB4u
#define LPS22DF_REG_WHO_AM_I  0x0Fu
#define LPS22DF_REG_CTRL1     0x10u
#define LPS22DF_REG_CTRL2     0x11u
#define LPS22DF_REG_CTRL3     0x12u
#define LPS22DF_REG_STATUS    0x27u

#define LPS22DF_CTRL1_50HZ    0x2Au   /**< ODR 50 Hz, 16 averages       */
#define LPS22DF_CTRL2_RUN     0x18u   /**< low-pass filter, block update */
#define LPS22DF_CTRL2_RESET   0x04u
#define LPS22DF_CTRL3_INC     0x01u
#define LPS22DF_PA_MIN        26000.0f   /**< range of the part */
#define LPS22DF_PA_MAX        126000.0f

typedef struct { sensor_bus_t bus; } lps22df_t;

/** 0 = found and configured */
int32_t lps22df_init(lps22df_t *b, const sensor_bus_t *bus);
/** 1 = new sample, 0 = none, <0 bus error or a pressure out of the range of the part */
int32_t lps22df_poll(lps22df_t *b, float *pa, float *temp_c);

#endif /* LPS22DF_H */
