/**
 * @file  imu_lsm6dsv16x.h
 * @brief IMU library: gyro and accelerometer of an LSM6DSV16X or LSM6DSV32X, through the FIFO.
 *
 * Built on top of the official ST driver lsm6dsv16x-pid (third_party/), which provides register access; this library adds:
 *   - the complete configuration for this use case (FIFO, filters);
 *   - a parser for the FIFO read in a single burst, that returns the events in the temporal order they were written.
 * Compass and barometer are on another bus (iis2mdc.h, lps22df.h): their samples use the same event type.
 *
 * Dependencies: sensor_bus.h + lsm6dsv16x_reg.[ch]. No HAL, no RTOS.
 */
#ifndef IMU_LSM6DSV16X_H
#define IMU_LSM6DSV16X_H

#include <stdint.h>
#include <stddef.h>
#include "sensor_bus.h"
#include "lsm6dsv16x_reg.h"

#define IMU_FIFO_REG            LSM6DSV16X_FIFO_DATA_OUT_TAG   /**< 0x78 */
#define IMU_FIFO_WORD_BYTES     7u
#define IMU_FIFO_MAX_WORDS      48u     /**< burst buffer: 336 bytes */
typedef enum { IMU_ODR_960HZ = 0, IMU_ODR_1920HZ = 1 } imu_odr_t;

typedef struct {
    imu_odr_t odr;              /**< same ODR for gyro and acc                          */
    uint8_t   watermark_words;  /**< 4 = 2 gyro + 2 acc -> one interrupt every 2 samples */
    uint8_t   gy_lpf1_bw;       /**< lsm6dsv16x_filt_gy_lp1_bandwidth_t                */
    uint8_t   xl_lpf2_enable;
    uint8_t   xl_lpf2_bw;       /**< lsm6dsv16x_filt_xl_lp2_bandwidth_t                */
    uint8_t   xl_32g;           /**< 1: the part is the LSM6DSV32X, +-32 g. It has the same WHO_AM_I and the same
                                     registers, but every full-scale code of the accelerometer means twice as much */
} imu_config_t;


typedef enum {
    IMU_OK = 0, IMU_ERR_BUS = -1, IMU_ERR_ID = -2, IMU_ERR_ARG = -5
} imu_status_t;

typedef enum { IMU_EV_NONE = 0, IMU_EV_GYRO = 1, IMU_EV_ACC = 2, IMU_EV_MAG = 3, IMU_EV_BARO = 4 } imu_ev_type_t;

/** gyro full scale (ADR 0011 §2): 4000 dps, 140 mdps/LSB; a sample above IMU_GYRO_SAT_RADS on an axis is saturated */
#define IMU_GYRO_FS_DPS     4000.0f
#define IMU_GYRO_MDPS_LSB   140.0f
#define IMU_GYRO_SAT_RADS   (0.98f * IMU_GYRO_FS_DPS * 0.0174532925f)

/** accelerometer: full scale 16 g, 32 g on the LSM6DSV32X; near it a sample is saturated */
#define IMU_ACC_SAT_G       15.9f
#define IMU_ACC_SAT_32G     31.8f

typedef struct {
    uint8_t type;      /**< imu_ev_type_t                               */
    float   v[3];      /* gyro rad/s, acc g, mag uT (sensor frame);
                          baro: v[0] Pa, v[1] degC                      */
} imu_event_t;

typedef struct {
    uint32_t words, gyro, acc, empty, unknown;
} imu_parse_stats_t;

typedef struct {
    stmdev_ctx_t ctx;
    sensor_bus_t bus;
    float        odr_hz;            /**< nominal ODR trimmed by INTERNAL_FREQ_FINE (imu_odr_trimmed) */
    float        odr_nom_hz;        /**< nominal ODR (960 / 1920 Hz)                                 */
    int8_t       odr_fine;          /**< INTERNAL_FREQ_FINE read at start-up (0 if the read failed)   */
    float        g_per_lsb;         /**< accelerometer                                               */
} imu_t;

int32_t imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *cfg);

/** LSM6DSV16X INTERNAL_FREQ_FINE (0x4F): deviation of the real ODR from the typical one, 0.13 % per LSB, two's
 * complement (datasheet). The sensor runs on its own RC oscillator; the trimmed value seeds the sample period
 * from the first sample, before the measurement against the MCU clock (sample_clock.c, 2 s windows) takes over.
 * A value beyond +-10 % is not plausible for this part: the nominal ODR is kept. */
#define IMU_ODR_FINE_STEP   0.0013f
#define IMU_ODR_FINE_MAX    0.10f
static inline float imu_odr_trimmed(float nominal_hz, int8_t fine)
{
    const float k = IMU_ODR_FINE_STEP * (float)fine;
    return (k > IMU_ODR_FINE_MAX || k < -IMU_ODR_FINE_MAX) ? nominal_hz : nominal_hz * (1.0f + k);
}

/** Number of 7-byte words in the FIFO */
int32_t imu_fifo_level(imu_t *imu, uint16_t *words);

/** Temperature of the die, degC (256 LSB per degC from 25, both parts) */
int32_t imu_temperature(imu_t *imu, float *degc);

/** Blocking read via sensor_bus (for tests or when DMA is not used) */
int32_t imu_fifo_read_burst(imu_t *imu, uint8_t *raw, uint16_t words);

/** Decodes 'words' words read in a burst from IMU_FIFO_REG.
 * Returns the number of events written to ev (<= cap). Pure function of the data. */
size_t  imu_fifo_parse(imu_t *imu, const uint8_t *raw, uint16_t words,
                       imu_event_t *ev, size_t cap, imu_parse_stats_t *st);

#endif /* IMU_LSM6DSV16X_H */
