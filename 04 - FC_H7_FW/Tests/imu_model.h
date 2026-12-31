/**
 * @file  imu_model.h
 * @brief LSM6DSV16X (and the LSM6DSV32X as second IMU) for the host tests, seen from the SPI bytes: command byte, registers, FIFO in stream mode, INT1.
 *
 * Only what the driver uses. The gyroscope and accelerometer values are given by the test, in the axes of the sensor.
 */
#ifndef IMU_MODEL_H
#define IMU_MODEL_H

#include <stdint.h>

typedef enum { M_OK = 0, M_UNPLUGGED, M_WRONG_ID, M_BUS_ERROR, M_SILENT } imu_model_fault_t;

typedef struct {
    double   us;                       /**< simulated time                                      */
    double   odr_hz;                   /**< real rate, not the nominal one                       */
    float    gyro_dps[3], acc_g[3], temp_c;
    imu_model_fault_t fault;
    uint8_t  on;                       /**< second IMU: 0 = the board has none                  */
    uint8_t  noise;                    /**< +-1 LSB: a real sensor never repeats itself for long */
    uint8_t  stuck;                    /**< repeats the last sample, noise and all               */
    uint8_t  no_int1;                  /**< INT1 not wired                                      */
    uint32_t fail_every;               /**< one transaction in n fails; 0 = never                */
    /* results */
    uint32_t edges;
    double   edge_us;
    uint32_t transactions, bad_bytes;  /**< writes that the sensor would not understand         */
} imu_model_t;

extern imu_model_t g_m, g_m2;           /* the time is the one of g_m */

void    imu_model_power_on(void);                    /**< registers and FIFO as after a power-on */
uint8_t  imu_model_ctrl8(void);                                    /**< register of the first IMU: filter and full scale */
void    imu_model_run(double us);                    /**< time passes                            */
int32_t imu_model_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len);
uint8_t imu_model_reg(uint8_t reg);
void    imu_model2_power_on(void);
int32_t imu_model2_xfer(uint8_t cmd, const uint8_t *wr, uint8_t *rd, uint16_t len);
uint8_t imu_model2_reg(uint8_t reg);

#endif /* IMU_MODEL_H */
