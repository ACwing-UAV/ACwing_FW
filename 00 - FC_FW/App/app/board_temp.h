/**
 * @file  board_temp.h
 * @brief Temperatures of the IMUs and of the barometer, and the drift of the barometer with its own temperature.
 *
 * The LPS22DF drifts by up to +-0.45 Pa/degC (data sheet): about 0.7 m over 20 degC of warm-up. The sign and the size
 * belong to the single part, so there is no value good for every board: `baroTempCo` is measured on each one
 * (acwing-tools baro-temp, 03 - Docs/firmware/sensors.md) and is 0 until then.
 *
 * The correction starts from 0 at the first sample and adds only the steps of temperature: a new coefficient never makes
 * the height jump. Pure logic, called by flight_loop.c. Host-testable.
 */
#ifndef BOARD_TEMP_H
#define BOARD_TEMP_H

#include <stdint.h>

#define BTEMP_MIN_C  (-40.0f)      /**< range of the sensors: a value outside is an error */
#define BTEMP_MAX_C  85.0f

typedef struct {
    float   imu[2];                /**< degC, first and second IMU; NAN = not known  */
    float   baro;                  /**< degC; NAN = not known                        */
    float   raw_pa;                /**< last pressure as the sensor gave it; 0 = none */
    float   corr_pa;               /**< drift taken away from it                     */
} btemp_t;

void  btemp_init(btemp_t *t);
/** a sample of the barometer; co in Pa/degC. Returns the pressure without the drift */
float btemp_baro(btemp_t *t, float pa, float degc, float co);
/** which: 0 = first IMU, 1 = second; ok 0 = the read failed */
void  btemp_imu(btemp_t *t, uint8_t which, uint8_t ok, float degc);
/** temperature shown by the app: the first IMU, else the barometer, else 0 */
float btemp_shown(const btemp_t *t);

#endif /* BOARD_TEMP_H */
