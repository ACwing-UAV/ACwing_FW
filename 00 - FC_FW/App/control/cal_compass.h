/**
 * @file  cal_compass.h
 * @brief Fit of one compass: offset (hard iron) and scale of each axis from samples in every direction (HANDOVER_FW.md §10.4).
 *
 * One instance for each compass; calib_mgr.c feeds them with the same movement. Host-testable.
 */
#ifndef CAL_COMPASS_H
#define CAL_COMPASS_H

#include <stdint.h>

#define CC_SECTORS      36u              /**< 3 rings of 12: about the vertical, nose up / down, roll      */
#define CC_MIN_SAMPLES  150u
#define CC_KEEP         256u             /**< samples kept for the quality figure                          */

typedef struct { float hi[3], scale[3]; } cal_compass_t;    /**< uT body: m = scale * (raw - hi) */

typedef struct {
    double   N[6][6], b[6];
    uint32_t n;
    uint8_t  cov[5];                     /**< bit i = byte i >> 3, bit i & 7                                 */
    float    keep[CC_KEEP][3];
    uint16_t nkeep, kidx;
    uint8_t  interf, qual;               /**< %: spread of the corrected field; 100 - 10 x spread          */
} cal_compass_fit_t;

void    cc_start(cal_compass_fit_t *f);
/** raw: uT, body axes, without calibration; now: the calibration in effect, for the coverage */
void    cc_add(cal_compass_fit_t *f, const float raw[3], const cal_compass_t *now);
uint8_t cc_count(const uint8_t cov[5]);
uint8_t cc_ready(const cal_compass_fit_t *f);           /**< every sector seen, enough samples              */
int     cc_finish(cal_compass_fit_t *f, cal_compass_t *out);   /**< 0 = done; -1 = not an ellipsoid of the Earth field */

#endif /* CAL_COMPASS_H */
