/**
 * @file  compass_sel.h
 * @brief Which compass gives the heading: the one of the flight controller or the one of the GPS board (ADR 0019).
 *
 * The two are never averaged. One feeds the estimator; the other one is compared with it.
 *
 *   disarmed  the preferred one (compassPrimary) if it measures. One that is calibrated comes before one that is not. A
 *             change starts the estimator again, so the heading is the one of the new compass.
 *   armed     no change while the one in use measures. When it is silent for CSEL_LOST_MS:
 *             - the other one, if it is calibrated and agreed until then, turned and scaled by the last difference: the
 *               heading does not jump;
 *             - else none: the heading goes on with the gyro. Near a loaded ESC the compass of the flight controller can be
 *               wrong by tens of uT, more than the field that gives the north: a wrong compass is worse than none.
 *             The first compass comes back in flight only from "none"; after a change to the other one, at the disarm.
 *
 * Pure: no HAL, no RTOS, no clock. One instance, in the flight loop. Tests: Tests/host/test_compass.c.
 */
#ifndef COMPASS_SEL_H
#define COMPASS_SEL_H

#include <stdint.h>
#include "calib_mgr.h"

enum { CSEL_FC = 0, CSEL_GPS = 1, CSEL_N = 2, CSEL_NONE = 2 };

#define CSEL_LOST_MS     500u     /**< no sample for this long: lost                                              */
#define CSEL_STEADY_MS   1000u    /**< samples without a gap for this long: it may be chosen                      */
#define CSEL_DEAD_UT     1.0f     /**< uT: a smaller field is no measurement (a sensor that answers zeros)              */
#define CSEL_PAIR_MS     30u      /**< oldest sample of the flight controller that is compared with one of the GPS   */
#define CSEL_CMP_MIN     100u     /**< compared samples before the comparison counts, 2 s                        */
#define CSEL_CMP_GAIN    0.02f    /**< low-pass of the comparison at 50 Hz: 1 s                                  */
#define CSEL_SPIN_RADS   1.0f     /**< faster than this the samples are not compared: they are up to 30 ms apart      */
#define CSEL_AGREE_DEG   12.0f    /**< the headings agree below this                                              */
#define CSEL_DIFFER_DEG  15.0f    /**< and differ above this                                                       */
#define CSEL_GAIN_MAX    1.25f    /**< largest ratio of the two field strengths                                     */
#define CSEL_HORIZ_MIN   5.0f     /**< uT: less horizontal field than this gives no heading                          */

typedef enum {
    CSEL_KEEP = 0,
    CSEL_RESTART,                 /**< disarmed: another source, the estimator must start again                  */
    CSEL_FALLBACK,                /**< armed: now the other compass, with csel_align()                              */
    CSEL_LOST,                    /**< armed: no compass, gyro only                                                 */
    CSEL_BACK                     /**< armed: the lost one measures again                                        */
} csel_act_t;

typedef struct {
    const float  *map;            /**< 3x3 by rows, sensor -> body                                                */
    cal_compass_t cal;
    uint8_t       calibrated;
    uint8_t       seen, fresh;    /**< ever; a new sample since csel_take_fresh()                                  */
    float         raw[3], m[3];   /**< uT, body: without and with the calibration                                  */
    uint32_t      last, since;    /**< ms: last sample; first one after a gap                                    */
} csel_dev_t;

typedef struct {
    csel_dev_t d[CSEL_N];
    uint8_t    src;               /**< CSEL_*: the one that feeds the estimator                                    */
    uint8_t    was;               /**< the one lost in flight, while src is CSEL_NONE                              */
    uint8_t    aligned;           /**< src is turned by yaw and scaled by gain                                     */
    float      yaw, gain;
    uint8_t    optional;          /**< the board can go without a compass                                          */
    /* comparison, low-pass of: cos and sin of the angle from the FC to the GPS compass times the two horizontal fields;
     * the two field strengths */
    float      cc, ss, n[CSEL_N];
    uint16_t   count;
    uint8_t    agree;
} csel_t;

/** fc_map, gps_map: kept by reference. no_fc: the board has no compass of its own and can start without one */
void csel_init(csel_t *c, const float *fc_map, const float *gps_map, uint8_t no_fc);
/** also the comparison starts again */
void csel_set_cal(csel_t *c, unsigned which, const cal_compass_t *cal, uint8_t calibrated);
/** a new sample, uT, axes of the sensor */
void csel_sample(csel_t *c, unsigned which, const float sensor[3], uint32_t now_ms);
/** After a sample of the GPS compass. The two are compared in the plane of the board: what makes them differ (mounting,
 *  iron of the drone) turns with the drone. spin: rad/s */
void csel_compare(csel_t *c, float spin, uint32_t now_ms);
/** once per service. gps_first: compassPrimary; armed: see above */
csel_act_t csel_step(csel_t *c, uint8_t gps_first, uint8_t armed, uint32_t now_ms);

uint8_t csel_measures(const csel_t *c, unsigned which, uint32_t now_ms);       /**< a sample in the last CSEL_LOST_MS */
/** 1 and the angle from the FC to the GPS compass, degrees to the left (about z of the drone); 0 = not compared yet */
uint8_t csel_diff_deg(const csel_t *c, float *deg);
uint8_t csel_differ(const csel_t *c);                  /**< compared, and they do not agree                             */

#endif /* COMPASS_SEL_H */
