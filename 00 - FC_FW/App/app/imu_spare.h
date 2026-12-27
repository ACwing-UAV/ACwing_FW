/**
 * @file  imu_spare.h
 * @brief A second IMU on the board: is it measuring, does it agree with the first, when does it take over.
 *
 * The first IMU flies. The second is a spare, never averaged with it: the mean of a good and a bad sensor is bad.
 *
 * - Takeover: only armed, when the first gives no gyro for ISP_SILENT_MS or repeats exactly the same sample
 *   ISP_FROZEN times (a real sensor has noise), and the spare measures. There is no way back in the same run: a sensor that
 *   stopped once is not trusted, and ARM is refused until the restart.
 * - Comparison: means over ISP_WINDOW_MS, in the axes of the body, after the calibration of the first. The samples of the two
 *   are not simultaneous. Not while both turn fast: there the scale errors are larger than the limits.
 * - A sensor that repeats the same sample counts as one that disagrees.
 * - With two sensors nobody can say which one is wrong: on the ground no ARM, in flight only a warning.
 * - The difference is learnt while they agree, and added to the samples of the spare: the attitude, the learnt gyro bias and the
 *   calibrations of the first go on without a step.
 *
 * Pure logic, called by flight_loop.c. Host-testable.
 */
#ifndef IMU_SPARE_H
#define IMU_SPARE_H

#include <stdint.h>

#define ISP_SILENT_MS     10u      /**< less than the 50 ms after which the motors stop (imu_watch.h, ctrl_loop.c)   */
#define ISP_FROZEN        24u      /**< equal samples of gyro and accelerometer in a row: 25 ms at 960 Hz            */
#define ISP_DOWN_MS       50u      /**< no gyro from the spare: it does not measure                                  */
#define ISP_WINDOW_MS     100u
#define ISP_WINDOWS       5u       /**< windows in a row to say that they disagree, or agree again after it          */
#define ISP_LEARN         50u      /**< windows of the mean of the difference: about 5 s                             */
#define ISP_FAST_RADS     2.0f     /**< the slower of the two turns faster: no comparison                            */
/* limits: offsets of the two parts and stress of the soldering stay well below them. In flight the vibration adds to them */
#define ISP_GYRO_RADS     0.087f   /**< 5 deg/s                                                                      */
#define ISP_ACC_G         0.15f
#define ISP_ACC_AIR_G     0.40f
#define ISP_AIR_GYRO      2.0f     /**< the limit of the gyro is so many times larger                                */

/** value of the CHECKS item IMU, and of fsh_est_t.imu_note */
#define ISP_NOTE_NO_SPARE 1u       /**< WARN: the spare does not measure                                             */
#define ISP_NOTE_DIFFER   2u       /**< FAIL: the two do not agree                                                   */
#define ISP_NOTE_USED     4u       /**< FAIL: the first stopped in flight, restart needed                            */

typedef struct {
    float    sum[2][3];            /**< gyro rad/s, accelerometer g: this window                                    */
    uint16_t n[2];
    float    last[2][3];
    uint16_t same[2];              /**< equal samples in a row                                                      */
    uint32_t ms;                   /**< last gyro sample                                                            */
} isp_src_t;

typedef struct {
    isp_src_t src[2];              /**< 0 = first, 1 = spare                                                        */
    float     add[2][3];           /**< spare + add = first                                                         */
    uint32_t  window_ms;
    uint16_t  learnt;              /**< windows in add, at most ISP_LEARN                                           */
    uint8_t   run;                 /**< windows in a row against 'differ'                                           */
    uint8_t   have;                /**< the board has a spare                                                       */
    uint8_t   up, differ, flying, used;
} isp_t;

void    isp_init(isp_t *s, uint8_t have, uint8_t up, uint32_t now_ms);
/** a sample in the axes of the body, the first one after its calibration; kind 0 = gyro, 1 = accelerometer */
void    isp_sample(isp_t *s, uint8_t src, uint8_t kind, const float v[3], uint32_t now_ms);
/** a new calibration of the first IMU, or a restart of one of the two: the difference is learnt again */
void    isp_forget(isp_t *s);
/** a sample of the spare as the first one would give it */
void    isp_correct(const isp_t *s, uint8_t kind, float v[3]);

/** every turn of the loop. Returns the news: argument of EVENT IMU_SPARE, 0 = none */
uint8_t isp_step(isp_t *s, uint32_t now_ms, uint8_t armed);
/** armed, and the first one is dead or frozen: the spare flies if it has samples */
uint8_t isp_wanted(const isp_t *s, uint32_t now_ms, uint8_t armed);
void    isp_take(isp_t *s);
/** the spare stopped too: the loop goes back to restarting the first */
void    isp_leave(isp_t *s);
uint8_t isp_note(const isp_t *s);

#endif /* IMU_SPARE_H */
