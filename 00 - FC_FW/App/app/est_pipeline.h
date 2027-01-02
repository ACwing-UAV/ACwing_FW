/**
 * @file  est_pipeline.h
 * @brief Multi-rate estimation pipeline, WITHOUT any HAL or RTOS dependency.
 *
 * It receives the FIFO events in the order the sensor wrote them
 * (gyro, acc, mag) and decides by itself what to do and when:
 *
 *   gyro  (ODR)        : accumulate dtheta; every gyro_per_step samples -> step
 *   step  (960 Hz)     : IEKF propagation, accwin_rotate, ctrl_rate_step()
 *   every steps_per_acc: rotated acc mean -> acc update, ctrl_attitude_step(),
 *   steps (240 Hz)       telemetry callback
 *   mag (50 Hz)        : mag update (sample already de-duplicated by the driver)
 *
 * Before starting it runs the static calibration (calib.c): sigmaAcc/sigmaMag
 * are estimated on the windowed acc mean, i.e. exactly on the quantity that
 * later enters the update.
 *
 * Being pure, the same pipeline runs in the firmware and in the PC test.
 */
#ifndef EST_PIPELINE_H
#define EST_PIPELINE_H

#include <stdint.h>
#include <stddef.h>
#include "iekf.h"
#include "accwin.h"
#include "calib.h"
#include "imu_lsm6dsv16x.h"

/* rest: the stillness limits, and every 240 Hz gyro mean within EST_REST_BAND of the average (a hand is not that calm) */
#define EST_REST_S       1.0f
#define EST_REST_MAX_S   4.0f    /**< then the average starts again, with half the weight */
#define EST_REST_BAND    0.0087f /**< rad/s, 0.5 deg/s                                    */
#define EST_REST_SIGMA   3.5e-4f /**< rad/s, 0.02 deg/s: bias uncertainty after it        */

#define EST_F_RUNNING    0x01u
#define EST_F_MAG_NEW    0x02u
#define EST_F_ACC_GATED  0x04u
#define EST_F_MAG_GATED  0x08u
#define EST_F_STILL      0x20u   /**< stillness detector active */
/** The compass that gives the samples: the fields of est_config_t with the same names */
typedef struct {
    const float *map;                /**< 3x3 by rows, sensor -> body                */
    const float *hard_iron, *scale;
    float        latency_s, latency_std_s;
} est_compass_t;

typedef struct {
    uint8_t       gyro_per_step;     /**< 2 with ODR 1920 Hz, 1 with 960 Hz      */
    uint8_t       steps_per_acc;     /**< 4 -> acc update at 240 Hz             */
    uint16_t      calib_samples;     /**< mag samples while standing still     */
    float         calib_gyro_still;  /**< rad/s                                   */
    float         sigma_vec_min;
    float         sigma_acc_flight;  /**< see est_flight()                        */
    iekf_config_t ekf;               /**< sigma_acc/sigma_mag overwritten by calib */
    float         mag_map[9];        /**< LIS2MDL sensor -> body (LSM6DSV16X)  */
    float         mag_hard_iron[3];  /**< uT, body frame                          */
    float         mag_scale[3];      /* per-axis soft-iron scale (COMPASS calibration);
                                        0 = 1 (configs that do not set it)       */
    /** Age of the mag sample on arrival, set by the board: a sensor read every T gives an age
     * ~uniform in [0, T]: mean T/2, std T/sqrt(12), plus the way to the flight loop.
     * The mean is compensated by rotating the measurement forward with the gyro;
     * the random part enters as a variance proportional to |omega|^2. */
    float         mag_latency_s;
    float         mag_latency_std_s;
    /** Stillness detector: if |a| ~ nominal and |omega| small for still_time_s, an
     * external acceleration is physically implausible -> the accelerometer NIS
     * inflation is reset and the filter trusts it again at once (fast recovery
     * from a true attitude error). still_time_s = 0: disabled. */
    float         still_acc_tol;     /**< relative deviation of |a|, e.g. 0.02 */
    float         still_gyro_thr;    /**< rad/s, e.g. 3 deg/s                  */
    float         still_time_s;      /**< e.g. 0.3 s                           */
    /** 1: no magnetometer (bench board without a compass). The static calibration takes its samples from the
     *  accelerometer windows and calls "north" the direction in which the board points; the heading then drifts with the
     *  gyro. 0 (every board that flies): no start without the magnetometer. */
    uint8_t       no_mag;
} est_config_t;

/* ---- trace of the filter calls (parity test with MATLAB) ----
 * Every iekf_* call within an acc-update window is recorded with its EXACT
 * arguments. MATLAB replays it identically and compares state and covariance:
 * this checks the filter independently of accwin, mag latency, etc.
 * Encoding (little-endian, float32):
 *   'P' dtheta[3] h          propagation                     17 bytes
 *   'A' acc[3] trusted(u8)   accelerometer update            14 bytes
 *   'M' mag[3] extra_var     magnetometer update             17 bytes */
#define EST_TRACE_MAX   140u
#define EST_OP_PROP     0x50u   /**< 'P' */
#define EST_OP_ACC      0x41u   /**< 'A' */
#define EST_OP_MAG      0x4Du   /**< 'M' */
typedef struct {
    uint8_t  buf[EST_TRACE_MAX];
    uint16_t len;
    uint8_t  nops;
    uint8_t  overflow;
} est_trace_t;

typedef struct est_s est_t;
typedef void (*est_cb_t)(const est_t *e, void *user);

struct est_s {
    est_config_t cfg;
    iekf_t       f;
    calib_t      cal;
    accwin_t     win;
    uint8_t      running;
    /** 1: the accelerometer and magnetometer updates are skipped, the attitude propagates on the gyro only.
     *  Set by the flight core during a flip (ADR 0012), where neither measures the gravity or the field. The
     *  stillness detector, the acc window and the callbacks run as usual. */
    uint8_t      vector_hold;
    uint8_t      mag_hold;           /**< see est_mag_hold() */
    uint8_t      mag_turned;         /**< see est_align_mag() */
    float        mag_turn[2];        /**< cos, sin                                   */
    float        mag_gain;
    float        rest_sum[3];        /**< gyro at rest, for est_mag_hold()       */
    float        win_s;              /**< s, last acc window                     */
    uint16_t     rest_n;             /**< windows in rest_sum; 0 = it moves      */

    /** step accumulators */
    float    dth[3], gsum[3];
    uint8_t  k;
    uint32_t step;

    /** latest quantities (telemetry / calibration) */
    float    acc_mean[3], gyro_mean[3], mag[3];
    float    omega[3];                /**< last step gyro, bias removed          */
    float    gwin_sum[3];
    uint16_t gwin_n;
    uint8_t  have_acc_mean;
    uint8_t  flags;                  /**< EST_F_*, cleared after each callback */
    uint32_t t_us;                   /**< estimation time since RUN start; starts again after 71 min */
    float    t_rest;                 /**< us, the part below one                  */
    float    still_t;                /**< s, how long the board has been still */
    calib_result_t calres;

    uint8_t     trace_enable;
    est_trace_t trace;               /**< cleared after each on_state */
    uint32_t    win_count;           /**< acc windows since RUN start */

    est_cb_t on_state;               /**< 240 Hz, after the acc update */
    est_cb_t on_init;                /**< once, at end of calibration  */
    void    *user;
};

void est_init(est_t *e, const est_config_t *cfg, est_cb_t on_state, est_cb_t on_init, void *user);
/**
 * 1: the running filter ignores the magnetometer and the heading propagates on the gyro (indoors from ARM to DISARM,
 * HANDOVER_INDOOR F9). When it starts after EST_REST_S at rest the gyro bias is set from the mean gyro: a compass that
 * was turned by iron before the arming leaves up to 2.5 deg/s in the bias, and nothing would correct it any more.
 * The yaw covariance grows meanwhile, so the first samples after the hold set the heading again.
 * The bias step is not in the filter trace: record traces disarmed or outdoors.
 */
void est_mag_hold(est_t *e, uint8_t on);
/**
 * 1: armed. The accelerometer direction gets sigma_acc_flight on top of the noise of the calibration: in the air it is the
 * direction of the thrust, not the vertical. 0: the noise alone again. As for est_mag_hold(), the filter trace does not
 * contain this step.
 */
void est_flight(est_t *e, uint8_t on);
/** Another compass for the samples that follow. On cfg of a running filter: only together with est_align_mag() */
void est_set_compass(est_config_t *cfg, const est_compass_t *c);
/** From now on the samples are turned by yaw (rad) about z of the drone and multiplied by gain, so that they agree with the ones
 *  of the compass that the filter started with: its heading does not jump. Until the next est_init(). */
void est_align_mag(est_t *e, float yaw, float gain);
/** dt_sample: IMU sample period measured by the MCU (s) */
void est_process(est_t *e, const imu_event_t *ev, size_t n, float dt_sample);

#endif /* EST_PIPELINE_H */
