/**
 * @file  pos_est.h
 * @brief Horizontal estimator outdoors: where the drone is and how fast it moves, from the GNSS and the IMU.
 *
 *   x = [ p  v  b ] on each of two axes, true north and west     m from the origin, m/s, m/s^2
 *   predict : world acceleration (attitude of the IEKF, gravity removed), 240 Hz, turned from the magnetic to the
 *             true north with the declination of the place
 *   GNSS    : position and velocity, 5 Hz, late by PE_GNSS_LATE_S plus the age of the solution
 *   flow    : velocity, when the optical flow measures
 *
 * The two axes have the same noise, so one covariance serves both. b takes what the accelerometer and a small tilt error
 * leave in the world acceleration.
 *
 * A solution is compared with the state of the moment it was taken (a short history) and the correction goes to the
 * present. One that does not fit is refused; when they go on disagreeing for PE_JUMP_S the estimate starts again from
 * the GNSS and `epoch` changes: who holds a point must move it by the same step.
 *
 * `ok` is what a navigation may use: accurate solutions, accepted lately. The origin is the place of the first accurate
 * solution; it does not move while `keep_origin`. No HAL, no RTOS.
 */
#ifndef POS_EST_H
#define POS_EST_H

#include <stdint.h>
#include "gnss_pvt.h"

/** From the measure to the solution on the bus. ASSUMED, from other firmwares with receivers of this kind (110 to 120 ms);
 *  to be measured on the first flights */
#define PE_GNSS_LATE_S  0.12f
/** accuracy (1 sigma) that makes a solution good, and the one that ends it: m, m/s */
#define PE_HACC_IN      3.0f
#define PE_HACC_OUT     5.0f
#define PE_SACC_IN      0.5f
#define PE_SACC_OUT     1.0f
#define PE_FIRST        5u       /**< good solutions in a row before the first use    */
#define PE_LOST_S       1.5f     /**< without an accepted solution: not usable        */
#define PE_JUMP_S       1.0f     /**< refused for so long: start again from the GNSS  */
#define PE_FAR_M        1000.0f  /**< disarmed: a new origin beyond this distance     */

#define PE_HIST         20u
#define PE_HIST_S       0.02f

typedef struct {
    float    p[2], v[2], b[2];                  /**< true north, west                                    */
    float    P[6];                              /**< pp pv pb vv vb bb, the same for both axes           */
    float    decl;                              /**< rad, + east; 0 before the first good solution       */
    /* origin */
    int32_t  lat0, lon0;
    float    m_lat, m_lon;                      /**< m per 1e-7 deg                                      */
    uint8_t  has_origin, running;
    /* history, the newest at `head` */
    struct { float p[2], v[2], u[2]; } h[PE_HIST];
    uint8_t  head;
    float    h_s;
    float    u[2];                              /**< the acceleration alone, summed: heading_watch.h     */
    /* solutions */
    uint8_t  good, n_good;                      /**< within the accuracy limits; in a row                */
    float    since_s, bad_s;                    /**< since the last accepted one; refused for            */
    uint16_t refused;                           /**< solutions refused since the start                   */
    uint8_t  epoch;                             /**< changes at every jump of p                          */
    float    z[2];                              /**< last solution, m from the origin (log)              */
    float    zv[2], zu[2];                      /**< its velocity, and u of its moment (heading_watch.h) */
    uint8_t  ok;
} pos_est_t;

void  pe_init(pos_est_t *e);
/** a: world acceleration without gravity, m/s^2, magnetic north and west */
void  pe_predict(pos_est_t *e, const float a[2], float dt);
/** a new solution; age_s: since its reception. keep_origin: in flight */
void  pe_gnss(pos_est_t *e, const gnss_pvt_t *s, float age_s, uint8_t keep_origin);
/** velocity of the optical flow, true north and west, m/s */
void  pe_flow(pos_est_t *e, const float v[2]);
/** 1 sigma of the position, m */
float pe_sigma(const pos_est_t *e);
/** a vector from the magnetic to the true north and west */
void  pe_to_true(const pos_est_t *e, const float m[2], float t[2]);

#endif /* POS_EST_H */
