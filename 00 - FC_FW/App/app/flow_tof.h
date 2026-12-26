/**
 * @file  flow_tof.h
 * @brief ToF and optical-flow samples of the ExtTask (ext_take) in the flight loop: the height goes to the altitude
 *        filter, the flow becomes a ground speed in body axes.
 *
 * The flow is usable above the PMW3901 minimum height only, and the height above the floor comes from the ToF: no
 * valid ToF = no height = flow not usable. Silence of more than FTOF_SILENT_MS clears the values. No HAL, no RTOS.
 */
#ifndef FLOW_TOF_H
#define FLOW_TOF_H

#include <stdint.h>
#include "alt_est.h"
#include "ext_sens.h"

#define FTOF_SILENT_MS 200u

/** PMW3901, rad per count. The datasheet does not give it. Field of view 42 deg on 35 px and 0.1 px per count (measured
 *  by Bitcraze, Crazyflie firmware): 0.00205. PX4 has 0.0026, INAV 0.0017, ArduPilot 0.00126: the parameter flowScale
 *  corrects it for the lens at hand (true distance / measured distance) */
#define FTOF_RAD_PER_COUNT 0.00205f

typedef struct {
    float    v[2];           /**< m/s, x forward, y left, low-pass; 0 when not usable */
    float    dist[2];        /**< m, sum of the movement seen, not filtered (bench: slide the drone and compare) */
    uint32_t flow_ms;        /**< last frame from the bridge                          */
    uint32_t tof_ms;
    uint16_t tof_mm;         /**< raw, 0xFFFF n/a                                     */
    uint8_t  flow_q;         /**< 0..100, 0xFF n/a (no flow sensor)                   */
    uint8_t  flow_ok;        /**< bridge alive and PMW3901 OK                         */
    uint8_t  flow_usable;    /**< above the PMW3901 minimum height                    */
} flow_tof_t;

void ftof_init(flow_tof_t *f);
/** one sample of the queue (other kinds are ignored); omega: body rates (rad/s), cos_tilt: R33 of the attitude */
void ftof_sample(flow_tof_t *f, alt_est_t *alt, const ext_sample_t *x, uint32_t now_ms, float cos_tilt, const float omega[3]);
/** after the samples, at every service: clears what has gone silent */
void ftof_silence(flow_tof_t *f, uint32_t now_ms);

#endif /* FLOW_TOF_H */
