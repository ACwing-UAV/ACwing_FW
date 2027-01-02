/**
 * @file  guided.h
 * @brief Guided mode (ADR 0033): the drone moves by itself by so many metres and turns by so many degrees, one order at a time.
 *
 * The position is the one of the GNSS, or the sum of the measured velocity (optical flow): it drifts, a few cm per metre. Each
 * order starts from the goal of the one before, not from where the drone is: the errors of the single moves do not add up.
 *
 * A point runs straight to the goal, speeds up and brakes; the drone follows it. The law is told its acceleration: when it had
 * to find it by itself, the integrator of the velocity loop paid it back with an overshoot of 0.2 to 0.4 m (sitl).
 * The height is not here: fc_guided.c holds it, this only waits until it is reached.
 *
 * World: x north, y west, m. Heading frame: x forward, y left. Turn: + counter-clockwise, to the left.
 * Pure functions. No HAL, no RTOS. Host-testable.
 */
#ifndef GUIDED_H
#define GUIDED_H

#include <stdint.h>

#define GD_V_MIN      0.1f      /**< m/s, slowest order                                         */
#define GD_V_DEFAULT  0.5f
#define GD_TURN_MAX   720.0f    /**< deg, largest turn of one order                             */
#define GD_KP         0.5f      /**< 1/s, speed over the distance from the moving point         */
#define GD_KP_VMAX    0.5f      /**< m/s, most of that correction                               */
#define GD_ACC        0.8f      /**< m/s^2, the moving point starts and stops with it           */
#define GD_KP_YAW     1.5f      /**< 1/s                                                        */
#define GD_YAW_DPS    60.0f     /**< deg/s, turning                                             */
#define GD_LAG_S      0.3f      /**< s: the drone tilts this much after it is asked to (sitl); what it must follow waits as much */
#define GD_AT_M       0.05f     /**< m: the moving point has arrived                            */
#define GD_NEAR_H     0.10f     /**< m                                                          */
#define GD_NEAR_DEG   3.0f
#define GD_NEAR_MS    500u      /**< everything near the goal for this long: the order is done  */
#define GD_STUCK_MS   6000u     /**< not closer for this long: it does not arrive               */
#define GD_REST_S     0.3f      /**< s, filter of the speed that says "at rest"                */
#define GD_BLIND_MS   1000u     /**< without a position                                         */

/** how the running order ends */
enum { GD_RUNS = 0, GD_DONE = 1, GD_NO_POSITION = 2, GD_STUCK = 3 };

typedef struct {
    uint32_t dt_ms;
    uint8_t  vel_ok;            /**< the velocity is measured                                   */
    float    vel[2];            /**< m/s, heading frame                                         */
    float    yaw;               /**< rad, + counter-clockwise from the north                    */
    uint8_t  pos_ok, epoch;     /**< position of the GNSS; epoch changes when it jumps          */
    float    pos[2];
    float    climb;             /**< m still to climb, - = to descend                           */
    float    v_max;             /**< m/s                                                        */
    float    yaw_max;           /**< rad/s                                                      */
    float    near_m, near_v;    /**< m, m/s: at the goal and at rest                            */
} gd_in_t;

typedef struct {
    float    p[2], goal[2], org[2];  /* position, goal, where the mode began */
    float    yaw, turn;              /* last heading; rad still to turn */
    float    heading;                /* heading when the orders so far are done: "forward" of the next one */
    float    dir[2], togo;           /* the moving point: direction, m from the goal */
    float    v, v_now;               /* speed of the order, speed of the point */
    float    togo_lag, v_lag;        /* the same point GD_LAG_S later */
    float    rest[2];                /* velocity without the noise of the sensor */
    float    best;                   /* smallest distance so far */
    uint32_t near_ms, stuck_ms, blind_ms;
    uint8_t  runs, had_pos, epoch;
    float    vel[2], yaw_rate;       /* out: m/s in the heading frame, rad/s */
    float    acc[2];                 /* out: m/s^2 of the point, heading frame */
} gd_t;

void    gd_start(gd_t *g, const gd_in_t *in);
/** m from where the mode began to where this order would end */
float   gd_reach(const gd_t *g, float fwd, float left);
/** a new order; only when none runs. turn in deg */
void    gd_order(gd_t *g, float fwd, float left, float turn, float v);
/** one step: GD_RUNS also without an order, then the drone holds the last goal */
uint8_t gd_step(gd_t *g, const gd_in_t *in);

#endif /* GUIDED_H */
