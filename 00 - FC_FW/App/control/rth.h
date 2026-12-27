/**
 * @file  rth.h
 * @brief Return to home (HANDOVER_FW §7.4, ADR 0027): from the position and the height, what to fly now.
 *
 *   closer than RTH_NEAR_M     landing where the drone is: the error of the GNSS is almost as large
 *   CLIMB   up to rthAlt above the take-off, or on at the present height if it is higher; never above the geofence
 *   FLY     straight to home, slower in the last metres
 *   DOWN    fast to RTH_FAST_H above the take-off, where the landing begins
 *
 * It ends with a landing on the spot when it cannot go on: no position for `wait_s`, no height, or RTH_STUCK_S without
 * getting closer (a headwind that is too strong, motors that cannot climb), or RTH_AWAY_M farther: a wrong
 * compass turns the correction into the error, so that landing must not hold the position either.
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef RTH_H
#define RTH_H

#include <stdint.h>

#define RTH_NEAR_M     5.0f
#define RTH_SPEED      5.0f     /**< m/s over the ground, less if maxHSpeed is less      */
#define RTH_SLOW_K     0.5f     /**< 1/s: speed / distance in the last metres            */
#define RTH_AT_M       1.5f     /**< above home, and                                     */
#define RTH_AT_V       1.0f     /**< m/s: slow enough to go down                         */
#define RTH_TOP_M      0.5f     /**< below the height limit                              */
#define RTH_FAST_H     10.0f    /**< m above the take-off: above it the fast descent     */
#define RTH_FAST_VZ    1.5f     /**< m/s                                                 */
#define RTH_STUCK_S    20.0f
#define RTH_STUCK_M    2.0f     /**< closer by less than this in RTH_STUCK_S: stuck      */
#define RTH_AWAY_M     10.0f    /**< farther than it has been, while it flies home: at once */

enum { RTH_CLIMB = 0, RTH_FLY = 1, RTH_DOWN = 2, RTH_LAND = 3 };
/** why it landed: arg of EVENT RTH_STOPPED, RTH_HOME excepted */
enum { RTH_HOME = 0, RTH_NO_POSITION = 1, RTH_STUCK = 2, RTH_NO_HEIGHT = 3, RTH_AWAY = 4 };

typedef struct {
    float   dt;
    uint8_t pos_ok, h_ok;       /**< position and height are measured                     */
    float   home[2];            /**< m to home, any fixed frame of the world              */
    float   speed;              /**< m/s, horizontal                                      */
    float   h, h_home, h_top;   /**< m: now, take-off, geofence                           */
    float   alt;                /**< rthAlt                                               */
    float   v_max, vz_up;       /**< m/s                                                  */
    float   wait_s;             /**< longest time without a position                      */
} rth_in_t;

typedef struct {
    uint8_t phase, why;         /**< RTH_*                                                */
    float   h_go;               /**< height of the flight home                            */
    float   blind_s, stuck_s, best;
    float   vel[2];             /**< what to fly: m/s, frame of home[]                    */
    float   h_sp;
} rth_t;

void  rth_start(rth_t *r, const rth_in_t *in);
/** every step after rth_start(); phase RTH_LAND: it is over, land */
void  rth_step(rth_t *r, const rth_in_t *in);
/** s until the drone would be on the ground, if it started now */
float rth_eta(const rth_in_t *in, float land_vz);

#endif /* RTH_H */
