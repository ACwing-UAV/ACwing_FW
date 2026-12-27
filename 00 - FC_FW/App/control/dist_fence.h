/**
 * @file  dist_fence.h
 * @brief Largest distance from home (gfMaxDist, HANDOVER_FW §6, ADR 0027): how fast the drone may fly away, and when it
 *        is at the limit.
 *
 *   room > 0   the speed that DF_BRAKE stops in the room left
 *   room < 0   beyond the limit: back inside, slowly
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef DIST_FENCE_H
#define DIST_FENCE_H

#include <stdint.h>

#define DF_BRAKE    2.0f        /**< m/s^2                                               */
#define DF_BACK_K   0.5f        /**< 1/s: speed back / distance beyond                   */
#define DF_BACK_V   1.0f        /**< m/s, at most                                        */
#define DF_AT_M     1.0f        /**< closer than this to the limit: at the limit, until  */
#define DF_CLEAR_M  4.0f        /**< the drone is this far inside                        */

typedef struct { uint8_t at; } df_t;

/** m/s, largest speed away from home; < 0: towards home */
float   df_speed(float room);
/** 1 = the limit has just been reached */
uint8_t df_step(df_t *f, float room);
/** cuts the part of vel along `out` (unit vector away from home) to `limit` */
void    df_cut(float vel[2], const float out[2], float limit);

#endif /* DIST_FENCE_H */
