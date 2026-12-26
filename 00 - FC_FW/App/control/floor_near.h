/**
 * @file  floor_near.h
 * @brief How close the floor is, for the crash detection: near it a stop of the motors is a short fall, and the times
 *        can be short outdoors too.
 *
 * The floor must have been seen from a distance. A reading in contact range is not enough: dirt on the ToF lens gives
 * the same reading high up, and the estimator then moves its floor there. The height estimate carries the distance while
 * the drone tumbles and the ToF sees nothing, for FN_SEEN_MS. Unknown = far: the long times stay.
 *
 * Pure logic. No HAL, no RTOS.
 */
#ifndef FLOOR_NEAR_H
#define FLOOR_NEAR_H

#include <stdint.h>

#define FN_NEAR_H     0.5f     /**< m                                                      */
#define FN_CONTACT_H  0.10f    /**< m, level on the floor: feet, a small hop               */
#define FN_SEE_H      0.15f    /**< m, a reading from here up says where the floor is      */
#define FN_SEEN_MS    3000u    /**< without a reading the estimate carries the height this long */

enum { FN_FAR = 0, FN_NEAR = 1, FN_CONTACT = 2 };

typedef struct { float floor_h; uint32_t age_ms; } fn_t;

/** at the arming, on the floor: h = height estimate */
void    fn_reset(fn_t *f, float h);
/** every step; h_ok: the height estimate is valid. tof_valid, tof_ground, tof_h: fc_vert_t. Returns FN_* */
uint8_t fn_step(fn_t *f, uint8_t h_ok, float h, uint8_t tof_valid, uint8_t tof_ground, float tof_h, uint32_t dt_ms);

#endif /* FLOOR_NEAR_H */
