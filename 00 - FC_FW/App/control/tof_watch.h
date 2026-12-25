/**
 * @file  tof_watch.h
 * @brief Indoors the height comes from the ToF. When it is lost in flight: the floor stays where it was last seen, so
 *        gfCeiling still holds, and after TOFW_LOST_MS the drone lands.
 *
 * Pure logic. No HAL, no RTOS.
 */
#ifndef TOF_WATCH_H
#define TOF_WATCH_H

#include <stdint.h>

#define TOFW_LOST_MS 2000u    /**< a dark or shiny floor gives shorter gaps */

typedef struct { float floor_h; uint32_t ms; } tofw_t;

/** at the arming, on the floor: h = height estimate */
void    tofw_reset(tofw_t *t, float h);
/** every step; valid: tof_h is good */
void    tofw_floor(tofw_t *t, uint8_t valid, float h, float tof_h);
/** judged: indoors, in the air, not landing already; seen: valid or on the floor. 1 = land now */
uint8_t tofw_lost(tofw_t *t, uint8_t judged, uint8_t seen, uint32_t dt_ms);

#endif /* TOF_WATCH_H */
