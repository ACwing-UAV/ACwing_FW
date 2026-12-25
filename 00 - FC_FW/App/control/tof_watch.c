/**
 * @file  tof_watch.c
 * @brief ToF lost in an indoor flight (see tof_watch.h).
 */
#include "tof_watch.h"

void tofw_reset(tofw_t *t, float h) { t->floor_h = h; t->ms = 0u; }

void tofw_floor(tofw_t *t, uint8_t valid, float h, float tof_h) { if (valid) t->floor_h = h - tof_h; }

uint8_t tofw_lost(tofw_t *t, uint8_t judged, uint8_t seen, uint32_t dt_ms)
{
    if (!judged || seen) { t->ms = 0u; return 0u; }
    t->ms += dt_ms;
    if (t->ms <= TOFW_LOST_MS) return 0u;
    t->ms = 0u;
    return 1u;
}
