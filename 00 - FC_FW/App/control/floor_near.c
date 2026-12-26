/**
 * @file  floor_near.c
 * @brief How close the floor is (see floor_near.h).
 */
#include "floor_near.h"
#include <math.h>

void fn_reset(fn_t *f, float h) { f->floor_h = h; f->age_ms = 0u; }

uint8_t fn_step(fn_t *f, uint8_t h_ok, float h, uint8_t tof_valid, uint8_t tof_ground, float tof_h, uint32_t dt_ms)
{
    if (f->age_ms <= FN_SEEN_MS) f->age_ms += dt_ms;
    if (!h_ok) return FN_FAR;
    if (tof_valid && !tof_ground && tof_h >= FN_SEE_H) { f->floor_h = h - tof_h; f->age_ms = 0u; }
    if (!(fabsf(h - f->floor_h) < FN_NEAR_H)) return FN_FAR;
    if (tof_ground || (tof_valid && tof_h < FN_CONTACT_H)) return FN_CONTACT;
    return f->age_ms <= FN_SEEN_MS ? FN_NEAR : FN_FAR;
}
