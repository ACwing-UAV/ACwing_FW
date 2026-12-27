/**
 * @file  dist_fence.c
 * @brief Largest distance from home (see dist_fence.h).
 */
#include "dist_fence.h"
#include <math.h>

float df_speed(float room)
{
    return (room > 0.0f) ? sqrtf(2.0f * DF_BRAKE * room) : fmaxf(DF_BACK_K * room, -DF_BACK_V);
}

uint8_t df_step(df_t *f, float room)
{
    const uint8_t was = f->at;
    f->at = (uint8_t)(room < (was ? DF_CLEAR_M : DF_AT_M));
    return (uint8_t)(f->at && !was);
}

void df_cut(float vel[2], const float out[2], float limit)
{
    const float over = vel[0] * out[0] + vel[1] * out[1] - limit;
    if (over <= 0.0f) return;
    vel[0] -= over * out[0]; vel[1] -= over * out[1];
}
