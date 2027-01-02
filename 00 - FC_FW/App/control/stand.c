/**
 * @file  stand.c
 * @brief see stand.h
 */
#include "stand.h"
#include "clampf.h"
#include <math.h>
#include <string.h>

#define RAD(deg) ((deg) * 0.017453292519943295f)

/* written so that a number that is not one is out of the limit */
static uint8_t within(float x, float limit) { return (uint8_t)(fabsf(x) <= limit); }

uint8_t sd_level(const sd_in_t *in) { return (uint8_t)(within(in->angle, RAD(SD_START_DEG)) && within(in->other, RAD(SD_START_DEG))); }
uint8_t sd_still(const sd_in_t *in) { return (uint8_t)(within(in->w, SD_START_W) && within(in->w_other, SD_START_W)); }

void sd_start(sd_t *s, const sd_in_t *in)
{
    memset(s, 0, sizeof *s);
    s->phase = SD_WARN;
    s->other0 = in->other;
}

void sd_cancel(sd_t *s) { memset(s, 0, sizeof *s); }

static uint8_t trouble(const sd_t *s, const sd_in_t *in)
{
    if (!in->est_ok)                                 return SD_AB_ESTIMATE;
    if (in->command)                                 return SD_AB_COMMAND;
    if (!in->link_ok)                                return SD_AB_LINK;
    if (in->stick)                                   return SD_AB_STICK;
    if (in->usb)                                     return SD_AB_USB;
    if (in->batt_bad)                                return SD_AB_BATTERY;
    if (!within(in->other - s->other0, RAD(SD_OTHER_DEG)) || !within(in->w_other, SD_OTHER_W)) return SD_AB_AXIS;
    if (!within(in->angle, RAD(SD_ANGLE_DEG)))       return SD_AB_ANGLE;
    if (s->phase == SD_SETTLE && !within(s->w_peak, SD_QUIET_W)) return SD_AB_RESTLESS;
    if (s->phase == SD_SIGNAL && s->ms > SD_SIGNAL_MS) return SD_AB_TIME;
    return SD_AB_NONE;
}

static void next(sd_t *s, uint8_t phase) { s->phase = phase; s->ms = 0u; }

uint8_t sd_step(sd_t *s, const sd_in_t *in, uint32_t dt_ms, uint8_t *begin)
{
    *begin = 0u;
    if (s->phase < SD_WARN || s->phase > SD_SIGNAL) return s->phase;
    s->ms += dt_ms;
    if (s->phase == SD_SETTLE && s->ms > SD_SETTLE_MS - SD_QUIET_MS) s->w_peak = fmaxf(s->w_peak, fabsf(in->w));
    s->reason = trouble(s, in);
    if (s->reason) { s->phase = SD_ABORT; return s->phase; }
    if (s->phase == SD_WARN && s->ms >= SD_WARN_MS) next(s, SD_RAMP);
    else if (s->phase == SD_RAMP && s->ms >= SD_RAMP_MS) next(s, SD_SETTLE);
    else if (s->phase == SD_SETTLE && s->ms >= SD_SETTLE_MS) { next(s, SD_SIGNAL); *begin = 1u; }
    else if (s->phase == SD_SIGNAL && in->signal_over) next(s, SD_DONE);
    return s->phase;
}

float sd_thrust(const sd_t *s)
{
    if (s->phase == SD_RAMP) return clampf((float)s->ms / (float)SD_RAMP_MS, 0.0f, 1.0f);
    return (s->phase == SD_SETTLE || s->phase == SD_SIGNAL) ? 1.0f : 0.0f;
}

void sd_angles(const float q[4], uint8_t axis, float *angle, float *other)
{
    /* the vertical seen by the body */
    const float x = 2.0f * (q[1] * q[3] - q[0] * q[2]), y = 2.0f * (q[2] * q[3] + q[0] * q[1]);
    const float z = 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2]);
    *angle = axis == 0u ? atan2f(y, z) : atan2f(-x, z);
    *other = axis == 0u ? asinf(clampf(-x, -1.0f, 1.0f)) : asinf(clampf(y, -1.0f, 1.0f));
}
