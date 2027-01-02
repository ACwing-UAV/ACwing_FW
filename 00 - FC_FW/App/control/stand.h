/**
 * @file  stand.h
 * @brief One axis of the drone on the tuning stand (ADR 0030): the sequence, and everything that ends it.
 *
 *   SD_WARN    motors at idle, a last moment to step back
 *   SD_RAMP    the thrust rises to the hover
 *   SD_SETTLE  the axis is held level, without signal. It must stay quiet: gains that oscillate end here
 *   SD_SIGNAL  test signal on the torque (tune_run.h), six seconds
 *   SD_DONE    motors off
 *
 * The drone hangs on the stand, so every abort is the same: motors off at once. Pure logic, no HAL, no RTOS.
 */
#ifndef STAND_H
#define STAND_H

#include <stdint.h>

#define SD_WARN_MS     3000u
#define SD_RAMP_MS     2000u
#define SD_SETTLE_MS   3000u
#define SD_QUIET_MS    1000u                 /**< end of SETTLE in which the rate is judged */
#define SD_SIGNAL_MS   8000u                 /**< the signal is over after 6.3 s, or something does not work */
#define SD_START_DEG   10.0f                 /**< the drone hangs near level at the start */
#define SD_START_W     0.3f                  /**< rad/s, and does not swing */
#define SD_ANGLE_DEG   15.0f                 /**< the stops of the stand are at 25 degrees, the signal needs 3 */
#define SD_OTHER_DEG   6.0f                  /**< the other axis is held: it moves only on the wrong stand position */
#define SD_OTHER_W     1.5f                  /**< rad/s, roll or pitch that should be held */
#define SD_QUIET_W     1.5f                  /**< rad/s, largest rate at the end of SETTLE */
#define SD_AMP         0.03f                 /**< torque of the signal, normalised thrust per motor */

enum { SD_OFF = 0, SD_WARN, SD_RAMP, SD_SETTLE, SD_SIGNAL, SD_DONE, SD_ABORT };
enum {
    SD_AB_NONE = 0,
    SD_AB_ANGLE = 1,                         /**< tilted too much */
    SD_AB_AXIS = 2,                          /**< the axis that should be held moves: roll and pitch exchanged? */
    SD_AB_RESTLESS = 3,                      /**< it oscillates without signal */
    SD_AB_STICK = 4,
    SD_AB_LINK = 5,                          /**< the app is gone, or the radio took control */
    SD_AB_COMMAND = 6,                       /**< the app asked for something else */
    SD_AB_ESTIMATE = 7,                      /**< no attitude, or the gyro at its limit */
    SD_AB_BATTERY = 8,
    SD_AB_USB = 9,
    SD_AB_TIME = 10                          /**< the signal did not end */
};

typedef struct {
    float   angle, other;                    /**< rad from level: the free axis, the held one */
    float   w, w_other;                      /**< rad/s */
    uint8_t est_ok, link_ok, stick, command, batt_bad, usb, signal_over;
} sd_in_t;

typedef struct {
    uint8_t  phase, reason;
    uint32_t ms;                             /**< in this phase */
    float    other0;                         /**< held axis at the start: a table is not level */
    float    w_peak;
} sd_t;

/** 1 = hangs still and near level */
uint8_t sd_level(const sd_in_t *in);
uint8_t sd_still(const sd_in_t *in);
void    sd_start(sd_t *s, const sd_in_t *in);
void    sd_cancel(sd_t *s);
/** returns the phase. 1 in *begin: start the signal at this step */
uint8_t sd_step(sd_t *s, const sd_in_t *in, uint32_t dt_ms, uint8_t *begin);
/** 0..1 of the hover thrust */
float   sd_thrust(const sd_t *s);
/** angles from level of roll (axis 0) or pitch (axis 1) and of the other, from the attitude. No limit at 90 degrees for the free one */
void    sd_angles(const float q[4], uint8_t axis, float *angle, float *other);

#endif /* STAND_H */
