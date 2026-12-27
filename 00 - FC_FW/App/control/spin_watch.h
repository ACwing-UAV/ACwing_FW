/**
 * @file  spin_watch.h
 * @brief One motor that does not turn while the mixer asks it to, and an ESC that is too hot: from the telemetry of the
 *        ESCs (esc_tlm.h).
 *
 * A motor has stopped when all of this is true:
 *   - it has been asked for thrust for SPW_START_MS without a break: the time to start;
 *   - in SPW_LOW_N new answers in a row its speed is under SPW_RATIO of the fastest of the other motors, or it is 0. An
 *     ESC that tries to restart a blocked motor can report some low speed.
 *
 * SPW_RATIO: the speed goes with the square root of the thrust. At the idle of 5 % a motor turns at 0.22 of the speed of one
 * at full throttle, at an idle of 1 % at 0.10: a hard manoeuvre does not look like a stop.
 *
 * Or its ESC has gone silent for SPW_SILENT_MS, while another one on the same wire answers. The question comes with the
 * throttle: an ESC without supply, stuck, or with its signal wire broken does not hear it, and its motor stops.
 *
 * Silence of all the ESCs of a wire is not a stop: a telemetry wire that breaks says nothing about the motors.
 *
 * A stop is reported once for each motor until the next arming. It only tells: what to do about it is not decided here.
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef SPIN_WATCH_H
#define SPIN_WATCH_H

#include <stdint.h>
#include "esc_tlm.h"

#define SPW_MOTORS    8u
#define SPW_START_MS  1000u
#define SPW_LOW_N     5u       /**< 0.12 s at 40 Hz per motor */
#define SPW_RATIO     0.10f
#define SPW_SUSPECT_N  3u     /**< enough for a suspicion, that the torque has to confirm (motor_fault.h) */
#define SPW_SUSPECT_MS 90u    /**< the same for an ESC with no new answer for so long (two missed), while another one on its wire
                                *   has answered in the last SPW_FRESH_MS */
#define SPW_FRESH_MS   50u
#define SPW_SILENT_MS 300u     /**< besides the ETL_OLD_MS before a value is too old */
#define SPW_HOT_C     80       /**< the app is told once ... */
#define SPW_COOL_C    70       /**< ... until it is back here */

typedef struct {
    uint8_t   n;
    uint8_t   on;                  /**< bit i: thrust is asked to motor i            */
    uint8_t   known;               /**< bit i: v[i] is valid (etl_read())            */
    esc_tlm_t v[SPW_MOTORS];
} spw_in_t;

typedef struct {
    uint16_t on_ms[SPW_MOTORS];
    uint8_t  low[SPW_MOTORS];
    uint32_t ms[SPW_MOTORS];       /**< of the last answer that was used             */
    uint16_t silent_ms[SPW_MOTORS];
    uint16_t quiet_ms[SPW_MOTORS]; /**< since the last new answer                    */
    uint8_t  wire[SPW_MOTORS];     /**< of the last answer                           */
    uint8_t  heard;                /**< bit i: motor i has answered since the arming */
    uint8_t  told, hot;
} spw_t;

typedef struct {
    uint8_t stopped, hot;          /**< bit i: motor i, only what is new                          */
    uint8_t suspect;               /**< bit i: motor i looks stopped now, or its ESC is silent    */
} spw_news_t;

void       spw_reset(spw_t *w);
spw_news_t spw_step(spw_t *w, const spw_in_t *in, uint32_t dt_ms);

#endif /* SPIN_WATCH_H */
