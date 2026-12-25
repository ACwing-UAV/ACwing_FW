/**
 * @file  app_time.h
 * @brief How late a frame of the app is, from the time that the app writes in it (ADR 0016 section 5).
 *
 * RC and HEARTBEAT carry the time of the app in their second byte: 1..255, in steps of 10 ms, round again after
 * 2.55 s; 0 = no time (older apps). The two clocks have nothing in common, so only differences count: a frame
 * that arrives 1 s after the previous one, but was made 40 ms after it, has waited 960 ms, wherever that was.
 *
 * The delay is relative to the fastest frame seen so far. What this cannot see:
 *   - a delay that was there from the first frame of the connection on and never got shorter;
 *   - after a silence, a delay within APT_EDGE_MS of a multiple of 2.55 s.
 *
 * One caller context. Host-testable: no HAL, no RTOS.
 */
#ifndef APP_TIME_H
#define APP_TIME_H

#include <stdint.h>

#define APT_STEP_MS     10u
#define APT_STEPS       255u
#define APT_WRAP_MS     (APT_STEP_MS * APT_STEPS)
/** Around a full turn, "a little early" and "almost a turn late" look the same: taken as early. */
#define APT_EDGE_MS     150u
/** The sticks of a frame this late are not used any more (FC_RC_STALE_MS): the frame is dropped. */
#define APT_OLD_MS      250u
/** The clocks of a phone and of the board can drift apart by 1 ms in 10 s; the reference follows at 5 times that. */
#define APT_DRIFT_DIV   2000u
/** Disarmed only: frames that all look old for this long mean that the clock of the app has jumped. */
#define APT_RELEARN_MS  3000u

typedef struct {
    uint8_t  have;       /**< a frame with a time has arrived: the fields below count */
    uint8_t  code;       /**< its time byte                                           */
    uint8_t  old;        /**< it was old                                              */
    uint32_t at_ms;      /**< its arrival                                             */
    uint32_t late_ms;    /**< its delay                                               */
    uint32_t old_ms;     /**< arrival of the first of the old ones in a row           */
    uint32_t drift;      /**< ms not yet counted in the drift                         */
} apt_t;

void     apt_reset(apt_t *a);
/** Delay in ms of a frame with this time byte that arrives at now_ms; 0 for a frame without time.
 * may_relearn: 1 only while a wrong answer cannot hurt (disarmed). */
uint32_t apt_late(apt_t *a, uint8_t code, uint32_t now_ms, uint8_t may_relearn);

#endif /* APP_TIME_H */
