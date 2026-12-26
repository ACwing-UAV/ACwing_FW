/**
 * @file  esc_watch.h
 * @brief One of the two ESCs has stopped in flight (HANDOVER_FRAMES FR6): seen from its current, confirmed by the IMU.
 *
 * The current alone is not enough: a broken wire of the sensor looks the same. The thrust alone neither: a gust, a wrong
 * hover thrust. So all of this, in this order:
 *   - the ESC was drawing its share: in the last EW_SEEN_MS at least EW_SHARE of the current of the other one;
 *   - now, in EW_LOW_N samples in a row, less than EW_GONE of the other one, which draws at least EW_MIN_A;
 *   - for EW_WEAK_MS the specific force is under EW_WEAK_K of the one that the commanded thrust should give. Half the
 *     motors are half of it, whatever the vertical loop asks for in the meantime.
 *
 * A wire that breaks without a loss of thrust passes EW_SEEN_MS and is then ignored, until its current comes back. An unknown
 * current (NAN) never decides. Both ESCs must be commanded the same mean thrust: so it is on every layout that can fly on one
 * of them (motor_layout.h ml_without_esc()).
 *
 * Not seen: a single motor that stops, a short circuit (the current goes up, and the battery with it).
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef ESC_WATCH_H
#define ESC_WATCH_H

#include <stdint.h>

#define EW_MIN_A      2.0f     /**< A: the other ESC, or nothing can be said                    */
#define EW_SHARE      0.5f     /**< of the current of the other one: working                    */
#define EW_GONE       0.15f    /**< ... : stopped                                               */
#define EW_LOW_N      2u       /**< samples in a row (20 ms each)                               */
#define EW_SEEN_MS    500u
#define EW_OLD_MS     100u     /**< no new sample for this long: the current is unknown         */
#define EW_WEAK_K     0.75f    /**< one ESC of two gives 0.5: in the middle                     */
#define EW_WEAK_MS    40u
#define EW_MIN_THR_K  0.5f     /**< commanded thrust above this x hover, or the ratio is noise  */
#define EW_MOTOR_TAU  0.036f   /**< s, command -> thrust                                        */
#define EW_FORCE_TAU  0.020f   /**< s, vibration                                                */

typedef struct {
    uint8_t judge;             /**< airborne, attitude under control, thrust as commanded: not in a launch or a flip */
    uint8_t fresh;             /**< amps is a new sample                                       */
    float   amps[2];           /**< ESC A, B; NAN = unknown                                    */
    float   thrust, hover;     /**< commanded collective and hover thrust, same unit           */
    float   f_g;               /**< magnitude of the specific force, g                         */
} ew_in_t;

typedef struct {
    float    thr_lp, f_lp;
    uint8_t  running;
    uint8_t  low[2];           /**< samples in a row without current                           */
    uint32_t seen_ms[2];       /**< left of EW_SEEN_MS since it last drew its share            */
    uint32_t old_ms, weak_ms;
} ew_t;

void   ew_reset(ew_t *w);
/** every service; returns 0 = ESC A lost, 1 = ESC B lost, -1 = none */
int8_t ew_step(ew_t *w, const ew_in_t *in, uint32_t dt_ms);

#endif /* ESC_WATCH_H */
