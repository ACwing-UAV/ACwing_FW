/**
 * @file  cur_sum.h
 * @brief The current sensors of the two ESCs: each one zeroed on its own while the motors stand still, kept apart and also added (FR7).
 *
 * The amplifier of an ESC has an offset of up to about 2.1 A (10 mV/A), and adding two would double it. So after 1 s with all the motors
 * still, the zero follows each sensor (1 s time constant); it stays fixed from the first motor that turns. What the electronics
 * draw at rest goes into the zero too, if it passes through the sensor: less than 1 A, not counted.
 *
 * The amplifier refers to the ground of the ESC. The supply current of this board lifts its own ground, through the contact of the
 * cable. On the flight board R71 and R72 add 69 mV, so the input stays above 0 V at rest and the zero takes the lift away.
 *
 * Unknown (NAN) instead of a wrong value: no zero yet, a sensor at rest above zero_max_v (no sensor on that ESC, an open
 * wire), or one at full_v or above. On a hot flight board the wire that opens in flight can stay near 2.4 V, held by the leakage of
 * the clamp diode, and would read as 240 A: so full_v is 2.0 V there. One bad sensor does not hide the other, but there is no total then: the battery monitor uses the
 * voltage alone. Host-testable.
 */
#ifndef CUR_SUM_H
#define CUR_SUM_H

#include <stdint.h>

#define CUR_STILL_MS    1000u
#define CUR_ZERO_TAU_MS 1000.0f

typedef struct {
    float    zero[2];       /**< V */
    float    esc[2];        /**< last step, each ESC: V without the zero; NAN = unknown or not there */
    float    zero_max_v;    /**< V: a higher zero is no sensor */
    float    full_v;        /**< V: from here on unknown */
    uint32_t still_ms;
    uint8_t  used;          /**< bit 0: ESC A, bit 1: ESC B */
    uint8_t  known;         /**< zeros learned */
} cur_sum_t;

/** used: the ESCs that are there. The input of a missing one is not connected and must not be read. */
void  cur_init(cur_sum_t *c, uint8_t used, float zero_max_v, float full_v);
/** v: volts at the two pins; still: disarmed and no motor test. Returns volts, both sensors, without the zeros; NAN = unknown */
float cur_step(cur_sum_t *c, const float v[2], uint8_t still, uint32_t dt_ms);

#endif /* CUR_SUM_H */
