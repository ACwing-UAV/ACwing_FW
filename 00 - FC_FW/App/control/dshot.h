/**
 * @file  dshot.h
 * @brief DShot frames for the brushless ESCs: encoder, throttle mapping, timer ticks, burst buffer.
 *
 * A frame is 16 bits, most significant first:  value (11) | telemetry request (1) | checksum (4).
 *   value 0        stop
 *   value 1..47    special commands (dshot_cmd_t), only with the motors stopped
 *   value 48..2047 throttle
 * A bit is one timer period: the line is high for 3/8 of it (0) or 3/4 (1), then low.
 *
 * The buffer is made for ONE burst of the timer's update DMA through DMAR into CCR1..CCR4 (DCR: burst of 4 from CCR1),
 * in 32-bit words, because TIM5 has 32-bit compare registers. The two empty slots at the end leave the lines low.
 * NEVER a circular DMA: it would repeat the last throttle for ever with the CPU stopped.
 *
 * Pure functions: no state, no HAL, no RTOS. dshot_out.h adds the rules (arming, commands, one shot). Host-testable.
 * Normal DShot only (line low at rest). Bidirectional DShot (eRPM on the same wire) is not here yet.
 */
#ifndef DSHOT_H
#define DSHOT_H

#include <stdint.h>

#define DSHOT_STOP          0u
#define DSHOT_THROTTLE_MIN  48u
#define DSHOT_THROTTLE_MAX  2047u

#define DSHOT_CHANNELS      4u       /**< per timer                                          */
#define DSHOT_BITS          16u
#define DSHOT_SLOTS         (DSHOT_BITS + 2u)
#define DSHOT_BURST_WORDS   (DSHOT_SLOTS * DSHOT_CHANNELS)   /**< DMA transfer length (NDTR) */

#define DSHOT_RATE_DEFAULT  300u     /**< kbit/s: a frame takes 53 us of the 1.04 ms control step */

typedef enum {                       /* only the commands this firmware may send */
    DSHOT_CMD_BEEP1 = 1, DSHOT_CMD_BEEP2, DSHOT_CMD_BEEP3, DSHOT_CMD_BEEP4, DSHOT_CMD_BEEP5,
    DSHOT_CMD_SPIN_DIR_1 = 7,        /**< direction as set in the ESC, until SAVE lost at power-off */
    DSHOT_CMD_SPIN_DIR_2 = 8,
    DSHOT_CMD_3D_OFF = 9,
    DSHOT_CMD_SAVE_SETTINGS = 12,
    DSHOT_CMD_SPIN_NORMAL = 20, DSHOT_CMD_SPIN_REVERSED = 21,
} dshot_cmd_t;

typedef struct {
    uint32_t period;                 /**< ticks of one bit: ARR = period - 1 */
    uint32_t t0h, t1h;               /**< compare value of a 0 and of a 1    */
} dshot_timing_t;

/** Ticks for a timer clock (Hz) and a rate (150, 300 or 600 kbit/s). 0 = ok; -1: other rate, or a clock that cannot
 * give the rate within 1 % (then *t is all 0). */
int      dshot_timing(uint32_t timer_hz, uint32_t rate_kbit, dshot_timing_t *t);

/** Frame of an 11-bit value. A value above 2047 gives a stop, not a wrapped throttle. */
uint16_t dshot_frame(uint16_t value, uint8_t telemetry);
/** Duty 0..1 -> value. 0, negative and NaN = stop; anything above 0 = 48..2047. */
uint16_t dshot_throttle(float duty);
/** 1 for the commands of dshot_cmd_t. Refused on purpose, among others: 10 (3D mode: half of the throttle range would
 * turn backwards) and 36 (ESC programming: the next throttles would be written in its settings). */
uint8_t  dshot_cmd_allowed(uint8_t cmd);

/** Four frames (CCR1..CCR4) -> the words of one burst */
void     dshot_burst(uint32_t out[DSHOT_BURST_WORDS], const uint16_t frame[DSHOT_CHANNELS], const dshot_timing_t *t);
/** A stop for the four channels. No other memory than its arguments, no float: usable in a fault handler, with a
 * buffer of the handler's own (the normal one can be half written). */
void     dshot_burst_stop(uint32_t out[DSHOT_BURST_WORDS], const dshot_timing_t *t);

#endif /* DSHOT_H */
