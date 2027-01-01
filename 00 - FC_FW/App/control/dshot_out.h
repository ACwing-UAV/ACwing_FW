/**
 * @file  dshot_out.h
 * @brief Motor outputs over DShot, for 4 or 8 brushless motors: arming, motor test, special commands, one-shot frames.
 *
 * Every control step the caller calls ONE of dso_throttle, dso_test, dso_idle, then starts the DMA of each timer with
 * the buffer of dso_take():
 *   - the throttle is an argument and is never stored. dso_take() gives each frame once: with no new step it returns
 *     NULL, the line stays low and the ESC stops by its own timeout. A repeated last throttle is not possible;
 *   - after the start, a pause or a lost frame nothing moves before 4 s of stop frames without a break. The ESC (AM32) may
 *     be starting, or reading our frames from the middle: then it restarts by itself after 2 s, and it needs 1 s of stops;
 *   - test and commands only while disarmed. After them ARM needs 1.5 s of stop frames;
 *   - a tone (BEEP1..5) only after those stops, when the motors have surely stopped. Without the telemetry bit, which the ESC (AM32)
 *     does not need: the four answers would come together on one wire. BEEP1, 2 and 5 last 0.3 s, ARM needs 0.5 s of stops. The
 *     ESC plays BEEP3 and 4 with its interrupts off: it may come back in the middle of a frame and restart, so the 4 s start again;
 *   - kill (the latch of the KILL interrupt, read at the call): this very frame is a stop, and the outputs disarm.
 *
 * One task owns the object. No HAL, no RTOS, no allocation. The buffers are given by the board, which puts them in a
 * memory the DMA can read (non-cacheable on the STM32H7). Fault handler: dshot_burst_stop(), not this module.
 */
#ifndef DSHOT_OUT_H
#define DSHOT_OUT_H

#include "dshot.h"

#define DSO_MOTORS_MAX    8u
#define DSO_TIMERS        (DSO_MOTORS_MAX / DSHOT_CHANNELS)    /**< motors 1-4: timer 0, 5-8: timer 1 */
#define DSO_START_MS      4000u    /**< stops before the first use of the ESCs              */
#define DSO_ZEROS_MS      1500u    /**< stops before ARM, later                             */
#define DSO_TONE_MS       500u     /**< stops before ARM, after a tone of 0.3 s              */
#define DSO_GAP_MS        100u     /**< a longer pause between two steps restarts the 4 s  */
#define DSO_TEST_MAX      0.2f     /**< MOTOR_TEST limit, as motors_test()                  */
#define DSO_CMD_REPEAT    10u      /**< the ESC executes a setting command after 6 equal frames */

/** two buffers per timer: the DMA can still read one while the next is written */
typedef struct { uint32_t w[DSO_TIMERS][2][DSHOT_BURST_WORDS]; } dso_mem_t;

typedef struct {
    dso_mem_t     *mem;
    dshot_timing_t t;
    uint8_t  n;                    /**< motors: 4 or 8                                      */
    uint8_t  armed;
    uint8_t  esc_ready;            /**< the ESCs have had their 4 s of stops since the last gap */
    uint8_t  stepped;              /**< last_ms is valid                                    */
    uint8_t  zeros;                /**< the frames since zero_ms are all stops              */
    uint8_t  cmd, cmd_left, cmd_motor;
    uint16_t need_ms;              /**< stops before ARM, after what was sent last          */
    uint8_t  ask;                  /**< bit i: the next frame of motor i+1 asks for telemetry   */
    uint8_t  side;                 /**< buffer of the last frame                            */
    uint8_t  fresh[DSO_TIMERS];    /**< frame not taken yet                                 */
    uint32_t last_ms, zero_ms;
    uint32_t gaps;                 /**< pauses above DSO_GAP_MS (diagnostics)               */
} dso_t;

/** 0 = ok; -1: motors not 4 or 8, or no such rate from this clock. Then every other function does nothing. */
int      dso_init(dso_t *o, dso_mem_t *mem, uint8_t n_motors, uint32_t timer_hz, uint32_t rate_kbit);

/** The stop frames sent up to now are enough: ARM is possible */
uint8_t  dso_ready(const dso_t *o);
/** on = 1: returns 1 if accepted. on = 0: always; the next frame is a stop whatever the duty. Both drop a command. */
uint8_t  dso_arm(dso_t *o, uint8_t on);

/** Flight: duty[n], 0..1. Disarmed, or with kill: a stop for all. A motor that must keep turning needs a duty above 0. */
void     dso_throttle(dso_t *o, const float *duty, uint8_t kill, uint32_t now_ms);
/** MOTOR_TEST, disarmed: motor 1..n at duty (<= 20 %), the others stopped. 0 = all stopped. */
void     dso_test(dso_t *o, uint8_t motor, float duty, uint8_t kill, uint32_t now_ms);
/** Disarmed: stop frames, or the command in progress. Armed: a stop. */
void     dso_idle(dso_t *o, uint32_t now_ms);
/** Queues a command (DSO_CMD_REPEAT frames of dso_idle) for motor 1..n, 0 = all. 1 = accepted. */
uint8_t  dso_command(dso_t *o, uint8_t motor, dshot_cmd_t cmd);

/** Telemetry (esc_tlm.h): the next frame of these motors carries the request bit, that frame only, stops too. mask: bit 0 =
 *  motor 1. 0 = refused: a command is in progress, its frames carry the bit by themselves. */
uint8_t  dso_request(dso_t *o, uint8_t mask);

/** A frame was cut on the wire, or never left: the 4 s start again. An armed output stays armed: in flight the only hope is
 * that the ESCs still follow. */
void     dso_lost(dso_t *o);

/** The words of the last frame for this timer (0, 1), once; NULL when there is no new one. Start one normal-mode
 * (not circular) DMA of DSHOT_BURST_WORDS with it. */
const uint32_t *dso_take(dso_t *o, uint8_t timer);

#endif /* DSHOT_OUT_H */
