/**
 * @file  motor_out.h
 * @brief The motor outputs of this board: motors.h of App/ over DShot, one frame per turn of the flight loop.
 *
 *   flight core  -> motors_arm(), motors_test()       the control law -> motors_set()
 *   imu task     -> mout_step() after every turn: exactly one frame, or none
 *
 * Rules, besides those of App/control/dshot_out.h:
 *   - the KILL latch is read right before the frame is built;
 *   - armed, and no new command from the control law in this turn: no frame. The old one is never repeated;
 *   - disarmed: stop frames at every turn, so that the ESCs stay ready;
 *   - a transfer that does not end: DMA restarted, no arming until the ESCs have had their stops again.
 *
 *   - telemetry of the ESCs (App/control/esc_tlm.h): the question goes with the frame, to one motor of each ESC at a time.
 *
 * All in the imu task, but motors_cut() (fault handler). No HAL, no RTOS: host-tested (Tests/test_motors.c). Compiled into
 * the image only with MOTORS_ENABLE=1.
 */
#ifndef MOTOR_OUT_H
#define MOTOR_OUT_H

#include <stdint.h>
#include "dshot_out.h"
#include "esc_tlm.h"
#include "motors.h"

typedef struct {
    uint8_t  (*ready)(void);                              /**< a frame may start                     */
    void     (*start)(const uint32_t *w_1_4, const uint32_t *w_5_8);
    void     (*abort)(void);
    void     (*cut)(void);                                /**< fault: stops, for good                */
    uint32_t (*cycles)(void);
    uint32_t cycles_us;                                   /**< cycles in 1 us                        */
    uint8_t  (*kill_pending)(void);                       /**< ba_kill_pending()                     */
    uint8_t  (*bridge_ok)(void);                          /**< ba_healthy()                          */
    /** bytes come on the telemetry wire of ESC A (0) or B (1) since the last call; never waits. NULL = no telemetry */
    uint32_t (*tlm_read)(uint8_t esc, uint8_t *b, uint32_t cap);
    uint8_t  tlm_outputs;                                 /**< bit i: output i+1 has a motor, ask it  */
} mout_port_t;

typedef struct {
    uint8_t  up;                  /**< timers and DMA running                                        */
    uint8_t  ready;               /**< the ESCs have had their stops: ARM possible                   */
    uint8_t  armed;
    uint32_t frames;              /**< sent, both timers together                                    */
    uint32_t stuck;               /**< transfers that did not end                                    */
    uint32_t gaps;                /**< pauses of more than 0.1 s between two frames                  */
    uint32_t refused;             /**< ARM of the flight core not accepted here: must stay 0         */
    uint32_t tlm_good, tlm_missed, tlm_bad;   /**< telemetry of the ESCs: answers, no answer, wrong checksum */
} mout_info_t;

/** hw_ok = 0: the outputs stay off for good, and mout_refusal() says so. mem: in a memory of the DMA. */
void    mout_init(const mout_port_t *p, dso_mem_t *mem, uint8_t hw_ok, uint32_t timer_hz);
void    mout_step(uint32_t now_ms);
/** board_refusal of fc_config_t */
uint8_t mout_refusal(uint8_t op);
void    mout_info(mout_info_t *i);
/** what the ESC of output 1..8 said last; 0 = nothing recent. Also from a task with a lower priority than the imu task. */
uint8_t mout_tlm(uint8_t output, uint32_t now_ms, esc_tlm_t *t);

#endif /* MOTOR_OUT_H */
