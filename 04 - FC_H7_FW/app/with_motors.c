/**
 * @file  with_motors.c
 * @brief The flight core that can arm (see with_motors.h).
 */
#include "with_motors.h"
#include "batt_board.h"
#include "board_rev.h"
#include "bridge_app.h"
#include "clock.h"
#include "cmsis_os2.h"
#include "dshot_tim.h"
#include "esc_uart.h"
#include "fault.h"
#include "mem.h"
#include "motor_out.h"
#include "motor_select.h"
#include "proto_v2.h"
#include "stm32h7xx.h"
#include "usb_link.h"
#include <string.h>

static MEM_DMA_D2 dso_mem_t s_frames;

static uint32_t cycles(void) { return DWT->CYCCNT; }
#if BATT_ENABLE
static uint8_t esc_amps(float amps[2], uint32_t *ms)
{
    esc_current_t c;
    if (batt_board_esc(&c) != 0) return 0u;
    amps[0] = c.amps[0]; amps[1] = c.amps[1]; *ms = c.ms;
    return 1u;
}
#endif

/* an image for another revision could drive the wrong pins: the timers are not even started */
static uint8_t outputs_start(void) { return (uint8_t)(board_rev_ok() && dshot_tim_init(&s_frames, sizeof s_frames) == 0); }
static uint8_t refusal(uint8_t op)   { return board_rev_ok() ? mout_refusal(op) : PV2_R_WRONG_BOARD; }

static void arm_outputs(uint8_t armed)
{
    motors_arm(armed);
    fault_note_armed(armed);
}

static void test_hook(uint8_t m, float duty) { motors_test(ml_output(ml_now(), m), duty); }

/* motor 0 = every output; a motor without an output has no tone */
static uint8_t tone_hook(uint8_t m, uint8_t tone)
{
    const uint8_t o = m ? ml_output(ml_now(), m) : 0u;
    return (m && !o) ? 0u : motors_tone(o, tone);
}

uint8_t with_motors_tlm(uint8_t motor, esc_tlm_t *t)
{
    return mout_tlm(ml_output(ml_now(), motor), osKernelGetTickCount(), t);
}

/* the outputs that have a motor in this layout */
static uint8_t outputs_used(void)
{
    uint8_t mask = 0u;
    for (uint8_t m = 1u; m <= ml_now()->layout->n; ++m) {
        const uint8_t o = ml_output(ml_now(), m);
        if (o) mask |= (uint8_t)(1u << (o - 1u));
    }
    return mask;
}

void with_motors_init(uint8_t (*kill_take)(void), void (*on_event)(const fc_event_t *e))
{
    const mout_port_t port = {
        .ready = dshot_tim_ready, .start = dshot_tim_start, .abort = dshot_tim_abort, .cut = dshot_tim_cut,
        .cycles = cycles, .cycles_us = CLOCK_CPU_HZ / 1000000u, .kill_pending = ba_kill_pending, .bridge_ok = ba_healthy,
        .tlm_read = esc_uart_init() == 0 ? esc_uart_read : NULL, .tlm_outputs = outputs_used()
    };
    mout_init(&port, &s_frames, outputs_start(), CLOCK_TIM_HZ);
    fc_config_t c;
    memset(&c, 0, sizeof c);
    c.n_motors = ml_now()->layout->n;
    c.motors_built = 1u;
    c.motors_arm = arm_outputs;
    c.motor_test = test_hook;
    c.motor_tone = tone_hook;
    c.board_refusal = refusal;
    c.kill_take = kill_take;
    c.batt_monitor = BATT_ENABLE;
    c.esc_tlm = with_motors_tlm;
#if BATT_ENABLE
    c.esc_amps = esc_amps;
#endif
    c.usb_host = usbl_host;                          /* no arming with a cable to a PC (ADR 0009) */
    c.on_event = on_event;
    fc_init(&c);
}
