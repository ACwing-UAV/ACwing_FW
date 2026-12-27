/**
 * @file  pilot.c
 */
#include "pilot.h"
#include "app_task.h"
#include "batt_board.h"
#include "board_pins.h"
#if MCUBOOT
#include "boot_slot.h"
#include "fw_board.h"
#endif
#include "drone_tlm.h"
#include "fault.h"
#include "log_task.h"
#include "motor_select.h"
#include "proto_v2.h"
#include "rc_task.h"
#include "stm32h7xx.h"
#if MOTORS_ENABLE
#include "with_motors.h"
#endif
#include <string.h>

#define OUTPUTS 8u                /* two 4-in-1 ESCs */

static const cal_set_t *s_saved;

void pilot_load(void)
{
    static const float no_offset[3];                /* until the first calibration */
    s_saved = app_task_boot(no_offset);
    (void)ml_boot(OUTPUTS);
}

void pilot_start(void (*mem_health)(uint16_t *heap, uint16_t *stack, char task[4]), uint32_t restart)
{
    const volatile uint32_t *const uid = (const volatile uint32_t *)UID_BASE;
    app_task_cfg_t c;
    memset(&c, 0, sizeof c);
    c.hw_rev = BOARD_HW_REV;
    c.motor_outputs = OUTPUTS;
    c.n_motors = ml_now()->layout->n;
    c.motors_built = MOTORS_ENABLE;
    for (unsigned i = 0; i < 3u; ++i) c.uid[i] = uid[i];
    c.get_init = drone_tlm_get_init;
    c.mem_health = mem_health;
    c.log_pct = log_task_pct;
    c.restart = restart;
#if MCUBOOT
    c.fw = fw_board_start();
    c.boot_confirm = boot_slot_confirm;
#endif
#if MOTORS_ENABLE
    c.esc_tlm = with_motors_tlm;
#endif
#if BATT_ENABLE
    c.batt_monitor = 1u;
    c.board_sensors = PV2_S_CURRENT;
    batt_board_start(s_saved);
#endif
    if (app_task_start(&c) != 0) fault_stop(FAULT_HEAP);
    rc_task_start();
}
