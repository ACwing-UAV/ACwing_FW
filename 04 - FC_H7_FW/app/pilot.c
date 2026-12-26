/**
 * @file  pilot.c
 */
#include "pilot.h"
#include "app_task.h"
#include "board_pins.h"
#include "drone_tlm.h"
#include "fault.h"
#include "motor_select.h"
#include "stm32h7xx.h"
#include <string.h>

#define OUTPUTS 8u                /* two 4-in-1 ESCs */

void pilot_load(void)
{
    static const float no_offset[3];                /* no compass fitted yet */
    (void)app_task_boot(no_offset);
    (void)ml_boot(OUTPUTS);
}

void pilot_start(void (*mem_health)(uint16_t *heap, uint16_t *stack, char task[4]))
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
    if (app_task_start(&c) != 0) fault_stop(FAULT_HEAP);
}
