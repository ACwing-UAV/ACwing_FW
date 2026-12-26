/**
 * @file  no_arm.c
 * @brief The flight core that cannot arm (see no_arm.h).
 */
#include "no_arm.h"
#include "fc_core.h"
#include "proto_v2.h"
#include "usb_link.h"
#include <string.h>

static uint8_t no_motors(uint8_t op) { (void)op; return PV2_R_MOTORS_DISABLED; }

static void refuse(void) { fc_set_ground_info(0u, 1u, 1u); }     /* checks not ready, battery failed, calibrating */

void no_arm_init(uint8_t (*kill_take)(void), void (*on_event)(const fc_event_t *e))
{
    fc_config_t c;
    memset(&c, 0, sizeof c);
    c.n_motors = 4u;
    c.board_refusal = no_motors;
    c.kill_take = kill_take;
    c.batt_monitor = BATT_ENABLE;
    c.usb_host = usbl_host;
    c.on_event = on_event;
    fc_init(&c);
    refuse();
}

uint8_t no_arm_ok(void)
{
    fc_setpoint_t sp;
    refuse();
    fc_setpoint(&sp);
    return (uint8_t)(sp.armed == 0u);
}
