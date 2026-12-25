/**
 * @file  no_arm.c
 * @brief The flight core that cannot arm (see no_arm.h).
 */
#include "no_arm.h"
#include "fc_core.h"
#include <string.h>

static uint8_t cable(void) { return 1u; }

static void refuse(void) { fc_set_ground_info(0u, 1u, 1u); }     /* checks not ready, battery failed, calibrating */

void no_arm_init(void)
{
    fc_config_t c;
    memset(&c, 0, sizeof c);
    c.n_motors = 4u;
    c.usb_host = cable;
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
