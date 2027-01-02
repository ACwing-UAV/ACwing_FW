/**
 * @file  sitl_pilot.c
 * @brief A pilot who works alone, for who tries programs (--pilot): arms, takes off to 1 m, allows the program. When the program is over,
 *        lands if the program did not, and after a while begins again.
 */
#include "sitl.h"
#include "fc_core.h"
#include "proto_v2.h"
#include <stdio.h>
#include <string.h>

#define READY_MS 5000u                          /* the sensors have settled */

static unsigned s_radius;
static uint8_t  s_allowed;
static uint32_t s_next = READY_MS;

static uint32_t act(const fc_state_t *f)        /* ms before the next look */
{
    if (!f->armed) { s_allowed = 0u; (void)phone_command("arm"); return 3000u; }
    if (!f->in_air) { if (f->autom == PV2_AUTO_NONE && !s_allowed) (void)phone_command("takeoff 1"); return 3000u; }
    if (f->autom != PV2_AUTO_NONE && f->autom != PV2_AUTO_HOLD) return 500u;
    if (s_allowed) { (void)phone_command("land"); return 500u; }
    char line[24];
    (void)snprintf(line, sizeof line, "guided 1 %u", s_radius);
    (void)phone_command(line);
    s_allowed = 1u;
    return 500u;
}

void pilot_start(unsigned radius_m) { s_radius = radius_m; }
void pilot_step(uint32_t ms)
{
    fc_state_t f;
    if (!s_radius || ms < s_next) return;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    s_next = ms + act(&f);
}
