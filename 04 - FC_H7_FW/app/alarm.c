/**
 * @file  alarm.c
 * @brief Red LED and buzzer (see alarm.h).
 */
#include "alarm.h"
#include "proto_v2.h"

/* bit 0 first */
static const struct { uint16_t red, buzzer; } k_pattern[ALARM_NONE + 1] = {
    [ALARM_BATT_EMPTY] = { 0x5555u, 0x5555u },      /* four a second, both: land now             */
    [ALARM_MOTOR]      = { 0x5555u, 0x000Fu },      /* four a second, one long beep              */
    [ALARM_BROKEN]     = { 0xFFFFu, 0x0000u },      /* fixed: it does not arm                    */
    [ALARM_BATT_LOW]   = { 0x0F0Fu, 0x0005u },      /* one a second, two short beeps             */
    [ALARM_RESTARTED]  = { 0x0005u, 0x0000u },      /* two flashes: read the reason in the app   */
    [ALARM_NONE]       = { 0x0000u, 0x0000u },
};

static alarm_id_t choose(alarm_t *a, const alarm_in_t *in)
{
    a->no_est_ms = in->est_running ? 0u : a->no_est_ms + (a->no_est_ms < ALARM_NO_EST_MS ? ALARM_SLOT_MS : 0u);
    if (in->batt_level >= PV2_BATT_CRITICAL) return ALARM_BATT_EMPTY;
    if (in->motor_lost) return ALARM_MOTOR;
    if (in->board_bad || a->no_est_ms >= ALARM_NO_EST_MS) return ALARM_BROKEN;
    if (in->batt_level == PV2_BATT_LOW) return ALARM_BATT_LOW;
    return in->fault_restart ? ALARM_RESTARTED : ALARM_NONE;
}

alarm_out_t alarm_step(alarm_t *a, const alarm_in_t *in)
{
    const alarm_id_t id = choose(a, in);
    if (id != a->id) { a->id = id; a->slot = 0u; }          /* a new alarm starts from its first slot */
    const alarm_out_t o = { (uint8_t)((k_pattern[id].red >> a->slot) & 1u), (uint8_t)((k_pattern[id].buzzer >> a->slot) & 1u) };
    a->slot = (uint8_t)((a->slot + 1u) % ALARM_SLOTS);
    return o;
}
