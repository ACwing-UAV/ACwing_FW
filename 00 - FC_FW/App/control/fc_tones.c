/**
 * @file  fc_tones.c
 * @brief Flight core: the motors as a loudspeaker on the ground (motor_tones.h), and the command FIND.
 *
 * Silent, whatever the reason: armed, in a motor test, in a calibration, during a firmware update or a write to the flash,
 * with a PC on the cable, with the KILL switch of the radio on, and after a KILL until the next ARM or FIND.
 * `motorTones` 0 switches off all of them but FIND, which is an order.
 */
#include "fc_int.h"
#include "motor_select.h"

/* motors out of the mixer until the restart, and the ones that stopped since the last ARM */
static uint8_t faulty(void)
{
    const ml_left_t *const left = ml_left();
    uint8_t mask = fc.bad_motors;
    if (!left) return mask;
    uint8_t here = 0u;
    for (uint8_t i = 0u; i < left->layout.n; ++i) here |= (uint8_t)(1u << (left->motor[i] - 1u));
    return (uint8_t)(mask | (((1u << ml_now()->layout->n) - 1u) & ~(unsigned)here));
}

/* ---- a flight that ended without a link: nobody knows where the drone is ---- */
enum { LOST_NO = 0, LOST_MAYBE, LOST_YES };

static uint8_t silent_for(uint32_t ms) { return (uint8_t)(fc.silence > ms && fc.radio_sil > ms); }

void fci_tones_flight_end(uint8_t cause)
{
    if (!fc.took_off) return;
    fc.end_ms = fc.now;
    if (silent_for(FC_FS_SHORT_MS)) fc.lost = LOST_YES;
    else if (cause == PV2_DISARM_CRASH) fc.lost = LOST_MAYBE;      /* the link may go a moment later: behind grass, antenna below */
}

static uint8_t lost(uint32_t now)
{
    if (fc.lost == LOST_MAYBE) {
        if (silent_for(FC_LOST_MS)) fc.lost = LOST_YES;
        else if (now - fc.end_ms > FC_CRASH_LINK_MS) fc.lost = LOST_NO;
    }
    if (fc.lost == LOST_YES && !silent_for(FC_LINK_BACK_MS)) fc.lost = LOST_NO;      /* found: until the next flight */
    return (uint8_t)(fc.lost == LOST_YES && silent_for(FC_LOST_MS));
}

/* ---- FIND ---- */
void fci_tones_refused(void) { fc.refused = 1u; }

void fci_tones_stop(void) { fc.find = 0u; }

void fci_tones_kill(void) { fc.find = 0u; fc.tone_mute = 1u; }

uint8_t fci_find_refusal(void)
{
    if (fc.armed)       return PV2_R_ARMED;
    if (fc.calibrating) return PV2_R_CALIBRATING;
    if (fc.radio_kill)  return PV2_R_RADIO_KILL;
    if (fc.fw_busy)     return PV2_R_FW_UPDATE;
    if (g_fc_cfg.usb_host && g_fc_cfg.usb_host()) return PV2_R_USB_CONNECTED;
    return g_fc_cfg.motor_tone ? PV2_R_NONE : PV2_R_MOTORS_DISABLED;
}

void fci_find(uint8_t seconds, uint32_t now)
{
    fc.find = (uint8_t)(seconds != 0u);
    fc.find_until = now + 1000u * (uint32_t)seconds;
    fc.tone_mute = 0u;
}

/* ---- one step ---- */
static uint8_t quiet(void)
{
    return (uint8_t)(fc.in_air || fc.test_motor || fc.calibrating || fc.fw_busy || fc.flash_busy || fc.radio_kill || fc.kill_wait ||
                     fc.tone_mute || (g_fc_cfg.usb_host && g_fc_cfg.usb_host()));
}

void fci_tones(uint32_t now)
{
    const uint8_t refused = fc.refused;
    fc.refused = 0u;
    if (fc.armed || !g_fc_cfg.motor_tone) return;
    if (fc.find && (int32_t)(now - fc.find_until) >= 0) fc.find = 0u;
    mtn_in_t in = { .find = fc.find, .lost = lost(now) };
    if (PARAM(P_MOTOR_TONES) < 0.5f) {
        in.lost = 0u;
    } else {
        in.refused = refused;
        in.batt = (uint8_t)(g_fc_cfg.batt_monitor && !fc.batt_stale && fc.batt_present && fc.batt_level >= PV2_BATT_CRITICAL);
        in.motors = faulty();
    }
    const mtn_out_t o = mtn_step(&fc.tones, &in, now);
    if (o.tone == MTN_NONE || quiet()) return;
    if (g_fc_cfg.motor_tone(o.motor, o.tone)) mtn_played(&fc.tones, &o, now);
}
