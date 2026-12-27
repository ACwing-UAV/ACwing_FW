/**
 * @file  fc_sticks.c
 * @brief Flight core: who flies and with which sticks (input_arb.c), HOLD cancelled by them.
 */
#include "fc_int.h"

/* the app RC, as the input arbitration wants it */
static void read_app_rc(void)
{
    appl_rc_t rc;
    uint32_t  t;
    if (!appl_rc_read(&rc, &t)) return;
    fc.app.have = 1u; fc.app.thr = rc.thr; fc.app.yaw = rc.yaw; fc.app.pitch = rc.pitch; fc.app.roll = rc.roll; fc.app.t_ms = t;
}

/* who flies (input_arb.c) and with which sticks */
static void arbitrate(uint32_t now)
{
    rc_state_t radio;
    memset(&radio, 0, sizeof radio);
    const uint8_t have_radio = rc_input_read(&radio);
    ia_out_t o;
    ia_step(now, fc.armed, &fc.app, &radio, &o);
    if (o.took_control) fci_event(PV2_EV_WARN, PV2_E_RADIO_OVERRIDE, 0);
    fc.radio_ctrl = o.radio;
    fc.radio = radio;
    fc.radio_took = o.took_control;
    fc.rc = o.sticks;
    fc.radio_sil = have_radio ? age_ms(now, radio.t_ms) : UINT32_MAX;
}

void fci_update_sticks(uint32_t now)
{
    read_app_rc();
    arbitrate(now);
    fc.rc_stale = (uint8_t)(!fc.rc.have || age_ms(now, fc.rc.t_ms) > FC_RC_STALE_MS);
    if (!fc.rc_stale) {
        fc.stick[0] = (float)fc.rc.thr   / 1000.0f;
        fc.stick[1] = (float)fc.rc.yaw   / 1000.0f;
        fc.stick[2] = (float)fc.rc.pitch / 1000.0f;
        fc.stick[3] = (float)fc.rc.roll  / 1000.0f;
        fc.last_thr = fc.stick[0];
    } else {
        /* stale RC: the last mode's neutral -- level attitude, no yaw rate; altitude hold modes: centre stick = hold
         * altitude; otherwise keep the last collective (no altitude sensor to do better). On the ground the collective
         * goes to idle, so that a stick left up (cockpit closed, then slide-to-arm) never lifts the drone off (§6) */
        fc.stick[0] = hold_mode() ? 0.0f : ((fc.armed && fc.in_air) ? fc.last_thr : -1.0f);
        fc.stick[1] = fc.stick[2] = fc.stick[3] = 0.0f;
    }
}

/* HOLD is cancelled by a stick moved by more than 30 % (§7.5). Yaw, pitch and
 * roll spring to the centre; the throttle counts as a change from where it was
 * when HOLD began: in ACRO / ANGLE it is the collective and does not stand at
 * the centre, so an absolute test would cancel HOLD at once. */
static int stick_moved(void)
{
    if (fc.rc_stale) return 0;
    const int16_t v[3] = { fc.rc.yaw, fc.rc.pitch, fc.rc.roll };
    for (int i = 0; i < 3; ++i) if (v[i] > FC_STICK_CANCEL || v[i] < -FC_STICK_CANCEL) return 1;
    return fabsf((float)fc.rc.thr / 1000.0f - fc.hold_thr) > (float)FC_STICK_CANCEL / 1000.0f;
}

/* pitch or roll out of the centre */
static int pushed(void)
{
    return fc.rc.pitch > FC_STICK_CANCEL || fc.rc.pitch < -FC_STICK_CANCEL || fc.rc.roll > FC_STICK_CANCEL || fc.rc.roll < -FC_STICK_CANCEL;
}

/* the pilot cancels HOLD (and RTH, if allowed) with the sticks */
void fci_stick_cancel(void)
{
    /* HOLD began: the throttle stick at that moment is the reference */
    if (fc.autom == PV2_AUTO_HOLD && !fc.hold_prev) fc.hold_thr = fc.stick[0];
    fc.hold_prev = (uint8_t)(fc.autom == PV2_AUTO_HOLD);

    if (!fc.armed || !fc.in_air || !fci_pilot_link_ok()) return;
    if (fc.sticks_wait && !fc.rc_stale && !pushed()) fc.sticks_wait = 0u;
    if (fc.sticks_wait) return;
    if (fc.autom == PV2_AUTO_HOLD && stick_moved()) fc.autom = PV2_AUTO_NONE;
    if (fc.autom == PV2_AUTO_RTH && PARAM(P_RTH_STICK_CANCEL) > 0.5f &&
        !fc.rc_stale && pushed())
        fc.autom = PV2_AUTO_NONE;
}
