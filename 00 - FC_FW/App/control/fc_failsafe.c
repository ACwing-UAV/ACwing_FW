/**
 * @file  fc_failsafe.c
 * @brief Flight core: failsafes (HANDOVER_FW §6). Each one decides an automatic action and says why.
 */
#include "fc_int.h"
#include "motor_select.h"
#include "spsc.h"

/* the pilot in control is connected (stick-cancel of HOLD / RTH) */
uint8_t fci_pilot_link_ok(void)
{
    if (fc.radio_ctrl) return (uint8_t)(!rfs_active() && !fc.rc_stale);
    return (uint8_t)(fc.silence < FC_LINK_BACK_MS && !(fc.failsafe & PV2_FS_APP_LINK));
}

/* a battery failsafe is flying the drone down: other failsafes do not take over */
static uint8_t batt_owns_auto(void)
{
    return (uint8_t)((fc.failsafe & PV2_FS_BATTERY) && (fc.autom == PV2_AUTO_LAND || fc.autom == PV2_AUTO_RTH));
}

/* failsafe action value -> automatic action; RTH without GNSS + home -> land */
static uint8_t fs_action(int p_idx)
{
    const int a = (int)(PARAM(p_idx) + 0.5f);
    if (a == 2) return rth_ready() ? PV2_AUTO_RTH : PV2_AUTO_LAND;
    if (a == 1) return PV2_AUTO_LAND;
    return PV2_AUTO_HOLD;
}

/* a failsafe action begins; a landing or a return that runs goes on */
static void fs_start(uint8_t action)
{
    const uint8_t next = ht_keep(fc.autom, action);
    if (next == PV2_AUTO_LAND && fc.autom != PV2_AUTO_LAND) fc.touch_ms = 0u;
    fc.autom = next;
}

/* ================================================================ the app */
/* the silence of the app while it flies: hover, then the action of fsAppLong; indoors only the flags (land_lock.c lands) */
static void app_link_in_air(uint32_t sil)
{
    if (batt_owns_auto()) {
        /* landing for the battery: the link loss is only flagged */
        if (sil > FC_FS_SHORT_MS) fc.failsafe |= PV2_FS_APP_LINK;
        else if (sil < FC_LINK_BACK_MS) fc.failsafe &= (uint8_t)~PV2_FS_APP_LINK;
        return;
    }
    if (ht_over(sil, fc.area_indoor ? 1e-3f * (float)FC_FS_LONG_MS : PARAM(P_FS_HOVER_TIME)) && !fc.fs_long) {
        if (!fc.area_indoor) { fs_start(ht_then(fs_action(P_FS_APP_LONG))); fr_cause(&fc.rec, FR_APP_LINK); }
        fc.failsafe |= PV2_FS_APP_LINK;
        fc.fs_long = 1u;
        fc.fs_short_hold = 0u;
        fci_event(PV2_EV_ERROR, PV2_E_FAILSAFE_APP_LINK, fc.autom);
    } else if (sil > FC_FS_SHORT_MS && !(fc.failsafe & PV2_FS_APP_LINK)) {
        if (!fc.area_indoor) { fs_start((PARAM(P_FS_APP_SHORT) > 0.5f) ? PV2_AUTO_LAND : PV2_AUTO_HOLD); fr_cause(&fc.rec, FR_APP_LINK); }
        fc.failsafe |= PV2_FS_APP_LINK;
        fc.fs_long = 0u;                      /* a new loss of the link: its long action still has to come */
        fc.fs_short_hold = (uint8_t)(fc.autom == PV2_AUTO_HOLD);
    } else if (sil < FC_LINK_BACK_MS && (fc.failsafe & PV2_FS_APP_LINK)) {
        fc.failsafe &= (uint8_t)~PV2_FS_APP_LINK;
        /* short HOLD only: control back to the pilot. A long action is kept
         * until the pilot changes mode or cancels it. */
        if (!fc.fs_long && fc.fs_short_hold && fc.autom == PV2_AUTO_HOLD) fc.autom = PV2_AUTO_NONE;
        fc.fs_short_hold = 0u;
    }
}

void fci_app_link_failsafe(uint32_t now)
{
    appl_armed(fc.armed);
    /* a GAP disconnection counts as at least the short silence: earlier, never later */
    uint32_t sil = appl_silence_ms(now, FC_FS_SHORT_MS + 1u);
    const uint32_t task = fci_app_task_silence(now);     /* the frames arrive, but nobody executes the commands */
    if (task > sil) sil = task;
    fc.silence = sil;
    if (!fc.armed) return;
    if (fc.radio_ctrl) { fc.failsafe &= (uint8_t)~PV2_FS_APP_LINK; return; }   /* the radio flies: the app link does not matter */

    if (!fc.in_air) {
        /* armed on the ground: disarm after 3 s of silence */
        if (sil > FC_GROUND_DISARM_MS) fci_disarm(PV2_DISARM_APP_LINK);
        return;
    }
    /* indoors: LAND after 1 s, whatever fsAppShort, fsAppLong and the battery say; it stays when the link is back */
    if (ll_silent(&fc.ll, fc.area_indoor, sil) && fc.autom != PV2_AUTO_LAND) { fc.autom = PV2_AUTO_LAND; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_APP_LINK); }
    app_link_in_air(sil);
}

/* ---- the app link works but nobody holds the sticks (rc_gone.h) ---- */
void fci_no_sticks_failsafe(uint32_t dt)
{
    const rcg_in_t in = { (uint8_t)(fc.armed && fc.in_air && !fc.radio_ctrl), (uint8_t)(fc.silence < FC_LINK_BACK_MS),
                          fc.rc_stale, (fc.autom == PV2_AUTO_GUIDED) ? PV2_AUTO_NONE : fc.autom, dt, PARAM(P_FS_HOVER_TIME) };
    switch (rcg_step(&fc.rcg, &in)) {
    case RCG_HOLD: fs_start(PV2_AUTO_HOLD); break;
    case RCG_LAND: fs_start(PV2_AUTO_LAND); fr_cause(&fc.rec, FR_NO_STICKS); break;
    case RCG_BACK: fc.autom = PV2_AUTO_NONE; return;
    default: return;
    }
    fci_event(PV2_EV_ERROR, PV2_E_NO_STICKS, fc.autom);
}

/* ================================================================ the radio */
/* ---- radio failsafe (§6, fsRadio): radio_fs.c decides, this applies ---- */
void fci_radio_failsafe(void)
{
    switch (rfs_step(fc.radio_ctrl, fc.radio_sil, fc.armed, fc.in_air)) {
    case RFS_TRIGGER:
        fc.failsafe |= PV2_FS_RADIO;
        fr_cause(&fc.rec, FR_RADIO);
        if (!batt_owns_auto() && !ll_keeps(&fc.ll, fc.autom == PV2_AUTO_LAND)) fs_start(fs_action(P_FS_RADIO));    /* RTH without GNSS + home -> land */
        fc.rfs_hold = (uint8_t)(fc.autom == PV2_AUTO_HOLD);
        fci_event(PV2_EV_ERROR, PV2_E_FAILSAFE_RADIO, fc.autom);
        break;
    case RFS_BACK:
        fc.failsafe &= (uint8_t)~PV2_FS_RADIO;
        if (fc.rfs_hold && fc.autom == PV2_AUTO_HOLD) fc.autom = PV2_AUTO_NONE;   /* hover only: control back */
        fc.rfs_hold = 0u;
        break;
    case RFS_DISARM:
        fci_disarm(PV2_DISARM_RADIO_LINK);
        break;
    default:
        if (!rfs_active()) { fc.failsafe &= (uint8_t)~PV2_FS_RADIO; fc.rfs_hold = 0u; }
        else if (fc.rfs_hold && fc.autom == PV2_AUTO_HOLD && ht_over(fc.radio_sil, PARAM(P_FS_HOVER_TIME))) {
            fs_start(PV2_AUTO_LAND);                                        /* fsRadio = hover: only for a while */
            fr_cause(&fc.rec, FR_RADIO);
            fc.rfs_hold = 0u;
        }
        break;
    }
}

/* ================================================================ the sensors */
/* ---- ToF lost indoors (tof_watch.h) ---- */
void fci_tof_failsafe(uint32_t dt)
{
    const uint8_t busy = (uint8_t)(fc.autom == PV2_AUTO_LAND || fc.autom == PV2_AUTO_LAUNCH || fc.autom == PV2_AUTO_FLIP);
    tofw_floor(&fc.tofw, fc.v.tof_valid, fc.v.h, fc.v.tof_h);
    if (!tofw_lost(&fc.tofw, (uint8_t)(fc.armed && fc.in_air && fc.area_indoor && !busy),
                   (uint8_t)(fc.v.tof_valid || fc.v.tof_ground), dt)) return;
    fs_start(PV2_AUTO_LAND);
    fr_cause(&fc.rec, FR_TOF);
    fci_event(PV2_EV_ERROR, PV2_E_TOF_LOST, 0);
}

/* ---- flow lost in POS_HOLD without GNSS (§6, fsFlowLost) ---- */
void fci_flow_failsafe(uint32_t dt)
{
    if (!has(PV2_S_FLOW) || gnss()) { fc.failsafe &= (uint8_t)~PV2_FS_FLOW; return; }
    const uint8_t q = fc.have_v ? fc.v.flow_q : 0xFFu;
    const uint8_t bad = (uint8_t)(q == 0xFFu || q < FC_FLOW_LOST_Q || !fc.v.flow_usable);
    /* below the PMW3901 minimum height (on the floor, lift-off, last centimetres of
     * a landing) the flow is invalid by design: not a failure */
    const uint8_t low = (uint8_t)(fc.v.tof_ground || (fc.v.tof_valid && fc.v.tof_h < FC_FLOW_CHECK_H));
    const uint8_t own = (uint8_t)(fc.autom == PV2_AUTO_TAKEOFF || fc.autom == PV2_AUTO_LAND || fc.autom == PV2_AUTO_FLIP ||
                                  fc.autom == PV2_AUTO_LAUNCH);          /* they do without the flow */
    const uint8_t judged = (uint8_t)(!own && !low);
    if (fc.armed && fc.in_air && fc.mode == PV2_MODE_POS_HOLD && judged && bad) {
        fc.flow_bad_ms += dt;
        if (fc.flow_bad_ms > FC_FLOW_LOST_MS && !(fc.failsafe & PV2_FS_FLOW)) {
            fc.failsafe |= PV2_FS_FLOW;
            fci_event(PV2_EV_WARN, PV2_E_FLOW_LOST, 0);
            if (PARAM(P_FS_FLOW_LOST) > 0.5f) { fc.autom = PV2_AUTO_LAND; fr_cause(&fc.rec, FR_FLOW); }
            else { fc.mode = PV2_MODE_ALT_HOLD; fc.h_sp = fc.v.h; }
        }
    } else {
        fc.flow_bad_ms = 0u;
        if ((fc.failsafe & PV2_FS_FLOW) && q != 0xFFu && q >= FC_FLOW_BACK_Q) fc.failsafe &= (uint8_t)~PV2_FS_FLOW;
    }
}

/* ================================================================ the battery */
static void battery_levels(void)
{
    fc_batt_sig_t b;
    while (fci_next_batt(&b)) {
        if (b.level > fc.batt_level) {
            /* crossing a threshold downwards: one event (§11 codes 30/31/32) */
            static const uint8_t lv[4]    = { 0, PV2_EV_WARN, PV2_EV_ERROR, PV2_EV_CRITICAL };
            static const uint16_t code[4] = { 0, PV2_E_BATTERY_LOW, PV2_E_BATTERY_CRITICAL, PV2_E_BATTERY_EMERGENCY };
            if (b.level <= PV2_BATT_EMERGENCY) fci_event(lv[b.level], code[b.level], b.cell_mv);
        }
        fc.batt_level = (b.level <= PV2_BATT_EMERGENCY) ? b.level : PV2_BATT_EMERGENCY;
        fc.batt_present = b.present;
    }
}

/* the BattTask must be alive: its heartbeat is the only proof */
static void battery_heartbeat(uint32_t now)
{
    uint8_t stale = 1u;
    if (fc.batt_hb_set) {
        SPSC_BARRIER();
        stale = (uint8_t)((now - fc.batt_hb_ms) > FC_BATT_STALE_MS);
        fc.batt_have_hb = 1u;
    }
    if (stale && !fc.batt_stale && fc.batt_have_hb)
        fci_event(PV2_EV_ERROR, PV2_E_BATTERY_MONITOR_LOST, 0);
    fc.batt_stale = stale;
}

/* signals from the BattTask, and the failsafes (§6) */
void fci_battery(uint32_t now)
{
    if (!g_fc_cfg.batt_monitor) return;
    battery_levels();
    battery_heartbeat(now);
    if (!fc.armed || !fc.in_air) return;
    if (fc.batt_level >= PV2_BATT_CRITICAL && !(fc.failsafe & PV2_FS_BATTERY)) {
        const uint8_t act = fs_action(P_BATT_CRIT_ACT);
        fc.failsafe |= PV2_FS_BATTERY;
        if (fc.autom != PV2_AUTO_LAND && fc.autom != PV2_AUTO_RTH) { fc.autom = act; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_BATTERY); }
        fc.fs_short_hold = 0u;
        fci_event(PV2_EV_ERROR, PV2_E_FAILSAFE_BATTERY, fc.autom);
    }
    if (fc.batt_level >= PV2_BATT_EMERGENCY && !fc.batt_lock) {
        fc.batt_lock = 1u;
        fc.failsafe |= PV2_FS_BATTERY;
        if (fc.autom != PV2_AUTO_LAND) { fc.autom = PV2_AUTO_LAND; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_BATTERY); }
    }
    if (fc.batt_lock) { fc.autom = PV2_AUTO_LAND; fr_cause(&fc.rec, FR_BATTERY); }          /* nothing but KILL overrides it */
}

/* ================================================================ one ESC of two */
/* a new sample of the currents; unknown when the board does not measure them */
static void esc_currents(ew_in_t *in)
{
    uint32_t ms = 0u;
    in->fresh = (uint8_t)(g_fc_cfg.esc_amps && g_fc_cfg.esc_amps(in->amps, &ms) && ms != fc.esc_ms);
    if (in->fresh) fc.esc_ms = ms;
}

/* X8 and octo X: the motors of the other ESC still fly the drone, with half the thrust (esc_watch.h, ml_without_esc()). The mixer
 * changes to them at this step, and the drone lands at once, whatever else asks for something */
void fci_esc_failsafe(uint8_t est_running, uint32_t dt)
{
    if (!fc.armed || !fc.in_air) { ew_reset(&fc.ew); return; }
    if (!fc.esc_lost) {
        ew_in_t in;
        memset(&in, 0, sizeof in);
        in.judge = (uint8_t)(est_running && fc.have_v && fc.autom != PV2_AUTO_LAUNCH && fc.autom != PV2_AUTO_FLIP);
        esc_currents(&in);
        in.thrust = fc.sp.thrust; in.hover = fc.hover; in.f_g = fc.v.f_g;
        const int8_t e = ew_step(&fc.ew, &in, dt);
        if (e < 0 || !ml_can_lose((uint8_t)e)) return;
        ml_lose((uint8_t)e);
        fc.esc_lost = 1u;
        fc.fs_short_hold = 0u;
        if (fc.autom != PV2_AUTO_LAND) fc.touch_ms = 0u;
        fci_event(PV2_EV_CRITICAL, PV2_E_ESC_LOST, e);
    }
    fc.autom = PV2_AUTO_LAND;
    fr_cause(&fc.rec, FR_ESC);
}
