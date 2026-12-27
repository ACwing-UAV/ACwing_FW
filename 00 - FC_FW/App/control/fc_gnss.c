/**
 * @file  fc_gnss.c
 * @brief Flight core: home, and the loss of the GNSS position (HANDOVER_FW §6, fsGpsLost).
 */
#include "fc_int.h"

/* ================================================================ home */
/* The place of the arming; when the position comes later, the place where the drone still stands. Never in the air: a
 * drone that finds its position 100 m away would call that place home. */
void fci_home_service(void)
{
    if (!fc.armed) { fc.home_set = 0u; return; }
    if (fc.home_set || !gnss() || fc.took_off) return;
    fc.home[0] = fc.v.pos[0]; fc.home[1] = fc.v.pos[1];
    fc.home_set = 1u;
    fci_event(PV2_EV_INFO, PV2_E_HOME_SET, (int32_t)(fc.v.pos_sd * 10.0f + 0.5f));
}

uint8_t fci_home_vector(float d[2])
{
    if (!home_set() || !gnss()) return 0u;
    d[0] = fc.home[0] - fc.v.pos[0]; d[1] = fc.home[1] - fc.v.pos[1];
    return 1u;
}

/* ================================================================ position lost */
/* the pilot was in POS_HOLD: on with the flow if it measures here, else the height only, or a landing */
static void without_position(void)
{
    const int act = (int)(PARAM(P_FS_GPS_LOST) + 0.5f);
    if (act == 2) { fc.autom = PV2_AUTO_LAND; fc.touch_ms = 0u; fr_cause(&fc.rec, FR_GPS); return; }
    if (act == 0 && fc.v.flow_usable && fc.v.flow_q != 0xFFu && fc.v.flow_q >= FC_FLOW_LOST_Q) return;
    fc.mode = PV2_MODE_ALT_HOLD; fc.h_sp = fc.v.h;
    fci_event(PV2_EV_INFO, PV2_E_MODE_CHANGED, fc.mode);
}

/* an automatic action goes on: with the flow, or level, and then it drifts with the wind */
void fci_gps_failsafe(void)
{
    const uint8_t now = gnss(), had = fc.gps_used;
    const uint8_t flying = (uint8_t)(fc.armed && fci_off_ground());
    fc.gps_used = (uint8_t)(flying && now);
    if (now || !flying) { fc.failsafe &= (uint8_t)~PV2_FS_GPS; return; }
    if (!had || fc.area_indoor) return;
    fc.failsafe |= PV2_FS_GPS;
    if (!fc.pos_bad) fci_event(PV2_EV_WARN, PV2_E_GPS_LOST, fc.v.heading_bad ? PV2_GPS_LOST_HEADING : PV2_GPS_LOST_FIX);
    if (fc.mode == PV2_MODE_POS_HOLD && fc.autom == PV2_AUTO_NONE) without_position();
}
