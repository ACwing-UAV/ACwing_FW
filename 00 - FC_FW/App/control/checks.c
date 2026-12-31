/**
 * @file  checks.c
 * @brief CHECKS items (see checks.h). Reference: checks() in simDrone.ts.
 */
#include "checks.h"
#include "imu_spare.h"
#include <string.h>

static void put(pv2_check_t *it, uint8_t id, uint8_t st, int32_t v)
{
    it->id = id;
    it->state = st;
    const int16_t s = (int16_t)(v > 32767 ? 32767 : (v < -32768 ? -32768 : v));
    memcpy(&it->value, &s, sizeof s);
}

uint8_t checks_build(const checks_in_t *in, pv2_check_t *it, uint8_t *ready, uint8_t *battery_fail)
{
    const uint16_t S = in->sensors;
    const uint32_t done = in->cal_done_mask;
    uint8_t n = 0;

    /* 1 battery: average cell mV; FAIL < battCrit, WARN < battWarn (§9) */
    if (!in->batt_monitor) put(&it[n++], PV2_CHK_BATTERY, PV2_CK_NA, 0);
    else if (in->batt_stale) put(&it[n++], PV2_CHK_BATTERY, PV2_CK_FAIL, 0);     /* monitor stopped */
    else if (!in->batt_present) put(&it[n++], PV2_CHK_BATTERY, PV2_CK_WARN, 0);  /* USB only: motors unpowered */
    else {
        const float c = in->batt_cell_v;
        uint8_t st = PV2_CK_OK;
        if (c < in->batt_warn || in->batt_level >= PV2_BATT_LOW) st = PV2_CK_WARN;
        if (c < in->batt_crit || in->batt_level >= PV2_BATT_CRITICAL) st = PV2_CK_FAIL;
        put(&it[n++], PV2_CHK_BATTERY, st, (int32_t)(c * 1000.0f + 0.5f));
    }

    /* 2 IMU & level: FAIL if the IMU is missing, the accelerometer was never calibrated, the two IMUs do not agree or the
     * first one stopped in flight. Without the spare it flies as a board with one IMU: WARN */
    {
        uint8_t st = in->imu_note ? PV2_CK_WARN : PV2_CK_OK;
        if (!in->imu_ok || !(done & (1u << (PV2_CAL_ACCEL - 1u))) || (in->imu_note & (ISP_NOTE_DIFFER | ISP_NOTE_USED))) st = PV2_CK_FAIL;
        put(&it[n++], PV2_CHK_IMU, st, in->imu_note);
    }

    /* 3 compass: WARN above 15 % interference, without a calibration, when it does not measure or the two do not agree */
    if (!(S & (PV2_S_MAG_FC | PV2_S_MAG_GPS))) put(&it[n++], PV2_CHK_COMPASS, PV2_CK_NA, 0);
    else {
        int32_t i = (int32_t)(in->mag_interf_pct + 0.5f);
        const uint8_t never = !(done & (1u << (PV2_CAL_COMPASS - 1u)));
        uint8_t st = (i > 15 || never || in->mag_lost || in->mag_differ) ? PV2_CK_WARN : PV2_CK_OK;
        if (never && (S & PV2_S_GNSS) && in->gnss_nav) st = PV2_CK_FAIL;   /* GNSS navigation needs it */
        if (i > 255) i = 255;
        if (in->mag_differ) i |= PV2_CHKV_COMPASS_DIFFER;
        if (in->mag_lost)   i |= PV2_CHKV_COMPASS_LOST;
        put(&it[n++], PV2_CHK_COMPASS, st, i);
    }

    /* 4 GNSS: WARN below a 3D fix or CHECKS_GNSS_MIN_SATS; 5 home: WARN until set. N/A without the GPS board.
     * Both are WARN, never FAIL: the drone flies without them, but it does not hold its position. */
    if (!(S & PV2_S_GNSS)) {
        put(&it[n++], PV2_CHK_GNSS, PV2_CK_NA, 0);
        put(&it[n++], PV2_CHK_HOME, PV2_CK_NA, 0);
    } else {
        put(&it[n++], PV2_CHK_GNSS,
            (in->gnss_fix < 3u || in->gnss_sats < CHECKS_GNSS_MIN_SATS) ? PV2_CK_WARN : PV2_CK_OK, in->gnss_sats);
        put(&it[n++], PV2_CHK_HOME, in->home_set ? PV2_CK_OK : PV2_CK_WARN,
            in->home_set ? (int32_t)(in->home_sd * 10.0f + 0.5f) : 0);
    }
    /* 6 RC receiver: N/A until one has been seen; WARN with the link lost, LQ < 70 % or without a KILL switch */
    if (!in->rc_ever) put(&it[n++], PV2_CHK_RADIO, PV2_CK_NA, 0);
    else {
        const uint8_t lq = in->rc_valid ? (in->rc_lq == 0xFFu ? 100u : in->rc_lq) : 0u;
        put(&it[n++], PV2_CHK_RADIO, (lq < 70u || !in->rc_kill) ? PV2_CK_WARN : PV2_CK_OK, lq | (in->rc_kill ? 0 : PV2_CHKV_RADIO_NO_KILL));
    }

    /* 7 EKF */
    put(&it[n++], PV2_CHK_EKF,
        !in->est_running ? PV2_CK_FAIL : (in->att_unc_deg > 3.0f ? PV2_CK_WARN : PV2_CK_OK), 0);

    /* 8 geofence / failsafe: without an altitude estimate the altitude fence
     * cannot be enforced -> WARN */
    {
        const uint8_t alt = (S & (PV2_S_BARO | PV2_S_TOF)) != 0u && in->alt_valid;
        const int32_t v = (S & PV2_S_GNSS) ? (int32_t)in->gf_max_dist : (int32_t)in->gf_max_alt;
        put(&it[n++], PV2_CHK_FAILSAFE, alt ? PV2_CK_OK : PV2_CK_WARN, v);
    }

    /* 9 optical flow. On the ground the sensor is below its 80 mm minimum
     * height, so the quality is low by design: only the sensor is checked.
     * In the air: WARN below 50 % quality. */
    if (!(S & PV2_S_FLOW)) put(&it[n++], PV2_CHK_FLOW, PV2_CK_NA, 0);
    else {
        const uint8_t q = (in->flow_q == 0xFFu) ? 0u : in->flow_q;
        uint8_t st;
        if (!in->flow_ok)    st = PV2_CK_WARN;
        else if (!in->in_air) st = PV2_CK_OK;
        else                 st = (q < 50u) ? PV2_CK_WARN : PV2_CK_OK;
        put(&it[n++], PV2_CHK_FLOW, st, q);
    }

    /* 10 throttle low on the active input (§7.1) */
    {
        const uint8_t high = in->rc_fresh && in->rc_thr > (in->hold_mode ? 100 : -900);
        put(&it[n++], PV2_CHK_THROTTLE, high ? PV2_CK_FAIL : PV2_CK_OK, 0);
    }

    /* 11 calibration: low byte required, high byte recommended (bit = type - 1) */
    {
        uint8_t req = 0, rec = 0;
        if (!(done & (1u << (PV2_CAL_ACCEL - 1u)))) req |= 1u << (PV2_CAL_ACCEL - 1u);
        if (!(done & (1u << (PV2_CAL_LEVEL - 1u)))) rec |= 1u << (PV2_CAL_LEVEL - 1u);
        if (!(done & (1u << (PV2_CAL_GYRO  - 1u)))) rec |= 1u << (PV2_CAL_GYRO - 1u);
        if ((S & (PV2_S_MAG_FC | PV2_S_MAG_GPS)) &&
            (!(done & (1u << (PV2_CAL_COMPASS - 1u))) || in->mag_interf_pct > 30.0f || in->mag_differ))
            rec |= 1u << (PV2_CAL_COMPASS - 1u);
        put(&it[n++], PV2_CHK_CALIBRATION, req ? PV2_CK_FAIL : (rec ? PV2_CK_WARN : PV2_CK_OK),
            (int32_t)((uint16_t)req | ((uint16_t)rec << 8)));
    }

    /* 12 USB: a cable to a PC must not be in the drone when it arms (ADR 0009) */
    put(&it[n++], PV2_CHK_USB, in->usb_host ? PV2_CK_FAIL : PV2_CK_OK, 0);

    /* 13 thrust margin (ADR 0010 §4): the hover thrust, % of the highest one at the present cell voltage */
    if (!in->frame_ok)
        put(&it[n++], PV2_CHK_THRUST, PV2_CK_FAIL, 0);          /* no frame profile: nothing to compare with */
    else if (in->layout != 0)
        put(&it[n++], PV2_CHK_THRUST, PV2_CK_FAIL, in->layout); /* motor_select.h: ML_BAD, ML_RESTART, ML_ESC_LOST */
    else if (!in->batt_monitor || in->batt_stale || !in->batt_present || !(in->batt_cell_v > 2.5f))
        put(&it[n++], PV2_CHK_THRUST, PV2_CK_NA, 0);
    else {
        const float need = (in->thr_top > 0.01f) ? in->hover / in->thr_top : 9.99f;
        put(&it[n++], PV2_CHK_THRUST, need > CHECKS_THRUST_MARGIN ? PV2_CK_WARN : PV2_CK_OK, (int32_t)(need * 100.0f + 0.5f));
    }

    uint8_t rdy = 1, bf = 0;
    for (uint8_t k = 0; k < n; ++k) {
        if (it[k].state == PV2_CK_FAIL) rdy = 0;
        if (it[k].id == PV2_CHK_BATTERY && it[k].state == PV2_CK_FAIL) bf = 1;
    }
    *ready = rdy;
    *battery_fail = bf;
    return n;
}
