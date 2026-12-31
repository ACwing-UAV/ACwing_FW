/**
 * @file  app_cal.c
 * @brief Calibrations: CAL_* commands, samples, readings, what takes effect (see app_int.h).
 */
#include "app_int.h"
#include "app_link.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "rc_input.h"
#include <string.h>

#define CAL_LINK_ABORT_MS 3000u   /* calibration aborted when the app is silent           */

static uint32_t s_t_calib;

static uint32_t bit(uint8_t type) { return 1u << (type - 1u); }

static void send_calib(void)
{
    const size_t n = cal_frame(app.frame, sizeof app.frame);
    app_tx(app.frame, n);
}

/* STICKS calibration -> rc_input (taken over by the RcTask) */
void app_sticks_apply(const cal_sticks_t *c)
{
    rc_cal_t r;
    memcpy(r.centre, c->centre, sizeof r.centre);
    memcpy(r.min, c->min, sizeof r.min);
    memcpy(r.max, c->max, sizeof r.max);
    rc_input_set_cal(&r);
}

/* calibration apply hook (calib_mgr -> ImuTask, BATTERY -> BattTask) */
void app_cal_apply(uint8_t type, const cal_set_t *set)
{
    if (type == PV2_CAL_BATTERY) (void)batt_task_post_scales(set->battery.scale_v, set->battery.scale_i);
    else if (type == PV2_CAL_STICKS) app_sticks_apply(&set->sticks);
    else (void)fsh_apply_post(type, set);
}

/* RC receiver readings for the STICKS calibration */
uint8_t app_cal_rc(uint16_t stick_us[4], uint16_t aux_us[4])
{
    rc_state_t r;
    memset(&r, 0, sizeof r);
    if (!rc_input_read(&r) || !r.valid) return 0u;
    memcpy(stick_us, r.stick_us, sizeof r.stick_us);
    memcpy(aux_us, r.aux_us, sizeof r.aux_us);
    return 1u;
}

/* MOTORS calibration: the motor MOTOR_TEST is spinning now (cal_motors.c follows it) */
uint8_t app_cal_test_motor(void)
{
    fc_state_t f;
    fc_snapshot(&f);
    return f.test_motor;
}

/* BATTERY calibration readings */
void app_cal_batt(float *vbat, float *used, float *scale_i)
{
    *vbat = app_batt().vbat;
    *used = app.img.batt_used_mah;
    *scale_i = app.img.batt_used_scale_i;
}

/* after a flight: keep its charge for the BATTERY calibration (§10.6) */
void app_battery_flight(void)
{
    if (!app.cfg.batt_monitor) return;
    batt_flight_t fl;
    memset(&fl, 0, sizeof fl);
    batt_task_last_flight(&fl);
    if (fl.count == app.fl_count) return;
    app.fl_count = fl.count;
    if (fl.used_mah < 20.0f || app_armed()) return;       /* not a flight worth keeping */
    cfg_image_t *im = app_image_begin();
    im->batt_used_mah = fl.used_mah;
    im->batt_used_scale_i = fl.scale_i;
    (void)app_image_commit();                             /* disarmed: flash write allowed */
}

void app_calibration(uint32_t now)
{
    cal_sample_t smp;
    while (fsh_cal_pop(&smp)) cal_feed(&smp, now);
    cal_tick(now);
    /* lost app link: abort, the previous values are kept (§10) */
    if (cal_active() && (app.cal_link == LINK_USB ? !app.usb_now
                                                  : appl_silence_ms(now, FC_FS_SHORT_MS + 1u) > CAL_LINK_ABORT_MS)) {
        uint8_t why;
        (void)cal_abort(&why);
    }
    g_fsh_cal_want = cal_wants_samples();
    if (cal_take_changed()) { send_calib(); s_t_calib = now + 100u; }
    else if (cal_active() && app_due(now, &s_t_calib, 100u)) send_calib();
}

/* CAL_*: 1 = it was one of them */
uint8_t app_cal_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    uint8_t why = PV2_R_NONE, res;
    switch (op) {
    case PV2_OP_CAL_START:
        if (plen < 1u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        res = cal_start(p[0], plen >= 2u ? p[1] : 0u, app_armed(), now, &why);
        app_ack(op, seq, res, why);
        if (res == PV2_ACK_OK) {
            app.cal_link = app.link;
            fc_set_ground_info(app.ready, app.batt_fail, 1u);    /* an ARM right behind it is refused */
            send_calib();
        }
        return 1u;
    case PV2_OP_CAL_CAPTURE:
        app_ack(op, seq, cal_capture(now, &why), why);
        return 1u;
    case PV2_OP_CAL_ABORT:
        app_ack(op, seq, cal_abort(&why), why);
        send_calib();
        return 1u;
    case PV2_OP_CAL_SAVE: {
        res = cal_save_check(&why);
        if (res != PV2_ACK_OK) { app_ack(op, seq, res, why); return 1u; }
        const uint8_t t = cal_type();
        cfg_image_t *im = app_image_begin();
        /* the set saved until now becomes the backup of this type */
        cal_copy_type(&im->bak, &im->cal, t);
        im->bak_mask |= bit(t);
        cal_copy_type(&im->cal, cal_result(), t);
        im->cal.done_mask |= bit(t);
        if (app_image_commit() != 0) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return 1u; }   /* RAM unchanged */
        app.cal.done_mask |= bit(t);
        cal_saved();
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_calib();
        app_send_event(PV2_EV_INFO, PV2_E_CALIB_DONE, t, now);
        return 1u;
    }
    case PV2_OP_CAL_RESTORE: {
        if (plen < 1u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        const uint8_t t = p[0];
        if (t < PV2_CAL_ACCEL || t > PV2_CAL_STICKS) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        if (app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return 1u; }
        if (cal_running()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_CALIBRATING); return 1u; }
        if (!(app.img.bak_mask & bit(t))) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return 1u; }
        cfg_image_t *im = app_image_begin();
        cal_copy_type(&im->cal, &app.img.bak, t);       /* swap: a second RESTORE undoes it */
        cal_copy_type(&im->bak, &app.img.cal, t);
        if (app_image_commit() != 0) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return 1u; }
        cal_copy_type(&app.cal, &app.img.cal, t);
        app_cal_apply(t, &app.cal);
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        return 1u;
    }
    case PV2_OP_CAL_SET_REF:
        if (plen < 6u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        app_ack(op, seq, cal_set_ref(p[0], p[1], pv2_rd_f32(&p[2]), &why), why);
        return 1u;
    default:
        return 0u;
    }
}
