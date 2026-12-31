/**
 * @file  app_int.h
 * @brief Inside of the AppTask: its state and the functions its files share. Only for the files below.
 *
 *   app_task.c     start, one step (app_step), periodic streams, sensors found, link in control, RTOS task
 *   app_tx.c       frames to the links, ACK, events
 *   app_frames.c   the frames of the streams, CHECKS included
 *   app_param.c    parameters and frame profile
 *   app_image.c    the saved configuration (flash)
 *   app_cal.c      calibrations
 *   app_cmd.c      commands of the two links, log download, firmware update
 *
 * One state for all of them, `app`, used only in the AppTask.
 */
#ifndef APP_INT_H
#define APP_INT_H

#include "app_task.h"
#include "batt_task.h"
#include "calib_mgr.h"
#include "cfg_store.h"
#include "proto_v2.h"
#include <stddef.h>
#include <stdint.h>

#define APP_FRAME_CAP  64u
#define APP_REPEATS    6u

/* links: BLE (the app, can fly) and USB (ground link: telemetry, parameters,
 * calibrations; never flight commands, ADR 0009). The first link opened has
 * control of the configuration; the other one reads only. */
enum { LINK_BLE = 0, LINK_USB = 1, LINK_NONE = 0xFF, DEST_ALL = 0xFE };

/** copy of an ERROR or CRITICAL event, still to be sent */
typedef struct { uint8_t f[APP_FRAME_CAP]; uint8_t len, left; uint32_t next; } app_rep_t;

typedef struct {
    app_task_cfg_t cfg;
    uint32_t    now;                      /* time of the current app_step */
    cfg_image_t img;                      /* what is (or will be) in flash */
    cal_set_t   cal;                      /* calibrations in effect (RAM) */
    uint16_t    sensors;

    /* links */
    uint8_t     owner;                    /* the one in control of the configuration */
    uint8_t     dest;                     /* where app_tx() goes: DEST_ALL or one link */
    uint8_t     link;                     /* the one of the command being executed */
    uint8_t     usb_now;                  /* USB link open at this step */
    uint8_t     cal_link;                 /* the one that started the calibration */

    uint8_t     frame[APP_FRAME_CAP];     /* the frame being built */
    app_rep_t   rep[APP_REPEATS];
    uint8_t     hz_flight, hz_power, hz_nav, hz_motors, hz_system;     /* stream rates */
    int         list_next;                /* paced PARAM list: table index, -1 = no list running */
    uint8_t     ready, batt_fail;         /* what the checks say */
    uint8_t     chk_n, chk_have;
    uint8_t     pend;                     /* a command waits for the flight core */
    uint8_t     have_logmsg;
    uint16_t    fl_count;                 /* flights seen by app_battery_flight() */
} app_state_t;
extern app_state_t app;

/* ---- app_tx.c ---- */
void app_tx(const uint8_t *f, size_t len);
uint8_t app_ack_key(uint8_t link, uint8_t op);
void app_ack_link(uint8_t link, uint8_t op, uint8_t seq, uint8_t res, uint8_t why);
void app_ack(uint8_t op, uint8_t seq, uint8_t res, uint8_t why);
void app_send_event(uint8_t level, uint16_t code, int32_t arg, uint32_t now);
void app_repeats(uint32_t now);
void app_events(uint32_t now);

/* ---- app_frames.c ---- */
void app_send_caps(void);
void app_send_flight(void);
void app_send_nav(void);
void app_send_motors(void);
void app_send_system(void);
void app_send_power(void);
void app_checks(uint8_t force);
void app_send_checks(uint8_t force);
void app_send_init(void);

/* ---- app_param.c ---- */
void app_list_start(void);
void app_list_pace(void);
uint8_t app_param_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now);

/* ---- app_image.c ---- */
cfg_image_t *app_image_begin(void);
uint8_t app_fw_busy(void);
int app_image_commit(void);

/* ---- app_cal.c ---- */
void app_sticks_apply(const cal_sticks_t *c);
void app_cal_apply(uint8_t type, const cal_set_t *set);
uint8_t app_cal_rc(uint16_t stick_us[4], uint16_t aux_us[4]);
uint8_t app_cal_test_motor(void);
void app_cal_batt(float *vbat, float *used, float *scale_i);
void app_battery_flight(void);
void app_calibration(uint32_t now);
uint8_t app_cal_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now);

/* ---- app_cmd.c ---- */
void app_fw_step(uint32_t now);
void app_usb_commands(uint32_t now);
void app_commands(uint32_t now);
void app_log_out(void);

/* ---- app_task.c ---- */
batt_state_t app_batt(void);
uint8_t app_armed(void);
int app_due(uint32_t now, uint32_t *t, uint32_t period_ms);

#endif /* APP_INT_H */
