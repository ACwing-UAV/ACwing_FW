/**
 * @file  app_cmd.c
 * @brief Commands of the two links: who may send what, flight core, log, firmware update (see app_int.h).
 */
#include "app_int.h"
#include "ack_cache.h"
#include "app_link.h"
#include "fc_core.h"
#include "log_task.h"
#include "tlm_ble.h"
#include <string.h>

#define CORE_PENDING_MS  1000u    /* a core command not answered after 1 s: stop waiting */

/* core command waiting for its result (app.pend) */
static uint8_t  s_pend_op, s_pend_seq;
static uint32_t s_pend_t;

/* log download: one answer frame of the LogTask waiting for room in the HI ring (app.have_logmsg) */
static log_msg_t s_logmsg;
static uint8_t s_big[4u + 255u + 2u];     /* for frames longer than APP_FRAME_CAP */

/* 15 bytes, cut between two characters (UTF-8), and a zero */
static void set_name(char dst[16], const uint8_t *p, uint8_t n)
{
    uint8_t k = n;
    if (k > 15u) for (k = 15u; k > 0u && (p[k] & 0xC0u) == 0x80u; --k) { }
    memset(dst, 0, 16u);
    memcpy(dst, p, k);
}

static void local_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    if (app_param_cmd(op, seq, p, plen, now) || app_cal_cmd(op, seq, p, plen, now)) return;
    switch (op) {
    case PV2_OP_MOTOR_REVERSE:                             /* the wires must be swapped (cal_motors.h) */
        app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_FIXED_DIRECTION);
        return;
    case PV2_OP_MOTOR_REMAP:
        app_ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);     /* parameters motorOut1..8 (motor_layout.h) */
        return;

    case PV2_OP_STREAM_RATES: {
        if (plen < 5u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
#define RATE(dst, v, lo, hi) do { if ((v) != 0u) dst = (uint8_t)((v) < (lo) ? (lo) : ((v) > (hi) ? (hi) : (v))); } while (0)
        RATE(app.hz_flight, p[0], 1u, 20u);
        RATE(app.hz_power,  p[1], 1u, 10u);
        RATE(app.hz_nav,    p[2], 1u, 10u);
        RATE(app.hz_motors, p[3], 1u, 10u);
        RATE(app.hz_system, p[4], 1u, 5u);
#undef RATE
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        return;
    }
    case PV2_OP_REQUEST:
        if (plen < 1u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        switch (p[0]) {
        case PV2_FT_CAPS:   app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_caps();   return;
        case PV2_FT_CHECKS: app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_checks(1u); return;
        case PV2_FT_INIT:   app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_init();   return;
        case PV2_FT_FLIGHT: app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_flight(); return;
        case PV2_FT_NAV:    app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_nav();    return;
        case PV2_FT_MOTORS: app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_motors(); return;
        case PV2_FT_SYSTEM: app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_system(); return;
        case PV2_FT_POWER:
            if (!app.cfg.batt_monitor) { app_ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE); return; }
            app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE); app_send_power(); return;
        default:            app_ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);      return;
        }
    case PV2_OP_SET_NAME: {
        if (app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return; }
        if (plen < 1u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return; }
        cfg_image_t *im = app_image_begin();
        set_name(im->name, p, plen);
        if (app_image_commit() != 0) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        app_send_caps();
        return;
    }
    default:
        app_ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE);
        return;
    }
}

static uint8_t is_fw_op(uint8_t op) { return (uint8_t)(op >= PV2_OP_FW_INFO && op <= PV2_OP_FW_ABORT); }

/* during an update: only its commands, what stops the drone, and the reads */
static uint8_t fw_blocks(uint8_t op)
{
    if (!app_fw_busy() || is_fw_op(op)) return 0u;
    switch (op) {
    case PV2_OP_KILL: case PV2_OP_DISARM: case PV2_OP_CAL_ABORT: case PV2_OP_PARAM_GET: case PV2_OP_PARAM_LIST:
    case PV2_OP_REQUEST: case PV2_OP_STREAM_RATES: case PV2_OP_SET_TIME:
        return 0u;
    default:
        return 1u;
    }
}

static void send_fw(uint8_t link, const pv2_fw_t *m)
{
    const uint8_t d = app.dest;
    app.dest = link;
    app_tx(app.frame, pv2_frame(PV2_FT_FW, m, sizeof *m, app.frame, sizeof app.frame));
    app.dest = d;
}

static void fw_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    uint8_t why = PV2_R_NONE, res = PV2_ACK_OK;
    if (!app.cfg.fw || op == PV2_OP_FW_DATA) { app_ack(op, seq, PV2_ACK_UNSUPPORTED, PV2_R_NONE); return; }
    if (op == PV2_OP_FW_BEGIN && cal_running()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_CALIBRATING); return; }
    if (op != PV2_OP_FW_INFO) res = app.cfg.fw->cmd(app.link, op, p, plen, now, &why);
    pv2_fw_t m;
    app.cfg.fw->info(app.link, &m);
    send_fw(app.link, &m);                                 /* before the ACK, as every answer with data */
    app_ack(op, seq, res, why);
}

void app_fw_step(uint32_t now)
{
    pv2_fw_t m;
    uint8_t link;
    if (app.cfg.fw && app.cfg.fw->step(now, &link, &m)) send_fw(link, &m);
}

/* commands the USB link may carry (ground link, ADR 0009) */
static int usb_allowed(uint8_t op)
{
    switch (op) {
    case PV2_OP_PARAM_GET: case PV2_OP_PARAM_SET: case PV2_OP_PARAM_SAVE: case PV2_OP_PARAM_DEFAULTS:
    case PV2_OP_PARAM_LIST:
    case PV2_OP_CAL_START: case PV2_OP_CAL_CAPTURE: case PV2_OP_CAL_ABORT: case PV2_OP_CAL_SAVE:
    case PV2_OP_CAL_RESTORE: case PV2_OP_CAL_SET_REF:
    case PV2_OP_STREAM_RATES: case PV2_OP_REQUEST: case PV2_OP_SET_NAME:
    case PV2_OP_FW_INFO: case PV2_OP_FW_BEGIN: case PV2_OP_FW_APPLY: case PV2_OP_FW_ABORT:
        return 1;
    default:
        return 0;
    }
}

/* commands that change the configuration: only from the link in control */
static int config_op(uint8_t op)
{
    switch (op) {
    case PV2_OP_PARAM_SET: case PV2_OP_PARAM_SAVE: case PV2_OP_PARAM_DEFAULTS:
    case PV2_OP_CAL_START: case PV2_OP_CAL_CAPTURE: case PV2_OP_CAL_SAVE:
    case PV2_OP_CAL_RESTORE: case PV2_OP_CAL_SET_REF:
    case PV2_OP_STREAM_RATES: case PV2_OP_SET_NAME:
    case PV2_OP_MOTOR_REVERSE: case PV2_OP_MOTOR_REMAP: case PV2_OP_FW_BEGIN: case PV2_OP_FW_APPLY:
        return 1;
    default:                     /* CAL_ABORT from any link: stopping is always allowed */
        return 0;
    }
}

static uint8_t other_link(uint8_t link) { return app.owner != LINK_NONE && app.owner != link; }

void app_usb_commands(uint32_t now)
{
    appl_cmd_t c;
    while (log_task_usb_app_take(&c)) {
        if (c.len < 2u) continue;
        const uint8_t op = c.b[0], seq = c.b[1];
        const uint8_t plen = (uint8_t)(c.len - 2u);
        uint8_t res, why;
        const uint8_t st = ackc_begin(app_ack_key(LINK_USB, op), seq, &res, &why);
        if (st == ACKC_DONE) { app_ack_link(LINK_USB, op, seq, res, why); continue; }
        if (st == ACKC_PENDING) continue;
        if (!usb_allowed(op)) {
            app_ack_link(LINK_USB, op, seq, op < 0x10u ? PV2_ACK_UNSUPPORTED : PV2_ACK_REJECTED,
                     op < 0x10u ? PV2_R_NONE : PV2_R_NOT_OVER_USB);
            continue;
        }
        if (config_op(op) && other_link(LINK_USB)) { app_ack_link(LINK_USB, op, seq, PV2_ACK_REJECTED, PV2_R_OTHER_LINK); continue; }
        if (fw_blocks(op)) { app_ack_link(LINK_USB, op, seq, PV2_ACK_REJECTED, PV2_R_FW_UPDATE); continue; }
        app.link = LINK_USB;
        if (is_fw_op(op)) fw_cmd(op, seq, &c.b[2], plen, now);
        else local_cmd(op, seq, &c.b[2], plen, now);
        app.link = LINK_BLE;
    }
}

void app_commands(uint32_t now)
{
    /* results of the flight core first: they free the pipeline */
    fc_res_t r;
    while (fc_take_result(&r)) {
        app_ack(r.op, r.seq, r.result, r.reason);
        if (app.pend && r.op == s_pend_op && r.seq == s_pend_seq) app.pend = 0u;
    }
    if (app.pend && (now - s_pend_t) > CORE_PENDING_MS) app.pend = 0u;   /* cannot happen: the IWDG would reset first */

    appl_cmd_t c;
    while (!app.pend && appl_pop(&c)) {
        if (c.len < 2u) continue;
        const uint8_t op = c.b[0], seq = c.b[1];
        const uint8_t plen = (uint8_t)(c.len - 2u);
        uint8_t res, why;
        const uint8_t st = ackc_begin(op, seq, &res, &why);
        if (st == ACKC_DONE) { app_ack_link(LINK_BLE, op, seq, res, why); continue; }
        if (st == ACKC_PENDING) continue;                 /* its ACK is on the way */

        if (op == PV2_OP_LOG_LIST || op == PV2_OP_LOG_READ || op == PV2_OP_LOG_ERASE || op == PV2_OP_SET_TIME) {
            /* the LogTask owns the log and the wall clock: it answers (ACK after the data) through app_log_out() */
            log_cmd_t lc;
            memset(&lc, 0, sizeof lc);
            lc.op = op; lc.seq = seq;
            lc.len = (uint8_t)(plen > sizeof lc.p ? sizeof lc.p : plen);
            memcpy(lc.p, &c.b[2], lc.len);
            if (log_task_ble_cmd(&lc) != 0) app_ack(op, seq, PV2_ACK_BUSY, PV2_R_NONE);
            continue;
        }
        if (fw_blocks(op)) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_FW_UPDATE); continue; }
        if (config_op(op) && other_link(LINK_BLE)) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_OTHER_LINK); continue; }
        if (fc_is_core_op(op)) {
            fc_cmd_t fc;
            memset(&fc, 0, sizeof fc);
            fc.op = op; fc.seq = seq;
            fc.len = (uint8_t)(plen > sizeof fc.p ? sizeof fc.p : plen);
            memcpy(fc.p, &c.b[2], fc.len);
            if (fc_post(&fc) != 0) { app_ack(op, seq, PV2_ACK_BUSY, PV2_R_NONE); continue; }
            app.pend = 1u; s_pend_op = op; s_pend_seq = seq; s_pend_t = now;
        } else {
            /* any other command stops a running motor test (§10.7) */
            const fc_cmd_t stop = { FC_OP_MOTOR_STOP, 0u, 0u, { 0 } };
            (void)fc_post(&stop);
            if (is_fw_op(op)) fw_cmd(op, seq, &c.b[2], plen, now);
            else local_cmd(op, seq, &c.b[2], plen, now);
        }
    }
}

/* answers of the LogTask to BLE log commands -> HI ring (dropped when no app
 * is subscribed: the app asks again) */
void app_log_out(void)
{
    for (;;) {
        if (!app.have_logmsg) {
            if (!log_task_ble_take(&s_logmsg)) return;
            app.have_logmsg = 1u;
        }
        const log_msg_t *m = &s_logmsg;
        if (m->type == PV2_FT_ACK && m->len >= 4u) {
            app_ack(m->p[0], m->p[1], m->p[2], m->p[3]);     /* through the ACK cache */
        } else {
            /* the HI ring takes log frames up to 60 % full (tlm_ble.c), so ACKs and
             * events always find room; a frame that does not fit waits here */
            const size_t n = pv2_frame(m->type, m->p, m->len, s_big, sizeof s_big);
            if (tlm_ble_state() == TLM_BLE_STREAMING && n) {
                if (tlm_ble_hi_free() < (TLM_BLE_RING_SIZE * 40u) / 100u + n) return;   /* no room yet */
                (void)tlm_ble_push_hi(s_big, (uint16_t)n);
            }
        }
        app.have_logmsg = 0u;
    }
}
