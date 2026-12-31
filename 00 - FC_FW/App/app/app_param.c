/**
 * @file  app_param.c
 * @brief Parameters: PARAM_* commands, the paced list, frame profile (see app_int.h).
 */
#include "app_int.h"
#include "frame.h"
#include "motor_select.h"
#include "params.h"
#include "tlm_ble.h"
#include "usb_link.h"
#include <string.h>

#define LIST_HEADROOM    256u     /* bytes left in the HI ring for ACKs while listing     */

static void send_param(int idx)
{
    const param_def_t *d = &g_param_def[idx];
    const int pos = params_visible_pos(idx, app.sensors);
    const uint16_t count = params_visible_count(app.sensors);
    app_tx(app.frame, pv2_param(d->id, param_get(idx), params_dirty(idx) ? 1u : 0u,
                              (uint16_t)(pos < 0 ? 0 : pos), count, app.frame, sizeof app.frame));
}

void app_list_start(void) { app.list_next = 0; }

void app_list_pace(void)
{
    while (app.list_next >= 0 && app.list_next < PARAM_COUNT && tlm_ble_hi_free() > LIST_HEADROOM &&
           (!app.usb_now || usbl_tx_free_src(USBL_SRC_APP) > LIST_HEADROOM)) {
        if (params_visible(app.list_next, app.sensors)) send_param(app.list_next);
        app.list_next++;
    }
    if (app.list_next >= PARAM_COUNT) app.list_next = -1;
}

/* a layout with more motors than this board has outputs, or an output that it does not have */
static uint8_t layout_fits(int idx, float v)
{
    const float outputs = app.cfg.motor_outputs ? (float)app.cfg.motor_outputs : 4.0f;
    if (idx != P_MOTOR_LAYOUT) return (uint8_t)!(v > outputs + 0.5f);
    const ml_layout_t *l = (v >= 0.0f && v < 255.0f) ? ml_get((uint8_t)(v + 0.5f)) : NULL;
    return (uint8_t)(!l || (float)l->n <= outputs);      /* no such layout: params_set() refuses it */
}

/* a frame profile was chosen: its values go in the parameters, and to the app */
static void frame_chosen(void)
{
    uint8_t n;
    const frame_param_t *v = frame_values((uint8_t)(PARAM(P_FRAME) + 0.5f), &n);
    for (unsigned i = 0; i < n; ++i) {
        uint8_t why;
        (void)params_set(g_param_def[v[i].param].id, v[i].value, &why);
        send_param(v[i].param);
    }
}

/* PARAM_*: 1 = it was one of them */
uint8_t app_param_cmd(uint8_t op, uint8_t seq, const uint8_t *p, uint8_t plen, uint32_t now)
{
    uint8_t why = PV2_R_NONE, res;
    switch (op) {
    case PV2_OP_PARAM_GET: {
        if (plen < 2u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        const int idx = params_index(pv2_rd_u16(p));
        if (idx < 0 || !params_visible(idx, app.sensors)) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_UNKNOWN_PARAM); return 1u; }
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        send_param(idx);
        return 1u;
    }
    case PV2_OP_PARAM_SET: {
        if (plen < 6u) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_NONE); return 1u; }
        const uint16_t id = pv2_rd_u16(p);
        const int idx = params_index(id);
        if (idx >= 0 && !params_visible(idx, app.sensors)) { app_ack(op, seq, PV2_ACK_INVALID, PV2_R_UNKNOWN_PARAM); return 1u; }
        if (idx == P_FRAME && app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return 1u; }
        if (idx == P_MOTOR_LAYOUT || (idx >= P_MOTOR_OUT1 && idx <= P_MOTOR_OUT8)) {
            if (app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return 1u; }
            if (!layout_fits(idx, pv2_rd_f32(&p[2]))) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_MOTOR_LAYOUT); return 1u; }
        }
        res = params_set(id, pv2_rd_f32(&p[2]), &why);
        app_ack(op, seq, res, why);
        if (res != PV2_ACK_OK) return 1u;
        send_param(idx);
        if (idx == P_FRAME) frame_chosen();
        return 1u;
    }
    case PV2_OP_PARAM_SAVE:
        if (app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return 1u; }
        {
            float v[PARAM_COUNT];
            params_get_all(v);
            cfg_params_put(app_image_begin(), v);
        }
        if (app_image_commit() != 0) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return 1u; }   /* flash error */
        params_mark_saved();
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        app_send_event(PV2_EV_INFO, PV2_E_PARAMS_SAVED, 0, now);
        app_list_start();
        return 1u;
    case PV2_OP_PARAM_DEFAULTS:
        if (app_armed()) { app_ack(op, seq, PV2_ACK_REJECTED, PV2_R_ARMED); return 1u; }
        params_defaults();
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        app_list_start();
        return 1u;
    case PV2_OP_PARAM_LIST:
        app_ack(op, seq, PV2_ACK_OK, PV2_R_NONE);
        app_list_start();
        return 1u;
    default:
        return 0u;
    }
}
