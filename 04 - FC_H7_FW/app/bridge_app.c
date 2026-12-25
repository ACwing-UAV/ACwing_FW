/**
 * @file  bridge_app.c
 */
#include "bridge_app.h"
#include "app_link.h"
#include "bridge_fc.h"
#include "bridge_sup.h"
#include "bridge_tx.h"
#include "fc_core.h"
#include "tlm_ble.h"

static ba_port_t s_port;
static bfc_t     s_h;
static bsup_t    s_sup;
static ltx_t     s_tx;
static volatile uint8_t s_healthy;
static uint8_t   s_in_reset;
static bl_status_t s_st;

/* as ble_tlm_svc.c on the STM32WB55 */
static void on_cmd(const uint8_t *c, uint16_t n, uint32_t t_ms)
{
    if (g_dbg_ble_stall) return;                /* bench test: commands ignored on purpose */
    appl_on_cmd_write(c, n, t_ms);
    tlm_ble_on_command(c, n);
}

static uint16_t next_frame(uint32_t now, uint8_t *out, uint16_t cap)
{
    return bfc_next(&s_h, now, tlm_ble_chunk_max(), out, cap);
}

void ba_init(const ba_port_t *port, uint32_t now)
{
    static const bfc_cfg_t cfg = { on_cmd, tlm_ble_peek, tlm_ble_consume };
    const ltx_port_t tx = { next_frame, port->start, port->stop };
    static const bl_status_t none;
    s_port = *port;
    s_healthy = 0u;
    s_in_reset = 1u;
    s_st = none;
    bfc_init(&s_h, &cfg);
    ltx_init(&s_tx, &tx);
    bsup_init(&s_sup, now);
    s_port.reset(1u);
}

/* ------------------------------------------------------------ supervision */
static void supervise(uint32_t now)
{
    const uint8_t low = bsup_step(&s_sup, s_h.status_seq, now);
    if (low != s_in_reset) {
        s_port.reset(low);
        s_in_reset = low;
    }
    fc_bridge_resets(s_sup.resets);
    s_healthy = bsup_healthy(&s_sup, now);
}

/* ------------------------------------------------------------ state of the connection */
static uint8_t connected(uint8_t st) { return (uint8_t)(st == TLM_BLE_CONNECTED || st == TLM_BLE_STREAMING); }

/* A bridge that does not answer says nothing about the phone: appl_on_disconnect() only when a bridge that works says so */
static void follow(void)
{
    const uint8_t old = (uint8_t)tlm_ble_state();
    uint8_t st = TLM_BLE_OFF;
    if (s_healthy) {
        (void)bfc_status(&s_h, &s_st);          /* 0 = being written: the last one again */
        if (s_st.ble_state <= TLM_BLE_STREAMING) st = s_st.ble_state;
        if (!connected(st) && appl_ever() && !appl_link_down()) appl_on_disconnect();
    }
    if (st != old) {
        tlm_ble_set_state((tlm_ble_state_t)st);
        if (connected(st) && !connected(old)) appl_on_connect();
    }
    if (connected(st) && tlm_ble_mtu() != s_st.mtu && s_st.mtu >= TLM_BLE_MTU_DEFAULT) tlm_ble_set_mtu(s_st.mtu);
    if (st != TLM_BLE_STREAMING && tlm_ble_queued()) tlm_ble_discard();
}

void ba_step(uint32_t now)
{
    supervise(now);
    follow();
    if (!s_in_reset) ltx_step(&s_tx, now);
}

/* ------------------------------------------------------------ interrupts */
void ba_rx(const uint8_t *data, uint32_t n, uint32_t now) { bfc_rx(&s_h, data, n, now); }
void ba_tx_done(void) { ltx_done(&s_tx); }

/* ------------------------------------------------------------ readers */
uint8_t ba_healthy(void)      { return s_healthy; }
uint8_t ba_kill_pending(void) { return bfc_kill_pending(&s_h); }
uint8_t ba_kill_take(void)    { return bfc_kill_take(&s_h); }

void ba_info(ba_info_t *i)
{
    i->healthy = s_healthy;
    i->resets = s_sup.resets;
    i->st = s_st;
    i->frames = s_h.rx.frames; i->bad = s_h.rx.bad; i->lost = s_h.rx.lost;
    i->stale = s_h.stale;
    i->kills = s_h.kills;
    i->sent = s_tx.sent; i->stuck = s_tx.stuck;
}
