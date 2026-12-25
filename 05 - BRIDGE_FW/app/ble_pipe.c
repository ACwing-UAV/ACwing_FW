/**
 * @file  ble_pipe.c
 * @brief The functions of tlm_ble.h and app_link.h that ble_tlm_svc.c calls, joined to the serial link (see ble_pipe.h).
 */
#include "ble_pipe.h"
#include "tlm_ble.h"
#include "app_link.h"

static bwb_t   *s_b;
static void   (*s_written)(void);
static uint32_t s_arrival_ms;                       /* BLE thread only */
static volatile uint8_t  s_state, s_err;
static volatile uint16_t s_mtu = TLM_BLE_MTU_DEFAULT;

volatile uint8_t g_dbg_ble_stall;
volatile uint8_t g_cpu2_ready;                      /* set by ble_tlm_svc_init(); of flash_wb.c in the flight firmware */

void ble_pipe_init(bwb_t *b, void (*written)(void)) { s_b = b; s_written = written; }
void ble_pipe_arrival(uint32_t t_ms) { s_arrival_ms = t_ms; }

void ble_pipe_status(bl_status_t *s)
{
    s->ble_state = s_state;
    s->mtu = s_mtu;
}

/* ------------------------------------------------------------ app_link.h */
void appl_on_cmd_write(const uint8_t *data, uint16_t len, uint32_t now_ms)
{
    (void)now_ms;                                   /* the time in the thread: too late, see evt_time.h */
    bwb_on_write(s_b, data, len, s_arrival_ms);
    s_written();
}
void appl_on_connect(void) {}                       /* the flight MCU reads the state in STATUS */
void appl_on_disconnect(void) {}

/* ------------------------------------------------------------ tlm_ble.h */
void tlm_ble_reset(void)
{
    s_state = TLM_BLE_OFF;
    s_err = 0u;
    s_mtu = TLM_BLE_MTU_DEFAULT;
}
void tlm_ble_set_state(tlm_ble_state_t st)
{
    if (st != TLM_BLE_STREAMING && st != TLM_BLE_CONNECTED) s_mtu = TLM_BLE_MTU_DEFAULT;
    s_state = (uint8_t)st;
}
void tlm_ble_set_mtu(uint16_t mtu)        { s_mtu = (mtu < TLM_BLE_MTU_DEFAULT) ? (uint16_t)TLM_BLE_MTU_DEFAULT : mtu; }
void tlm_ble_set_error(uint8_t st)        { s_err = st; }
void tlm_ble_on_command(const uint8_t *data, uint16_t len) { (void)data; (void)len; }   /* the flight MCU gets the bytes */
tlm_ble_state_t tlm_ble_state(void)       { return (tlm_ble_state_t)s_state; }
uint8_t  tlm_ble_error(void)              { return s_err; }
uint16_t tlm_ble_mtu(void)                { return s_mtu; }
uint16_t tlm_ble_chunk_max(void)          { return (uint16_t)(s_mtu - 3u); }
uint16_t tlm_ble_peek(uint8_t *dst, uint16_t max) { return bwb_data_peek(s_b, dst, max); }
void     tlm_ble_consume(uint16_t n)      { bwb_data_consume(s_b, n); }
void     tlm_ble_discard(void)            { bwb_data_discard(s_b); }
