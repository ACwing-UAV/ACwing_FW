/**
 * @file  bridge.c
 */
#include "bridge.h"
#include "ble_pipe.h"
#include "bridge_sup.h"
#include "evt_time.h"
#include "bridge_tx.h"
#include "link_uart.h"
#include "tlm_ble.h"
#include "main.h"
#include "cmsis_os2.h"
#include "ble.h"
#include "tl.h"
#include "svc_ctl.h"
#include "stm_list.h"

#define FLAG_LINK 1u
#define HEALTH_MS 100u
#define RSSI_NONE 127

static bwb_t       s_b;
static ltx_t       s_tx;
static blive_t     s_live;
static evt_time_t  s_evt;
static bl_status_t s_st;                            /* the link thread writes it, except rssi */
static volatile int8_t s_rssi = RSSI_NONE;
static osThreadId_t s_link;

extern osThreadId_t HciUserEvtProcessId;            /* app_ble.c */

static void wake_link(void) { (void)osThreadFlagsSet(s_link, FLAG_LINK); }

/* ------------------------------------------------------------ interrupts of the UART (link_uart.h) */
void link_uart_on_rx(const uint8_t *data, uint32_t n) { bwb_rx(&s_b, data, n); }
void link_uart_on_tx_done(void) { ltx_done(&s_tx); wake_link(); }

/* ------------------------------------------------------------ functions of the ST stack, wrapped by the linker
 * (-Wl,--wrap in the Makefile): the generated files of 00 - FC_FW are compiled unchanged */
void __real_hci_notify_asynch_evt(void *queue);
void __real_hci_user_evt_proc(void);
SVCCTL_UserEvtFlowStatus_t __real_SVCCTL_UserEvtRx(void *pckt);

/* From the IPCC interrupt right after one event was added at the tail; from the thread when events are left */
void __wrap_hci_notify_asynch_evt(void *queue)
{
    if (__get_IPSR() != 0u) {
        const TL_EvtPacket_t *p = (const TL_EvtPacket_t *)((tListNode *)queue)->prev;
        et_put(&s_evt, &p->evtserial, osKernelGetTickCount());
    }
    __real_hci_notify_asynch_evt(queue);
}

SVCCTL_UserEvtFlowStatus_t __wrap_SVCCTL_UserEvtRx(void *pckt)
{
    ble_pipe_arrival(et_take(&s_evt, pckt, osKernelGetTickCount()));
    return __real_SVCCTL_UserEvtRx(pckt);
}

/* the BLE thread has served a request: also the empty one of the health thread */
void __wrap_hci_user_evt_proc(void)
{
    __real_hci_user_evt_proc();
    blive_ble(&s_live, osKernelGetTickCount());
}

/* ------------------------------------------------------------ threads */
static uint16_t next_frame(uint32_t now, uint8_t *out, uint16_t cap)
{
    return bwb_next(&s_b, now, blive_ok(&s_live, now) ? &s_st : NULL, out, cap);
}

static void link_thread(void *arg)
{
    (void)arg;
    link_uart_init();
    for (;;) {
        (void)osThreadFlagsWait(FLAG_LINK, osFlagsWaitAny, 1u);
        ble_pipe_status(&s_st);
        s_st.rssi = s_rssi;
        ltx_step(&s_tx, osKernelGetTickCount());
    }
}

/* the answer of the radio core is the sign of life, whatever it says: a command without an answer never returns */
static void ask_radio(void)
{
    uint8_t  link[8] = { 0 }, rssi = 0;
    uint16_t conn[8] = { 0 };
    const tBleStatus st = aci_hal_get_link_status(link, conn);
    blive_cpu2(&s_live, osKernelGetTickCount());
    int8_t r = RSSI_NONE;
    if (st == BLE_STATUS_SUCCESS)
        for (int i = 0; i < 8; ++i)
            if (link[i] == 0x02u) {                 /* connected as peripheral */
                if (hci_read_rssi(conn[i], &rssi) == BLE_STATUS_SUCCESS) r = (int8_t)rssi;
                break;
            }
    s_rssi = r;
}

static void health_thread(void *arg)
{
    (void)arg;
    for (;;) {
        (void)osDelay(HEALTH_MS);
        if (tlm_ble_state() == TLM_BLE_OFF) continue;       /* the stack is starting, or the service failed */
        (void)osThreadFlagsSet(HciUserEvtProcessId, 1u);
        ask_radio();
    }
}

void bridge_start(uint8_t reset_cause)
{
    static const ltx_port_t port = { next_frame, link_uart_start, link_uart_stop };
    static const osThreadAttr_t al = { .name = "link", .priority = osPriorityRealtime, .stack_size = 1024 };
    static const osThreadAttr_t ah = { .name = "health", .priority = osPriorityBelowNormal, .stack_size = 1024 };
    s_st.reset_cause = reset_cause;
    s_st.fw[0] = BR_FW_MAJOR; s_st.fw[1] = BR_FW_MINOR; s_st.fw[2] = BR_FW_PATCH;
    bwb_init(&s_b);
    ltx_init(&s_tx, &port);
    blive_init(&s_live);
    ble_pipe_init(&s_b, wake_link);
    s_link = osThreadNew(link_thread, NULL, &al);
    if (!s_link || !osThreadNew(health_thread, NULL, &ah)) Error_Handler();
}
