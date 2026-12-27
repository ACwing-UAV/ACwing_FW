/**
 * @file  link_task.c
 */
#include "link_task.h"
#include "app_link.h"
#include "bridge_app.h"
#include "bridge_image.h"
#include "console.h"
#include "fault.h"
#include "link_uart.h"
#include "bridge_tx.h"
#include "fc_core.h"
#include <string.h>

#define FLAG_TX 1u
_Static_assert(LINK_TX_MAX >= 1u + BL_WIRE_MAX, "the longest frame fits the DMA buffer");
_Static_assert(LINK_TX_MAX >= BRL_FRAME_MAX, "and the longest one for the ROM bootloader");

static osThreadId_t s_task;
static void (*s_alive)(void);

void link_uart_on_rx(const uint8_t *data, uint32_t n) { ba_rx(data, n, osKernelGetTickCount()); }
void link_uart_on_tx_done(void) { ba_tx_done(); (void)osThreadFlagsSet(s_task, FLAG_TX); }

static void link_task(void *arg)
{
    (void)arg;
    link_uart_init();
    for (;;) {
        ba_step(osKernelGetTickCount());
        s_alive();
        (void)osThreadFlagsWait(FLAG_TX, osFlagsWaitAny, 1u);
    }
}

static uint8_t motors_still(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return (uint8_t)(!f.armed && !f.test_motor);
}

void link_task_start(osThreadId_t *id, void (*alive)(void))
{
    const ba_port_t port = { link_uart_start, link_uart_stop, link_uart_bridge_reset, link_uart_rom, motors_still, bridge_image() };
    const osThreadAttr_t a = { .name = "link", .stack_size = LINK_TASK_STACK, .priority = osPriorityHigh };
    s_alive = alive;
    ba_init(&port, 0u);
    s_task = osThreadNew(link_task, NULL, &a);
    if (!s_task) fault_stop(FAULT_HEAP);
    *id = s_task;
}

void link_report(void)
{
    ba_info_t i;
    ba_info(&i);
    static const char *const load[] = { "", " UPDATING", " updated", " FIRMWARE GOOD: radio stack?", " UPDATE FAILED" };
    console_str(i.healthy ? "bridge ok" : "bridge NO ANSWER");
    console_str(load[brl_state()]);
    if (brl_busy()) console_kv("percent", brl_percent());
    console_kv("resets", i.resets);
    console_kv("state", i.st.ble_state);
    console_kv("mtu", i.st.mtu);
    console_kd("rssi", (float)i.st.rssi);
    console_kv("frames", i.frames);
    console_kv("bad", i.bad);
    console_kv("lost", i.lost);
    console_kv("stale", i.stale);
    console_kv("app_old", appl_old());
    console_kv("kills", i.kills);
    console_kv("sent", i.sent);
    console_kv("stuck", i.stuck);
    console_kv("uart_err", g_uart_errors);
    console_str("\r\n");
}
