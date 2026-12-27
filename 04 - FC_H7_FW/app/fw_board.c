/**
 * @file  fw_board.c
 */
#if MCUBOOT
#include "fw_board.h"
#include "app_link.h"
#include "boot_slot.h"
#include "bridge_app.h"
#include "cmsis_os2.h"
#include "console.h"
#include "fault.h"
#include "fc_core.h"
#include "flash_h7.h"
#include "fw_update.h"
#include "mem.h"
#include "stm32h7xx.h"
#include "tlm_ble.h"
#include "usb_link.h"
#include <string.h>

#define STACK      4096u
#define SHORT_CMD  20u              /* a bridge before 0.1.3 takes no longer write */
#define USB_CMD    246u             /* the length of a frame is one byte */
_Static_assert(USBL_RX_SIZE >= FWU_ROOM_MAX + FWU_ROOM_MAX / 16u, "what the PC may send at once, with the frames around it");

static osThreadId_t s_task;
static MEM_DMA_AXI uint8_t s_ring[FWU_RING];

static void pause(void) { osDelay(1u); }
static int  erase(uint32_t off) { return flash_h7_erase(MAP_SLOT1_ADDR + off, pause); }
static int  program(uint32_t off, const uint32_t w[FLASH_WORD_N]) { return flash_h7_program(MAP_SLOT1_ADDR + off, w); }
static uint8_t confirmed(void) { return (uint8_t)!boot_slot_trial(); }

static uint8_t still(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return (uint8_t)(!f.armed && !f.test_motor);
}

static uint8_t cmd_max(uint8_t link)
{
    if (link == FWU_USB) return USB_CMD;
    ba_info_t i;
    ba_info(&i);
    const uint32_t v = ((uint32_t)i.st.fw[0] << 16) | ((uint32_t)i.st.fw[1] << 8) | i.st.fw[2];
    const uint16_t n = (uint16_t)(tlm_ble_mtu() - 3u);
    return (uint8_t)(v < 0x000103u ? SHORT_CMD : n < BL_CHUNK_MAX ? n : BL_CHUNK_MAX);
}

static void restart(void) { __DSB(); NVIC_SystemReset(); }

static void fw_task(void *arg)
{
    (void)arg;
    for (;;) if (!fwu_work()) osDelay(1u);
}

const app_fw_t *fw_board_start(void)
{
    fwu_port_t p = { .erase = erase, .program = program, .check = boot_slot_check, .request = boot_slot_request, .confirmed = confirmed,
                     .still = still, .cmd_max = cmd_max, .restart = restart, .ring = s_ring };
    boot_slot_init();
    boot_slot_id(p.run);
    p.board = boot_slot_board();
    fwu_init(&p);
    appl_on_bulk(fwu_data_ble);
    usbl_on_bulk(fwu_data_usb);
    const osThreadAttr_t a = { .name = "fw", .stack_size = STACK, .priority = osPriorityLow };
    s_task = osThreadNew(fw_task, NULL, &a);
    if (!s_task) fault_stop(FAULT_HEAP);
    return &g_fwu;
}

void fw_board_report(void)
{
    static const char *const text[] = { "idle", "ERASING", "RECEIVING", "CHECKING", "ready", "RESTARTING", "FAILED" };
    pv2_fw_t m;
    g_fwu.info(FWU_USB, &m);
    console_str("fw ");
    console_str(text[m.phase]);
    console_str(m.flags & PV2_FWF_CONFIRMED ? " confirmed" : " ON TRIAL");
    console_kv("error", m.error);
    console_kv("next", m.next);
    console_kv("size", m.size);
    console_kv("stack", osThreadGetStackSpace(s_task));
    console_str("\r\n");
}
#endif
