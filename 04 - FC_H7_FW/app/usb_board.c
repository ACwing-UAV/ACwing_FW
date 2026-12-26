/**
 * @file  usb_board.c
 */
#include "usb_board.h"
#include "cmsis_os2.h"
#include "console.h"
#include "usb_cdc.h"
#include "usb_link.h"

typedef enum { USB_OFF = 0, USB_ON, USB_FAILED } usb_state_t;
static volatile uint8_t s_state;

void usb_board_pump(void)
{
    if (s_state == USB_OFF) s_state = usb_cdc_init() == 0 ? USB_ON : USB_FAILED;
    if (s_state == USB_ON) usb_cdc_pump();
}

/* the host counts for the arming: "connected" is what refuses it */
void usb_board_report(void)
{
    static const char *const text[] = { "off", "no PC", "DOES NOT START" };
    console_str("usb ");
    console_str(!usbl_host() ? text[s_state] : usbl_open(osKernelGetTickCount()) ? "port open" : "connected");
    console_kv("lost_tlm", usbl_tx_dropped(USBL_SRC_TLM));
    console_kv("bad", usbl_rx_errors());
    console_str("\r\n");
}
