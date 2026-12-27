/**
 * @file  rc_report.c
 */
#include "rc_report.h"
#include "console.h"
#include "rc_input.h"
#include "rc_uart.h"

static const char *protocol(void)
{
    static const char *const k[RC_PROTO_COUNT] = { " off", " crsf", " sbus", " ibus", " dsm" };
    return k[rc_input_protocol()];
}

void rc_report(void)
{
    static uint32_t last;
    rc_state_t r;
    console_str("radio");
    console_str(protocol());
    if (!rc_input_read(&r)) {
        console_str(" none");
    } else {
        console_str(r.valid ? " ok" : " LOST");
        console_kv("hz", r.frames - last);
        console_kv("lq", r.link.lq);
        console_kd("thr", r.thr);
        console_kd("yaw", r.yaw);
        console_kd("pitch", r.pitch);
        console_kd("roll", r.roll);
        last = r.frames;
    }
    console_kv("err", rc_uart_errors());
    console_str("\r\n");
}
