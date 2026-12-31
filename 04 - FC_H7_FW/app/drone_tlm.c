/**
 * @file  drone_tlm.c
 */
#include "drone_tlm.h"
#include "app_config.h"
#include "bridge_link.h"
#include "flight_loop.h"
#include "tlm_ble.h"
#include "tlm_build.h"
#include "usb_link.h"
#include <string.h>

#define STATUS_MS 100u
#define INIT_MS   1000u
#define USB_STATE_DECIM (APP_TLM_REPLAY ? 8u : 1u)     /* 30 per second with REPLAY, which carries the state too */

static uint8_t           s_init[TLM_FRAME_MAX];
static volatile uint16_t s_init_len;
static uint32_t          s_t_status, s_t_init;
static uint32_t          s_now;                 /* time of the last turn of the loop */

/* every frame to both links. USB: only when a program has the port open */
static void send(const uint8_t *f, size_t n, uint32_t now)
{
    if (!n) return;
    (void)tlm_ble_push(f, (uint16_t)n);
    if (usbl_open(now)) (void)usbl_put_frame(USBL_SRC_TLM, f, (uint32_t)n);
}

/* 240 per second: all of them over USB, the ones that the phone asked for over BLE. REPLAY: over USB only */
void drone_tlm_state(const est_t *e)
{
    uint8_t f[TLM_FRAME_MAX];
    const uint16_t seq = (uint16_t)(e->step / e->cfg.steps_per_acc);         /* seq of the frame */
    const uint8_t ble = (uint8_t)tlm_ble_want_state(seq);
    const uint8_t open = usbl_open(s_now), usb = (uint8_t)(open && seq % USB_STATE_DECIM == 0u);
    if (APP_TLM_REPLAY && open) {
        const size_t r = tlm_build_replay(e, f, sizeof f);
        if (r) (void)usbl_put_frame(USBL_SRC_TLM, f, (uint32_t)r);
    }
    if (!ble && !usb) return;
    const size_t n = tlm_build_state(e, f, sizeof f);
    if (!n) return;
    if (ble) (void)tlm_ble_push(f, (uint16_t)n);
    if (usb) (void)usbl_put_frame(USBL_SRC_TLM, f, (uint32_t)n);
}

/* once after every static calibration; the length is 0 while the frame is written */
void drone_tlm_init_frame(const est_t *e)
{
    s_init_len = 0u;
    BL_BARRIER();
    const size_t n = tlm_build_init(e, (float)APP_STEP_HZ / (float)APP_STEPS_PER_ACC, s_init, sizeof s_init);
    BL_BARRIER();
    s_init_len = (uint16_t)n;
    send(s_init, n, s_now);
}

size_t drone_tlm_get_init(uint8_t *dst, size_t cap)
{
    const uint16_t n = s_init_len;
    if (!n || n > cap) return 0u;
    memcpy(dst, s_init, n);
    return n;
}

static void send_status(uint32_t now, int8_t imu, uint32_t irq_count)
{
    const volatile floop_diag_t *d = floop_diag();
    const est_t *e = floop_est();
    tlm_status_t st;
    uint8_t f[TLM_FRAME_MAX];
    memset(&st, 0, sizeof st);
    st.uptime_ms = now;
    st.irq_count = irq_count;
    st.bus_err = d->bus_err;
    st.fifo_ovr = d->fifo_ovr;
    st.proc_cyc_max = d->proc_cyc_max;
    st.n_gyro = d->n_gyro; st.n_acc = d->n_acc; st.n_mag = d->n_mag;
    st.n_mag_dup = d->n_mag_dup; st.n_sh_nack = d->n_sh_nack;
    st.words_max = (uint16_t)d->words_max;
    st.calib_count = (uint16_t)e->cal.n;
    st.imu_init = imu;
    st.running = e->running;
    st.ble_drop = tlm_ble_dropped();
    st.ble_mtu = tlm_ble_mtu();
    st.ble_state = (uint8_t)tlm_ble_state();
    st.ble_err = tlm_ble_error();
    const size_t n = tlm_encode(TLM_TYPE_STATUS, &st, sizeof st, f, sizeof f);
    send(f, n, now);
}

static int due(uint32_t now, uint32_t *t, uint32_t period)
{
    if ((int32_t)(now - *t) < 0) return 0;
    *t = now + period;
    return 1;
}

void drone_tlm_step(uint32_t now, int8_t imu, uint32_t irq_count)
{
    s_now = now;
    if (due(now, &s_t_status, STATUS_MS)) send_status(now, imu, irq_count);
    const int asked = tlm_ble_take_init_request();
    if (!s_init_len) return;
    if (due(now, &s_t_init, INIT_MS) || asked) send(s_init, s_init_len, now);
}
