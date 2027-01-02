/**
 * @file  app_task.c
 * @brief AppTask (see app_task.h): start, one step, periodic streams, who has control. The rest is in the files of app_int.h.
 *        Behavioural reference: the app simulator src/sim/simDrone.ts (command(), tick()) and HANDOVER_FW.md §3-§11.
 *
 * The protocol logic is app_step(now): pure C on top of host-testable modules
 * (tlm_ble, app_link, fc_core, params, calib_mgr, cfg_store, checks). The RTOS
 * part is only the task loop at the end of the file (not built with HOST_TEST).
 */
#include "app_int.h"
#include "ack_cache.h"
#include "app_link.h"
#include "boot_confirm.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "rc_input.h"
#include "tlm_ble.h"
#include "tune_run.h"
#include "usb_link.h"
#include <string.h>

#define APP_BLE_OPEN_MS 3000u            /* BLE has control while a command arrived in the last 3 s */

app_state_t app;

static bc_t     s_bc;                    /* confirmation of a test-booted firmware (ADR 0015) */
static uint8_t  s_esc_tlm;               /* an ESC has answered since the start */
static uint8_t  s_usb_was;               /* USB link open at the previous step */
static uint32_t s_t_flight, s_t_nav, s_t_motors, s_t_system, s_t_power, s_t_checks, s_t_caps, s_t_ground;     /* next send times */

/* STREAM_RATES lasts one session: defaults again for every new subscriber (§3 rates) */
static void rates_default(void) { app.hz_flight = 10; app.hz_power = 5; app.hz_nav = 5; app.hz_motors = 5; app.hz_system = 2; }

/* the ESCs can get their supply after the board: the bit comes with the first answer, and stays */
static uint16_t esc_tlm_seen(void)
{
    esc_tlm_t t;
    for (uint8_t m = 1u; app.cfg.esc_tlm && !s_esc_tlm && m <= app.cfg.n_motors; ++m) s_esc_tlm = app.cfg.esc_tlm(m, &t);
    return s_esc_tlm ? PV2_S_ESC_TLM : 0u;
}

static uint16_t sensors_now(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    rc_state_t rc;
    const uint16_t radio = rc_input_read(&rc) ? PV2_S_ELRS : 0u;     /* any RC receiver seen (CAPS bit 9) */
    const uint16_t log = app.cfg.log_pct && app.cfg.log_pct() != 0xFFu ? PV2_S_FLASH_LOG : 0u;     /* a card can come and go */
    return (uint16_t)(e.sensors | ext_sensors() | app.cfg.board_sensors | radio | log | esc_tlm_seen());
}

batt_state_t app_batt(void)
{
    batt_state_t b;
    memset(&b, 0, sizeof b);
    if (app.cfg.batt_monitor) batt_read(&b);
    return b;
}

uint8_t app_armed(void)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    return f.armed;
}

int app_due(uint32_t now, uint32_t *t, uint32_t period_ms)
{
    if ((int32_t)(now - *t) < 0) return 0;
    *t = now + period_ms;
    return 1;
}

static void streams(uint32_t now, uint8_t armed)
{
    if (tlm_ble_state() != TLM_BLE_STREAMING && !app.usb_now) return;
    if (app_due(now, &s_t_flight, 1000u / app.hz_flight)) app_send_flight();
    if (app_due(now, &s_t_nav,    1000u / app.hz_nav))    app_send_nav();
    if (app_due(now, &s_t_motors, 1000u / app.hz_motors)) app_send_motors();
    if (app_due(now, &s_t_system, 1000u / app.hz_system)) app_send_system();
    if (app_due(now, &s_t_checks, armed ? 2000u : 500u)) app_send_checks(0u);
    if (app_due(now, &s_t_caps, 5000u)) app_send_caps();
    if (app.cfg.batt_monitor && app_due(now, &s_t_power, 1000u / app.hz_power)) app_send_power();
}

void app_init(const app_task_cfg_t *cfg)
{
    app.cfg = *cfg;
    if (app.cfg.n_motors == 0u || app.cfg.n_motors > PV2_MOTORS_MAX) app.cfg.n_motors = 4u;
    s_esc_tlm = 0u;
    app.sensors = sensors_now();
    fc_set_sensors(app.sensors);
    ackc_reset();
    const cal_config_t cc = { app.sensors, app.cfg.motors_built, app_cal_apply,
                              app.cfg.batt_monitor ? app_cal_batt : NULL, app_cal_rc, app_cal_test_motor };
    cal_init(&cc, &app.cal);
    app.pend = 0u; app.list_next = -1;
    memset(app.rep, 0, sizeof app.rep);
    app.fl_count = 0u;
    app.have_logmsg = 0u;
    app.owner = LINK_NONE; app.dest = DEST_ALL; app.link = LINK_BLE;
    s_usb_was = app.usb_now = 0u; app.cal_link = LINK_BLE;
    app.chk_have = 0u; app.chk_n = 0u;
    rates_default();
    bc_init(&s_bc);
}

/* MCUboot: confirm the running firmware once it has been healthy for a minute (boot_confirm.h) */
static void boot_confirm_step(uint32_t now)
{
    if (!app.cfg.boot_confirm) return;
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    const bc_in_t in = { e.imu_ok, e.running, app_armed() };
    if (!bc_step(&s_bc, &in, now) || app_fw_busy() || fc_flash_begin() != 0) return;
    bc_result(&s_bc, app.cfg.boot_confirm(), now);
    fc_flash_end();
}

/* the previous run ended with a fault, a watchdog reset or armed: told at every connection until the first ARM */
static uint8_t s_flown;
static void send_restart(uint32_t now)
{
    if (app.cfg.restart && !s_flown) app_send_event(PV2_EV_ERROR, PV2_E_FC_RESTARTED, (int32_t)app.cfg.restart, now);
}

void app_step(uint32_t now)
{
    app.now = now;
    fc_app_alive(now);
    if (app_armed()) s_flown = 1u;
    boot_confirm_step(now);
    /* sensors found later (expansion board plugged in while disarmed) */
    const uint16_t sn = sensors_now();
    if (sn != app.sensors && !app_armed()) {
        app.sensors = sn;
        fc_set_sensors(sn);
        cal_set_sensors(sn);
        if (tlm_ble_state() == TLM_BLE_STREAMING) app_send_caps();
    }

    /* links: who is open, who has control of the configuration */
    app.usb_now = usbl_open(now);
    {
        /* BLE counts as open while the app talks (heartbeat 5 Hz), as USB while a program holds DTR or sent a
         * command in the last 3 s. Windows can keep the radio link of an app that pressed "Disconnect" open, so
         * STREAMING alone kept the control on BLE and a PC opened later never got it (#37, bench 24/11). */
        const uint8_t ble = (uint8_t)(tlm_ble_state() == TLM_BLE_STREAMING &&
                                      appl_silence_ms(now, 0u) < APP_BLE_OPEN_MS);
        if (app.owner == LINK_BLE && !ble) app.owner = LINK_NONE;
        if (app.owner == LINK_USB && !app.usb_now) app.owner = LINK_NONE;
        if (app.owner == LINK_NONE) app.owner = ble ? LINK_BLE : (app.usb_now ? LINK_USB : LINK_NONE);
    }
    /* a program opened the USB port: CAPS, INIT, CHECKS to it, as to a BLE subscriber */
    if (app.usb_now && !s_usb_was) {
        ackc_reset_ops(0x80u, 0x80u);                    /* new USB session: forget its old ACKs only */
        app.dest = LINK_USB;
        app_send_caps(); app_send_init(); app_send_checks(1u);
        app.dest = DEST_ALL;
        if (tlm_ble_state() != TLM_BLE_STREAMING) {
            rates_default();
            s_t_flight = s_t_nav = s_t_motors = s_t_system = s_t_power = now;
            s_t_checks = now + 500u; s_t_caps = now + 5000u;
        }
    }
    s_usb_was = app.usb_now;

    /* new subscriber: CAPS, INIT, CHECKS first, then the periodic streams (§2) */
    if (tlm_ble_take_subscribe()) {
        ackc_reset_ops(0x80u, 0x00u);                    /* BLE entries only: the USB link keeps its cache */
        app.list_next = -1;
        rates_default();
        app.dest = LINK_BLE;
        app_send_caps();
        app_send_init();
        app_send_checks(1u);
        send_restart(now);
        app.dest = DEST_ALL;
        tlm_ble_open_streams();
        s_t_flight = s_t_nav = s_t_motors = s_t_system = s_t_power = now;
        s_t_checks = now + 500u; s_t_caps = now + 5000u;
    }

    app_commands(now);
    app_usb_commands(now);
    app_events(now);
    app_repeats(now);
    app_calibration(now);
    tune_run_calculate();
    app_fw_step(now);

    /* ground information for ARM (10 Hz) */
    if (app_due(now, &s_t_ground, 100u)) {
        app_checks(0u);
        fc_set_ground_info(app.ready, app.batt_fail, cal_running());
        fc_set_fw_busy(app_fw_busy());
    }

    app_battery_flight();
    app_log_out();
    streams(now, app_armed());
    app_list_pace();
}

/* ------------------------------------------------------------------ RTOS shell */
#ifndef HOST_TEST
#include "cmsis_os2.h"

volatile uint8_t g_dbg_app_stop;             /* bench (Live Expressions, props off): 1 = this task stops */
static void AppTask(void *arg)
{
    (void)arg;
    for (;;) {
        while (g_dbg_app_stop) osDelay(5u);
        app_step(osKernelGetTickCount());
        osDelay(5);
    }
}

int app_task_start(const app_task_cfg_t *cfg)
{
    app_init(cfg);
    /* 832 B peak measured under load (issue #61: calibrations, PARAM_SAVE, USB log, motor test, arming) */
    static const osThreadAttr_t a = { .name = "app", .priority = osPriorityBelowNormal,
                                      .stack_size = 2048 };
    return osThreadNew(AppTask, NULL, &a) ? 0 : -1;
}
#endif
