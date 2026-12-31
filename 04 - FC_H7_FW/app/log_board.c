/**
 * @file  log_board.c
 */
#include "log_board.h"
#include "app_task.h"
#include "board_pins.h"
#include "board_rev.h"
#include "console.h"
#include "ext_sens.h"
#include "fault.h"
#include "fc_shared.h"
#include "log_feed.h"
#include "log_file.h"
#include "log_task.h"
#include "imu_app.h"
#include "raw_log.h"
#include "sd_card.h"
#include "sdmmc.h"
#include "usb_board.h"
#include "stm32h7xx.h"
#include <string.h>

/* ------------------------------------------------------------ hardware */
static void delay_ms(uint32_t ms) { (void)osDelay(ms); }
static void start(void) { sdmmc_start(); delay_ms(2u); }                 /* 74 clocks before the first command */
static int32_t cmd(uint8_t c, uint32_t arg, sd_resp_t kind, uint32_t r[4]) { return sdmmc_cmd(c, arg, (uint32_t)kind, r); }

static uint16_t sensors(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    return (uint16_t)(e.sensors | ext_sensors());
}

/* what the PC needs to turn the counts into rad/s and g, in body axes */
static uint32_t cycles(void) { return DWT->CYCCNT; }
static void raw_init(void)
{
    static const float map[2][9] = { BOARD_IMU_MAP, BOARD_IMU2_MAP };
    const uint16_t gyro = (uint16_t)(IMU_GYRO_MDPS_LSB * 100.0f);
    raw_info_t i = {
        .fw = { APP_FW_MAJOR, APP_FW_MINOR, APP_FW_PATCH }, .hw_rev = board_rev(), .cycles_hz = SystemCoreClock, .odr_hz = IMU_ODR,
        .gyro_udps = { gyro, gyro }, .acc_ug = { 488u, 976u },
    };
    uint8_t gy, xl;
    imu_app_filters(&gy, &xl);
    i.gy_lpf1 = gy;
    i.xl_lpf2 = xl;
    for (unsigned s = 0; s < 2u; ++s) for (unsigned k = 0; k < 9u; ++k) i.map[s][k] = (int8_t)map[s][k];
    raw_log_init(&i, cycles, osKernelGetTickCount);
}

void log_board_start(osThreadId_t *id)
{
    static const sd_hw_t hw = { start, sdmmc_full_speed, cmd, sdmmc_read, sdmmc_write, delay_ms, osKernelGetTickCount };
    const log_task_cfg_t c = {
        .hw_rev = board_rev(), .fw = { APP_FW_MAJOR, APP_FW_MINOR, APP_FW_PATCH }, .sensors = sensors,
        .open = log_file_open, .present = sd_present, .usb_pump = usb_board_pump,
        .other = raw_log_step,
    };
    raw_init();
    sd_init(&hw);
    logf_set_clock(osKernelGetTickCount);
    *id = log_task_start(&c);
    if (!*id) fault_stop(FAULT_HEAP);
}

/* ------------------------------------------------------------ console */
void log_report(void)
{
    static const char *const state[] = { "NO CARD", "ok", "NOT FAT32", "NO ROOM", "BAD FILE", "CARD ERROR" };
    const uint8_t pct = log_task_pct();
    console_str("log ");
    console_str(state[log_file_state()]);
    if (pct == 0xFFu) { console_str(log_file_state() == LOG_CARD_OK ? ", starting or lost\r\n" : "\r\n"); return; }
    console_kv("used_pct", pct);
    console_kv("logs", log_count());
    console_kv("write_max_ms", sd_slowest_ms());
    console_str(log_is_open() ? " RECORDING\r\n" : "\r\n");
    raw_state_t r;
    raw_log_state(&r);
    if (r.file == LOG_CARD_NONE) return;                     /* never asked for */
    console_str("raw ");
    console_str(state[r.file]);
    console_kv("session", r.session);
    console_kv("lost", r.lost);
    console_kv("ring_max", r.ring_max);
    console_str(r.recording ? " RECORDING\r\n" : "\r\n");
}
