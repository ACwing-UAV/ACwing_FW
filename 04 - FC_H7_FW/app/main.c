/**
 * @file  main.c
 * @brief Firmware of the STM32H743 so far: it starts, checks itself, runs the flight loop on IMU1 and talks to the app through
 *        the BLE bridge. IT DOES NOT FLY: it cannot arm (no_arm.h) and has no motor output (the motor pins are held low, or
 *        are inputs on the NUCLEO). With MOTORS_ENABLE=1 it drives ESCs on the bench, propellers off (with_motors.h).
 *
 * With FLASH_TEST=1 it also exercises the configuration flash (flash_test.h) and erases what is saved there.
 *
 * Tasks: imu (the flight loop, imu_task.h), sens (barometer and compass, sens_task.h), ext (Qwiic ports, ext_sens.h), log (the flight
 * log on the microSD card, log_board.h, and the USB port, usb_board.h), link (the BLE bridge, link_task.h), app (the protocol, pilot.h), rc (the radio receiver, rc_task.h), sup (feeds the watchdog when the others are alive), led (yellow 1 Hz: all good; 4 Hz: read g_boot; red LED and buzzer: alarm.h), report
 * (figures of tick, stacks and heap once per second, in g_boot and on the console of the NUCLEO).
 */
#include "alarm.h"
#include "batt_board.h"
#include "batt_task.h"
#include "board_rev.h"
#include "cfg_store.h"
#include "clock.h"
#include "console.h"
#include "ext_sens.h"
#include "fault.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flash_test.h"
#include "fw_board.h"
#include "imu_task.h"
#include "iwdg.h"
#include "link_task.h"
#include "log_board.h"
#include "mem.h"
#include "motor_select.h"
#include "nvm.h"
#include "pilot.h"
#include "pins.h"
#include "qwiic_board.h"
#include "rc_report.h"
#include "restart_why.h"
#include "selftest.h"
#include "sens_task.h"
#include "usb_board.h"
#include "watch.h"
#include <string.h>
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx.h"

enum { T_SUP, T_LED, T_REPORT, T_IMU, T_LINK, T_SENS, T_EXT, T_LOG, T_APP, T_N };
static const char *const s_name[T_N] = { "sup", "led", "report", "imu", "link", "sens", "ext", "log", "app" };

/** Everything the debugger needs to see, in one place */
typedef struct {
    uint32_t       clock;             /**< clock_source_t                       */
    uint32_t       reset_flags;       /**< RCC_RSR of this start                */
    fault_record_t last_fault;        /**< of the previous run                  */
    uint32_t       restart;           /**< the same for the app (restart_why.h) */
    selftest_t     selftest;
    uint32_t       cfg_seq;           /**< saves of the configuration, 0 = none valid */
    uint32_t       cfg_cycles;        /**< time to read it at the start */
    uint32_t       uptime_s;
    uint32_t       tick;
    uint32_t       heap_free, heap_min;
    uint32_t       stack_free[T_N];   /**< bytes never used, in the order of T_SUP ... */
} boot_info_t;

volatile boot_info_t g_boot;

static watch_t s_flying, s_still;                   /* judged always; only disarmed: a reset stops the motors */
static int s_id_led, s_id_report, s_id_imu, s_id_link;
static osThreadId_t s_task[T_APP];                  /* the app task measures itself (mem_health) */

static uint8_t healthy(void)
{
    return (uint8_t)(g_boot.clock == CLOCK_HSE && g_boot.last_fault.reason == FAULT_NONE &&
                     g_boot.selftest.passed == SELFTEST_ALL);
}

/* ------------------------------------------------------------ tasks */
/* without the IMU task nobody flies. A late LED, console or link does not stop the motors: a lost link has its failsafe */
static uint8_t alive(uint32_t now)
{
    return (uint8_t)(watch_ok(&s_flying, now) && (fc_armed() || watch_ok(&s_still, now)) && !fc_app_stuck(now));
}

static void sup_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (alive(osKernelGetTickCount())) iwdg_feed();
        osDelay(10u);
    }
}

static void alarm_read(alarm_in_t *in)
{
    fsh_est_t e;
    fsh_est_read(&e);
    const int8_t m = ml_state();
    *in = (alarm_in_t){ .motor_lost = (uint8_t)(m == ML_ESC_LOST || m == ML_MOTOR_LOST), .est_running = e.running,
                        .board_bad = (uint8_t)(g_boot.clock != CLOCK_HSE || g_boot.selftest.passed != SELFTEST_ALL),
                        .fault_restart = (uint8_t)(g_boot.last_fault.reason != FAULT_NONE) };
#if BATT_ENABLE && !FLASH_TEST
    batt_state_t b;
    batt_read(&b);
    if (b.present) in->batt_level = b.level;
#endif
}

/* the yellow LED, the red one and the buzzer, in steps of ALARM_SLOT_MS */
static void led_task(void *arg)
{
    (void)arg;
    static alarm_t a;
    const uint32_t half = healthy() ? 4u : 1u;                 /* slots */
    for (uint32_t n = 0u;; ++n) {
        alarm_in_t in;
        alarm_read(&in);
        const alarm_out_t o = alarm_step(&a, &in);
        pin_write(PIN_LED_STAT, (uint8_t)((n / half) % 2u == 0u));
        pin_write(PIN_LED_DIN, o.red);
#if BOARD_BUZZER
        pin_write(PIN_BUZZER, o.buzzer);
#endif
        watch_report(&s_still, s_id_led, osKernelGetTickCount());
        osDelay(ALARM_SLOT_MS);
    }
}

static void imu_alive(void)  { watch_report(&s_flying, s_id_imu, osKernelGetTickCount()); }
static void link_alive(void) { watch_report(&s_still, s_id_link, osKernelGetTickCount()); }

#if MOTORS_ENABLE
#define MOTORS_NOTE "; MOTOR OUTPUTS ON: PROPELLERS OFF"
#else
#define MOTORS_NOTE ""
#endif

static void report_boot(void)
{
    console_str("\r\n" BOARD_NAME " boot test, does not fly" MOTORS_NOTE "\r\n");
    console_kv("clock", g_boot.clock);
    console_kv("mhz", SystemCoreClock / 1000000u);
    console_str(board_rev_ok() ? "" : " IMAGE FOR ANOTHER BOARD, NO MOTORS");
    console_kx("reset", g_boot.reset_flags);
    console_kv("selftest", g_boot.selftest.passed);
    console_kv("iekf_cycles", g_boot.selftest.iekf_cycles);
    console_kv("cfg", g_boot.cfg_seq);
    console_kv("cfg_cycles", g_boot.cfg_cycles);
    console_kv("last_fault", g_boot.last_fault.reason);
    console_kv("faults", g_boot.last_fault.count);
    console_kx("pc", g_boot.last_fault.pc);
    console_kx("restart", g_boot.restart);
    console_str("\r\n");
}

static void measure(void)
{
    g_boot.tick = osKernelGetTickCount();
    g_boot.heap_free = xPortGetFreeHeapSize();
    g_boot.heap_min = xPortGetMinimumEverFreeHeapSize();
    for (unsigned i = 0; i < T_APP; ++i) g_boot.stack_free[i] = osThreadGetStackSpace(s_task[i]);
}

static void report_line(void)
{
    console_kv("up", g_boot.uptime_s);
    console_kv("tick", g_boot.tick);
    console_kv("heap", g_boot.heap_free);
    console_kv("heap_min", g_boot.heap_min);
    console_str(" stack free");
    for (unsigned i = 0; i < T_N; ++i) console_kv(s_name[i], g_boot.stack_free[i]);
    console_str("\r\n");
}

/* called by the app task, for the SYSTEM frame */
static __attribute__((unused)) void mem_health(uint16_t *heap, uint16_t *stack, char task[4])
{
    unsigned least = T_APP;
    g_boot.stack_free[T_APP] = osThreadGetStackSpace(osThreadGetId());
    for (unsigned i = 0; i < T_APP; ++i)
        if (g_boot.stack_free[i] && g_boot.stack_free[i] < g_boot.stack_free[least]) least = i;     /* 0 = not measured yet */
    *heap = (uint16_t)xPortGetMinimumEverFreeHeapSize();                                             /* 32 KB in all */
    *stack = (uint16_t)g_boot.stack_free[least];
    memcpy(task, s_name[least], 4u);          /* not terminated in the frame */
}

static void report_task(void *arg)
{
    (void)arg;
    report_boot();
    for (;;) {
        measure();
        report_line();
        imu_report();
        sens_report();
        qwiic_report();
        log_report();
        usb_board_report();
#if BATT_ENABLE && !FLASH_TEST
        batt_board_report();
#endif
        rc_report();
        link_report();
#if MCUBOOT && !FLASH_TEST
        fw_board_report();
#endif
        watch_report(&s_still, s_id_report, osKernelGetTickCount());
        osDelay(1000u);
        g_boot.uptime_s++;
    }
}

/* an erase takes 1 s or more: the other tasks run meanwhile */
static void flash_wait(void) { osDelay(1u); }

#if FLASH_TEST
static void report_flash_test(const flash_test_t *t)
{
    console_str("FLASH TEST");
    console_kv("saves", t->saves);
    console_kv("failed", t->failed);
    console_kv("ecc_seen", t->ecc_seen);
    console_kv("save_us", t->save_us);
    console_kv("erase_save_us", t->erase_save_us);
    console_kv("ticks_lost", t->ticks_lost);
    console_str("\r\n");
}

static void flash_test_task(void *arg)
{
    (void)arg;
    flash_test_t t;
    osDelay(100u);                                  /* after the first lines of the console */
    flash_test_run(&t);
    report_flash_test(&t);
    osThreadExit();
}
#endif

/* ------------------------------------------------------------ start */
static void config_read(void)
{
    static cfg_image_t img;
    const uint32_t t0 = DWT->CYCCNT;
    if (cfg_load(&img) == 0) g_boot.cfg_seq = img.seq;
    g_boot.cfg_cycles = DWT->CYCCNT - t0;
}

static void start_task(unsigned i, osThreadFunc_t f, const char *name, uint32_t stack, osPriority_t prio)
{
    const osThreadAttr_t a = { .name = name, .stack_size = stack, .priority = prio };
    s_task[i] = osThreadNew(f, NULL, &a);
    if (!s_task[i]) fault_stop(FAULT_HEAP);
}

static void start_info(void)
{
    fault_record_t last;
    g_boot.reset_flags = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;
    fault_init(&last);
    g_boot.last_fault = last;
    g_boot.restart = restart_why(&last, g_boot.reset_flags);
}

int main(void)
{
    pins_safe();                                    /* first of all: the motor outputs */
    mem_init();
    start_info();
    g_boot.clock = clock_init();
    iwdg_start(IWDG_MS);
    board_rev_read();
    console_init();
    selftest_t st;
    selftest_run(&st);
    g_boot.selftest = st;
    iwdg_feed();
    config_read();
    pilot_load();
    iwdg_feed();

    osKernelInitialize();
    watch_init(&s_flying);
    watch_init(&s_still);
    s_id_led = watch_add(&s_still, 700u, 0u);
    s_id_report = watch_add(&s_still, 1500u, 0u);
    s_id_imu = watch_add(&s_flying, IMU_TASK_LIMIT, 0u);
    s_id_link = watch_add(&s_still, LINK_TASK_LIMIT, 0u);
    start_task(T_SUP, sup_task, "sup", 512u, osPriorityHigh);
    start_task(T_LED, led_task, "led", 512u, osPriorityNormal);
    start_task(T_REPORT, report_task, "report", 1024u, osPriorityLow);
    imu_task_start(&s_task[T_IMU], imu_alive);
    sens_task_start(&s_task[T_SENS]);
    s_task[T_EXT] = ext_sens_start();
    if (!s_task[T_EXT]) fault_stop(FAULT_HEAP);
    log_board_start(&s_task[T_LOG]);
    link_task_start(&s_task[T_LINK], link_alive);
#if FLASH_TEST                                       /* the only writer of the flash: the app cannot save meanwhile */
    const osThreadAttr_t ft = { .name = "flash", .stack_size = 4096u, .priority = osPriorityBelowNormal };
    if (!osThreadNew(flash_test_task, NULL, &ft)) fault_stop(FAULT_HEAP);
#else
    pilot_start(mem_health, g_boot.restart);
#endif
    nvm_on_wait(flash_wait);
    osKernelStart();
    fault_stop(FAULT_HEAP);                         /* the scheduler returns only without memory */
}

/* ------------------------------------------------------------ hooks of FreeRTOS */
void vApplicationStackOverflowHook(TaskHandle_t t, char *name) { (void)t; (void)name; fault_stop(FAULT_STACK); }
void vApplicationMallocFailedHook(void) { fault_stop(FAULT_HEAP); }
