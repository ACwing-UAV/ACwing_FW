/**
 * @file  main.c
 * @brief First firmware of the STM32H743: it starts, checks itself, runs the flight loop on IMU1 and reports. IT DOES NOT
 *        FLY: it cannot arm, no radio link, no motor output (the motor pins are held low, or are inputs on the NUCLEO).
 *
 * With FLASH_TEST=1 it also exercises the configuration flash (flash_test.h) and erases what is saved there.
 *
 * Tasks: imu (the flight loop, imu_task.h), sup (feeds the watchdog when the others are alive), led (1 Hz: all good; 5 Hz:
 * read g_boot), report (figures of
 * tick, stacks and heap once per second, in g_boot and on the console of the NUCLEO).
 */
#include "cfg_store.h"
#include "clock.h"
#include "console.h"
#include "fault.h"
#include "flash_test.h"
#include "imu_task.h"
#include "iwdg.h"
#include "mem.h"
#include "nvm.h"
#include "pins.h"
#include "selftest.h"
#include "watch.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx.h"

/** Everything the debugger needs to see, in one place */
typedef struct {
    uint32_t       clock;             /**< clock_source_t                       */
    uint32_t       reset_flags;       /**< RCC_RSR of this start                */
    fault_record_t last_fault;        /**< of the previous run                  */
    selftest_t     selftest;
    uint32_t       cfg_seq;           /**< saves of the configuration, 0 = none valid */
    uint32_t       cfg_cycles;        /**< time to read it at the start */
    uint32_t       uptime_s;
    uint32_t       tick;
    uint32_t       heap_free, heap_min;
    uint32_t       stack_free[4];     /**< bytes never used: sup, led, report, imu */
} boot_info_t;

volatile boot_info_t g_boot;

static watch_t s_watch;
static int s_id_led, s_id_report, s_id_imu;
static osThreadId_t s_task[4];

static uint8_t healthy(void)
{
    return (uint8_t)(g_boot.clock == CLOCK_HSE && g_boot.last_fault.reason == FAULT_NONE &&
                     g_boot.selftest.passed == SELFTEST_ALL);
}

/* ------------------------------------------------------------ tasks */
static void sup_task(void *arg)
{
    (void)arg;
    for (;;) {
        if (watch_ok(&s_watch, osKernelGetTickCount())) iwdg_feed();
        osDelay(10u);
    }
}

static void led_task(void *arg)
{
    (void)arg;
    const uint32_t half = healthy() ? 500u : 100u;
    for (uint8_t on = 1u;; on ^= 1u) {
        pin_write(PIN_LED_STAT, on);
        watch_report(&s_watch, s_id_led, osKernelGetTickCount());
        osDelay(half);
    }
}

static void imu_alive(void) { watch_report(&s_watch, s_id_imu, osKernelGetTickCount()); }

static void report_boot(void)
{
    console_str("\r\n" BOARD_NAME " boot test, does not fly\r\n");
    console_kv("clock", g_boot.clock);
    console_kv("mhz", SystemCoreClock / 1000000u);
    console_kx("reset", g_boot.reset_flags);
    console_kv("selftest", g_boot.selftest.passed);
    console_kv("iekf_cycles", g_boot.selftest.iekf_cycles);
    console_kv("cfg", g_boot.cfg_seq);
    console_kv("cfg_cycles", g_boot.cfg_cycles);
    console_kv("last_fault", g_boot.last_fault.reason);
    console_kv("faults", g_boot.last_fault.count);
    console_kx("pc", g_boot.last_fault.pc);
    console_str("\r\n");
}

static void measure(void)
{
    g_boot.tick = osKernelGetTickCount();
    g_boot.heap_free = xPortGetFreeHeapSize();
    g_boot.heap_min = xPortGetMinimumEverFreeHeapSize();
    for (unsigned i = 0; i < 4u; ++i) g_boot.stack_free[i] = osThreadGetStackSpace(s_task[i]);
}

static void report_line(void)
{
    console_kv("up", g_boot.uptime_s);
    console_kv("tick", g_boot.tick);
    console_kv("heap", g_boot.heap_free);
    console_kv("heap_min", g_boot.heap_min);
    console_kv("stack_sup", g_boot.stack_free[0]);
    console_kv("stack_led", g_boot.stack_free[1]);
    console_kv("stack_report", g_boot.stack_free[2]);
    console_kv("stack_imu", g_boot.stack_free[3]);
    console_str("\r\n");
}

static void report_task(void *arg)
{
    (void)arg;
    report_boot();
    for (;;) {
        measure();
        report_line();
        imu_report();
        watch_report(&s_watch, s_id_report, osKernelGetTickCount());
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
}

int main(void)
{
    pins_safe();                                    /* first of all: the motor outputs */
    mem_init();
    start_info();
    g_boot.clock = clock_init();
    iwdg_start();
    console_init();
    selftest_t st;
    selftest_run(&st);
    g_boot.selftest = st;
    iwdg_feed();
    config_read();
    iwdg_feed();

    osKernelInitialize();
    watch_init(&s_watch);
    s_id_led = watch_add(&s_watch, 700u, 0u);
    s_id_report = watch_add(&s_watch, 1500u, 0u);
    s_id_imu = watch_add(&s_watch, IMU_TASK_LIMIT, 0u);
    start_task(0u, sup_task, "sup", 512u, osPriorityHigh);
    start_task(1u, led_task, "led", 512u, osPriorityNormal);
    start_task(2u, report_task, "report", 1024u, osPriorityLow);
    imu_task_start(&s_task[3], imu_alive);
#if FLASH_TEST
    const osThreadAttr_t ft = { .name = "flash", .stack_size = 4096u, .priority = osPriorityBelowNormal };
    if (!osThreadNew(flash_test_task, NULL, &ft)) fault_stop(FAULT_HEAP);
#endif
    nvm_on_wait(flash_wait);
    osKernelStart();
    fault_stop(FAULT_HEAP);                         /* the scheduler returns only without memory */
}

/* ------------------------------------------------------------ hooks of FreeRTOS */
void vApplicationStackOverflowHook(TaskHandle_t t, char *name) { (void)t; (void)name; fault_stop(FAULT_STACK); }
void vApplicationMallocFailedHook(void) { fault_stop(FAULT_HEAP); }
