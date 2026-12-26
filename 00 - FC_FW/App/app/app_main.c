/**
 * @file  app_main.c
 * @brief The STM32WB55 board: start-up, tasks, interrupts and the bindings of the flight loop (flight_loop.h).
 *
 *   INT1 LSM6DSV16X (FIFO threshold, 960 Hz)
 *        |  EXTI ISR: timestamp DWT + osThreadFlagsSet
 *        v
 *   ImuTask  (osPriorityRealtime): the portable flight loop, flight_loop.c (samples, estimator,
 *        altitude, flight core, control, motors, watchdog feed)
 *        |  qTlm (240 Hz snapshots, never blocking)
 *        v
 *   TelemetryTask (osPriorityBelowNormal)   UART DMA -> VCP ST-LINK
 *        |  (APP_TLM_BLE = 1) same frames, STATE decimated, no REPLAY
 *        v
 *   tlm_ble ring  ->  BleTxThread (ble_tlm_svc.c)  ->  GATT notifications
 *                     (BLE stack on the Cortex-M0+, IPCC)
 *
 * ImuTask remains the only high-priority task: BLE never touches it.
 *
 * Protocol v2 (ACwing Pilot app, HANDOVER_FW.md):
 *   The flight loop also runs the flight core (fc_core: arming, modes, TAKEOFF/
 *   LAND/HOLD, failsafes) at ~250 Hz and the vertical estimator (alt_est: baro on
 *   the sensor hub, ToF from the ExtTask), and it is the only one that feeds
 *   the independent watchdog. AppTask (app_task.c) handles commands,
 *   parameters, flash, calibrations and the v2 frames. ExtTask (ext_sens.c)
 *   polls the ACwing Flow board on the Qwiic bus.
 */
#include "app_main.h"
#include "app_config.h"
#include "cmsis_os2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "imu_i2c.h"
#include "imu_lsm6dsv16x.h"
#include "flight_loop.h"
#include "est_config.h"
#include "motors.h"
#include "motor_select.h"
#include "fault.h"
#include "app_link.h"
#include "telemetry.h"
#include "tlm_uart.h"
#include "tlm_ble.h"
#include "tlm_build.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "app_task.h"
#include "boot_slot.h"
#include "ext_sens.h"
#include "proto_v2.h"
#include "batt_task.h"
#include "batt_adc.h"
#include "log_task.h"
#include "log_feed.h"
#include "log_flash_ram.h"
#include "usb_cdc.h"
#include "usb_link.h"
#include "rc_task.h"
#include <string.h>

extern I2C_HandleTypeDef  hi2c1;     /* PB8 SCL (D15) / PB9 SDA (D14)          */
extern UART_HandleTypeDef huart1;    /* PB6/PB7 -> ST-LINK virtual COM port     */

/* PA15 = D5 = LSM6DSV16X INT1 on the IKS4A1. CubeMX label "IMU_INT1". */
#ifndef IMU_INT1_Pin
#error "In CubeMX, assign the label IMU_INT1 to pin PA15 (GPIO_EXTI15)"
#endif

#define FLAG_IMU_IRQ 0x0001u

/* ---- watchdog: LSI 32 kHz / 32 = 1 kHz, reload 500 -> 0.5 s ----
 * Fed ONLY by the ImuTask (the control loop). A stalled BLE stack, CPU2,
 * AppTask or flash write cannot keep it alive; a stalled control loop resets
 * the MCU (motors off at reset). Frozen while the debugger halts the core. */
#define APP_IWDG_RELOAD   500u
#define FC_SERVICE_MS     4u        /* flight core ~250 Hz */

/* ------------------------------------------------------------------ */
static osThreadId_t       s_imuTask;
static osMessageQueueId_t qTlm;
static volatile uint32_t  s_irqCyc;
static volatile uint32_t  s_irqCount, s_tlmDrop;
static volatile uint32_t  s_recoverErr;           /* I2C bus still stuck after imu_i2c_recover */
static volatile int8_t    s_imuInit = 1;          /* 1 = in progress, 0 = OK, <0 error */

static imu_t   s_imu;

typedef struct {
    uint16_t len;
    uint8_t  bytes[TLM_FRAME_MAX];
} tlm_msg_t;

uint8_t                  g_initFrame[TLM_FRAME_MAX];
volatile uint16_t        g_initLen;

/* ------------------------------------------------------------------ */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

void app_exti(uint16_t pin)
{
    if (pin != IMU_INT1_Pin) return;
    s_irqCyc = DWT->CYCCNT;
    s_irqCount++;
    if (s_imuTask) (void)osThreadFlagsSet(s_imuTask, FLAG_IMU_IRQ);
}

void app_i2c_rx_cplt(I2C_HandleTypeDef *h)    { imu_i2c_rx_cplt_isr(h); }
void app_i2c_error(I2C_HandleTypeDef *h)      { imu_i2c_error_isr(h); }
void app_uart_tx_cplt(UART_HandleTypeDef *h)  { tlm_uart_tx_cplt_isr(h); }

/* ---------------- telemetry of the estimator (ImuTask context) ---------------- */
static tlm_msg_t s_msg;     /* built here, copied into the queue */

static void push_frame(size_t len)
{
    if (!len) return;
    s_msg.len = (uint16_t)len;
    if (osMessageQueuePut(qTlm, &s_msg, 0, 0) != osOK) s_tlmDrop++;
}

static void on_state(const est_t *e)
{
    static uint32_t n;
#if APP_TLM_REPLAY
    const uint32_t dec = APP_TLM_DECIM_REPLAY;
#else
    const uint32_t dec = APP_TLM_DECIMATION;
#endif
    if ((n++ % dec) == 0)
        push_frame(tlm_build_state(e, s_msg.bytes, sizeof s_msg.bytes));
#if APP_TLM_REPLAY
    push_frame(tlm_build_replay(e, s_msg.bytes, sizeof s_msg.bytes));
#endif
}

static void on_init(const est_t *e)
{
    g_initLen = (uint16_t)tlm_build_init(e, (float)APP_STEP_HZ / (float)APP_STEPS_PER_ACC,
                                         g_initFrame, sizeof g_initFrame);
    /* queued immediately: it must precede the first REPLAY */
    memcpy(s_msg.bytes, g_initFrame, g_initLen);
    push_frame(g_initLen);
}

/* ================================================================== */
static void iwdg_start(void)
{
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;   /* halted by the debugger: no reset */
    IWDG->KR  = 0xCCCCu;                                  /* start (LSI forced on)             */
    IWDG->KR  = 0x5555u;                                  /* unlock PR / RLR                    */
    IWDG->PR  = 3u;                                       /* /32 -> 1 kHz                       */
    IWDG->RLR = APP_IWDG_RELOAD;
    uint32_t t = 0;
    while (IWDG->SR != 0u && ++t < 100000u) { }           /* registers updated                  */
    IWDG->KR  = 0xAAAAu;
}

/* ================================================================== */
/* bindings of the flight loop (floop_board_t), ImuTask context */
/* the AppTask has stopped and the drone is disarmed: the reset is the only way back */
static void     wdg_feed(void)
{
    fault_bench();
    if (!fc_app_stuck(osKernelGetTickCount())) IWDG->KR = 0xAAAAu;
}
static uint32_t cycles(void)     { return DWT->CYCCNT; }
static uint32_t idle_cycles(void) { return ulTaskGetIdleRunTimeCounter(); }

static uint8_t wait_samples(uint32_t timeout_ms, uint32_t *edge_cyc)
{
    const uint32_t fl = osThreadFlagsWait(FLAG_IMU_IRQ, osFlagsWaitAny, timeout_ms);
    *edge_cyc = s_irqCyc;
    return (uint8_t)((fl & osFlagsError) == 0u);
}

/* timeout only for a stuck bus: 48 words = 336 bytes take ~8 ms at 400 kHz */
static int32_t fifo_read(uint8_t *raw, uint16_t len) { return imu_i2c_read_dma(IMU_FIFO_REG, raw, len, 12); }

static const imu_config_t s_imuCfg = {
    .odr = APP_IMU_ODR, .watermark_words = APP_IMU_WATERMARK,
    .gy_lpf1_bw = APP_GY_LPF1_BW, .xl_lpf2_enable = APP_XL_LPF2_ENABLE,
    .xl_lpf2_bw = APP_XL_LPF2_BW, .mag_enable = 1, .mag_fast = APP_MAG_FAST,
    .baro_enable = 1
};

/* IMU recovery (#106): delays that keep the IWDG fed while imu_init waits (sensor hub polls), unless the watch has
 * decided to let it expire */
static void dly_feed(uint32_t ms)
{
    floop_wdg_feed();
    osDelay(ms);
    floop_wdg_feed();
}

/* I2C bus recovery, then the IMU (and its sensor hub) configured again from scratch */
static int32_t imu_restart(void)
{
    sensor_bus_t bus;
    imu_i2c_make_bus(&bus, &hi2c1, IMU_I2C_ADDR_7BIT);
    const bus_delay_fn plain = bus.delay_ms;
    s_imuInit = 1;                                     /* STATUS: in progress; CHECKS IMU: FAIL */
    if (imu_i2c_recover() != 0) s_recoverErr++;
    bus.delay_ms = dly_feed;
    const int32_t st = imu_init(&s_imu, &bus, &s_imuCfg);
    s_imu.bus.delay_ms = plain;
    s_imu.ctx.mdelay = plain;
    s_imuInit = (int8_t)st;
    return st;
}

/* first configuration of the IMU: tried until it answers */
static void imu_first_init(void)
{
    sensor_bus_t bus;
    imu_i2c_make_bus(&bus, &hi2c1, IMU_I2C_ADDR_7BIT);
    for (;;) {
        const int32_t st = imu_init(&s_imu, &bus, &s_imuCfg);
        s_imuInit = (int8_t)st;           /* visible in the STATUS packet */
        if (st == IMU_OK) return;
#ifdef LED1_GPIO_Port
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
#endif
        /* no estimate: the core cannot arm, but it answers commands */
        fc_service(osKernelGetTickCount(), 0u, NULL);
        osDelay(200);
    }
}

static void loop_init(void)
{
    _Static_assert(APP_STEP_HZ / APP_STEPS_PER_ACC == FLOOP_ACC_HZ, "accelerometer window rate of the flight loop");
    static const floop_board_t board = {
        .now_ms = osKernelGetTickCount, .cycles = cycles, .idle_cycles = idle_cycles, .wait_samples = wait_samples, .fifo_read = fifo_read,
        .imu_restart = imu_restart, .wdg_feed = wdg_feed, .on_state = on_state, .on_init = on_init
    };
    static const float M[9] = MAG_AXIS_MAP;
    est_config_t ec;
    app_est_config(&ec);                       /* app_config.h values (est_config.c) */
    memcpy(ec.mag_map, M, sizeof M);
    const floop_cfg_t cfg = {
        .imu = &s_imu, .est = &ec, .step_hz = APP_STEP_HZ, .watermark_words = APP_IMU_WATERMARK,
        .cycles_hz = SystemCoreClock, .service_ms = FC_SERVICE_MS, .trace = APP_TLM_REPLAY
    };
    floop_init(&board, &cfg);
}

static void ImuTask(void *arg)
{
    (void)arg;
    imu_first_init();
    loop_init();
    iwdg_start();
    floop_start();
    for (;;) floop_step();
}

/* ================================================================== */
/* One frame to every link: UART always, USB when a program has the port open,
 * BLE with its own selection */
static void tx_frame(const uint8_t *f, uint16_t len)
{
#if APP_TLM_UART
    (void)tlm_uart_send(f, len, APP_TLM_TX_TIMEOUT_MS);
#endif
#if APP_USB_CDC && APP_USB_TLM
    if (usbl_open(osKernelGetTickCount())) (void)usbl_put_frame(USBL_SRC_TLM, f, len);
#endif
#if APP_TLM_BLE
    if (len < TLM_OVERHEAD) return;
    switch (f[2]) {
    case TLM_TYPE_STATE: {
        const uint16_t seq = (uint16_t)(f[4] | ((uint16_t)f[5] << 8));   /* tlm_state_t.seq */
        if (tlm_ble_want_state(seq)) (void)tlm_ble_push(f, len);
        break;
    }
    case TLM_TYPE_REPLAY:
        break;                                  /* ~44 kB/s: USB only */
    default:                                    /* INIT, STATUS */
        (void)tlm_ble_push(f, len);
        break;
    }
#endif
}

static void send_status(uint8_t *frame, size_t cap)
{
    const volatile floop_diag_t *d = floop_diag();
    const est_t *e = floop_est();
    tlm_status_t st;
    st.uptime_ms    = osKernelGetTickCount();
    st.irq_count    = s_irqCount;
    st.bus_err      = d->bus_err + s_recoverErr;
    st.fifo_ovr     = d->fifo_ovr;
    st.tlm_drop     = s_tlmDrop;
    st.uart_drop    = tlm_uart_dropped();
    st.proc_cyc_max = d->proc_cyc_max;
    st.n_gyro = d->n_gyro;  st.n_acc = d->n_acc;  st.n_mag = d->n_mag;
    st.n_mag_dup = d->n_mag_dup;  st.n_sh_nack = d->n_sh_nack;
    st.words_max   = (uint16_t)d->words_max;
    st.calib_count = (uint16_t)e->cal.n;
    st.imu_init    = s_imuInit;
    st.running     = e->running;
    st.ble_drop    = tlm_ble_dropped();
    st.ble_mtu     = tlm_ble_mtu();
    st.ble_state   = (uint8_t)tlm_ble_state();
    st.ble_err     = tlm_ble_error();
    const size_t len = tlm_encode(TLM_TYPE_STATUS, &st, sizeof st, frame, cap);
    if (len) tx_frame(frame, (uint16_t)len);
}

static void TelemetryTask(void *arg)
{
    (void)arg;
    static tlm_msg_t msg;
    uint8_t  frame[128];
    uint32_t n = 0;
#if APP_TLM_UART
    (void)tlm_uart_init(&huart1);
#endif

    uint32_t nextStatus = osKernelGetTickCount();
    for (;;) {
        /* STATUS at 10 Hz and LED heartbeat: independent of IMU and filter */
        const uint32_t now = osKernelGetTickCount();
        if ((int32_t)(now - nextStatus) >= 0) {
            nextStatus += 100u;
            send_status(frame, sizeof frame);
#ifdef LED2_GPIO_Port
            if ((now / 100u) % 5u == 0u) HAL_GPIO_TogglePin(LED2_GPIO_Port, LED2_Pin);
#endif
        }

#if APP_TLM_BLE
        /* a BLE client has just subscribed (or asked): INIT right away */
        if (g_initLen && tlm_ble_take_init_request())
            (void)tlm_ble_push(g_initFrame, g_initLen);
#endif
        if (osMessageQueueGet(qTlm, &msg, NULL, 10) != osOK) continue;
        tx_frame(msg.bytes, msg.len);
        /* INIT repeated ~once per second for late listeners */
        if (g_initLen && (++n % APP_INIT_EVERY_N) == 0)
            tx_frame(g_initFrame, g_initLen);
    }
}

/* ================================================================== */
static size_t get_init(uint8_t *dst, size_t cap)
{
    const uint16_t n = g_initLen;
    if (!n || n > cap) return 0;
    memcpy(dst, g_initFrame, n);
    return n;
}

static void arm_outputs(uint8_t armed)
{
    motors_arm(armed);
    fault_note_armed(armed);
}

/* a missing task shows only when something needs it: say it at the start */
static osThreadId_t must(osThreadId_t t)
{
    if (!t) fault_stop(RST_MEMORY);
    return t;
}

static void motor_test_hook(uint8_t m, float duty) { motors_test(ml_output(ml_now(), m), duty); }

/* memory health for SYSTEM (AppTask, 2 Hz). The task handles are listed once; then ONE stack is measured per call
 * (uxTaskGetStackHighWaterMark does not suspend the scheduler, unlike uxTaskGetSystemState for all of them, which
 * would delay the ImuTask), and the smallest margin seen per task is kept. */
#define MEM_TASKS_MAX 20u
static void mem_health(uint16_t *heap, uint16_t *stack, char task[4])
{
    static TaskHandle_t h[MEM_TASKS_MAX];
    static uint32_t     least[MEM_TASKS_MAX];
    static UBaseType_t  n, next;
    const size_t hp = xPortGetMinimumEverFreeHeapSize();
    *heap = (uint16_t)(hp > 0xFFFFu ? 0xFFFFu : hp);
    if (n == 0u || n != uxTaskGetNumberOfTasks()) {        /* first call, or a task was created since */
        static TaskStatus_t ts[MEM_TASKS_MAX];
        n = (uxTaskGetNumberOfTasks() <= MEM_TASKS_MAX) ? uxTaskGetSystemState(ts, MEM_TASKS_MAX, NULL) : 0u;
        for (UBaseType_t i = 0; i < n; ++i) {
            h[i] = ts[i].xHandle;
            least[i] = (uint32_t)ts[i].usStackHighWaterMark * sizeof(StackType_t);
        }
        next = 0u;
    }
    if (n == 0u) { *stack = 0xFFFFu; return; }
    const uint32_t m = (uint32_t)uxTaskGetStackHighWaterMark(h[next]) * sizeof(StackType_t);
    if (m < least[next]) least[next] = m;
    next = (next + 1u) % n;
    UBaseType_t w = 0u;
    for (UBaseType_t i = 1; i < n; ++i) if (least[i] < least[w]) w = i;
    *stack = (uint16_t)(least[w] > 0xFFFFu ? 0xFFFFu : least[w]);
    memset(task, 0, 4);
    const char *nm = pcTaskGetName(h[w]);
    for (int i = 0; i < 4 && nm && nm[i]; ++i) task[i] = nm[i];
}

/* log flash of this board (APP_LOG_FLASH) */
static const log_flash_t *log_flash(void)
{
#if APP_LOG_FLASH == 1
    static uint8_t     ram[APP_LOG_RAM_KB * 1024u];
    static log_flash_t f;
    static uint8_t     init;
    if (!init) { log_flash_ram_init(&f, ram, sizeof ram); init = 1u; }
    return &f;
#elif APP_LOG_FLASH == 2
    /* W25Q128JV on SPI1 (shared with the IMU): bound with the rev A port (bsp/) */
    return NULL;
#else
    return NULL;
#endif
}

static uint16_t log_sensors(void)
{
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    return (uint16_t)(e.sensors | ext_sensors());
}

void app_start(void)
{
    fault_boot();
    dwt_init();
    motors_init();                       /* disarmed, MOTORS_ENABLE = 0 in phase 1 */
    qTlm = osMessageQueueNew(16, sizeof(tlm_msg_t), NULL);
    imu_i2c_bus_init(&hi2c1);

    /* flash image: parameters, name, calibrations (posted to the ImuTask) */
    const cal_set_t *saved;
    {
        static const float H[3] = MAG_HARD_IRON;
        saved = app_task_boot(H);
    }
    const uint8_t batt = (uint8_t)(APP_BATT_ADC && batt_adc_init() == 0);
    {
        const fc_config_t fc = { .sensors = 0u, .n_motors = ml_boot(MOTORS_N)->layout->n, .motors_built = MOTORS_ENABLE,
                                 .motors_arm = arm_outputs, .motor_test = motor_test_hook,
                                 .on_event = logf_event, .kill_take = appl_kill_take, .batt_monitor = batt,
#if APP_USB_CDC
                                 .usb_host = usbl_host,
#endif
                               };
        fc_init(&fc);
    }
    logf_set_clock(osKernelGetTickCount);

    static const osThreadAttr_t aI = { .name = "imu", .priority = osPriorityRealtime,
                                       .stack_size = 3072 };
    static const osThreadAttr_t aT = { .name = "tlm", .priority = osPriorityBelowNormal,
                                       .stack_size = 1024 };
    s_imuTask = must(osThreadNew(ImuTask, NULL, &aI));
    (void)must(osThreadNew(TelemetryTask, NULL, &aT));
    {
        app_task_cfg_t ac;
        memset(&ac, 0, sizeof ac);
        ac.hw_rev = APP_HW_REV;
        ac.n_motors = ml_now()->layout->n;
        ac.motor_outputs = MOTORS_N;
        ac.motors_built = MOTORS_ENABLE;
        ac.uid[0] = HAL_GetUIDw0(); ac.uid[1] = HAL_GetUIDw1(); ac.uid[2] = HAL_GetUIDw2();
        ac.get_init = get_init;
        ac.batt_monitor = batt;
        ac.board_sensors = (uint16_t)((batt && APP_BATT_CURRENT ? PV2_S_CURRENT : 0u) |
                                      (log_flash() ? PV2_S_FLASH_LOG : 0u));
        ac.log_pct = log_task_pct;
        ac.mem_health = mem_health;
#if defined(APP_MCUBOOT) && APP_MCUBOOT
        ac.boot_confirm = boot_slot_confirm;  /* ADR 0015: confirm a test-booted image */
#endif
        ac.restart = fault_restart_arg();
        if (app_task_start(&ac) != 0) fault_stop(RST_MEMORY);
    }
    ext_sens_start();
#if APP_RC_UART
    rc_task_start();                     /* the receiver on USART1 (J5): its own task */
#endif
    if (batt) {
        batt_task_cfg_t bc;
        memset(&bc, 0, sizeof bc);
        bc.batt.scale_v = saved->battery.scale_v;
        bc.batt.scale_i = saved->battery.scale_i;
        bc.batt.sens_v_per_a = APP_BATT_SENS_V_A;
        bc.batt.has_current = APP_BATT_CURRENT;
        bc.adc_read = batt_adc_read;
        batt_task_start(&bc);
    }
    {
#if APP_USB_CDC
        const uint8_t usb = (uint8_t)(usb_cdc_init() == 0);
#else
        const uint8_t usb = 0u;
#endif
        log_task_cfg_t lc;
        memset(&lc, 0, sizeof lc);
        lc.flash = log_flash();
        lc.hw_rev = APP_HW_REV;
        lc.fw[0] = APP_FW_MAJOR; lc.fw[1] = APP_FW_MINOR; lc.fw[2] = APP_FW_PATCH;
        lc.sensors = log_sensors;
#if APP_USB_CDC
        lc.usb_pump = usb ? usb_cdc_pump : NULL;
#endif
        (void)usb;
        log_task_start(&lc);
    }
}
