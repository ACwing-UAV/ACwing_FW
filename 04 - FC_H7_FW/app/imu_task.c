/**
 * @file  imu_task.c
 * @brief RTOS side of the flight loop (see imu_task.h).
 */
#include "imu_task.h"
#include "bridge_app.h"
#include "console.h"
#include "drone_tlm.h"
#include "fault.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flight_loop.h"
#include "imu_int.h"
#include "log_feed.h"
#if MOTORS_ENABLE
#include "esc_uart.h"
#include "motor_out.h"
#include "motor_select.h"
#include "with_motors.h"
#else
#include "no_arm.h"
#endif
#include "pins.h"
#include "raw_log.h"
#include "sens_app.h"
#include "proto_v2.h"
#include "spi_imu.h"
#include "spi_imu2.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h7xx.h"
#include <math.h>

#define FLAG_EDGE 1u
#define FLAG_SPI  2u
#define FLAG_EDGE2 4u
#define RETRY_MS  200u
#define SENS_WAIT_MS 500u                    /* first attempt with barometer and compass: about 20 ms */
#define RAD2DEG   57.29578f

_Static_assert(SPI_IMU_MAX == IMU_SPI_MAX, "the longest burst fits the DMA buffers");

volatile imu_info_t g_imu = { .link = IMU_LINK_STARTING };
static osThreadId_t s_task;
static void (*s_alive)(void);

/* ------------------------------------------------------------ interrupts and waits */
static void edge_isr(void) { (void)osThreadFlagsSet(s_task, FLAG_EDGE); }
static volatile uint8_t s_on_spare;           /* the loop waits for the second IMU: until then its interrupts are only counted */
static void edge2_isr(void) { if (s_on_spare) (void)osThreadFlagsSet(s_task, FLAG_EDGE2); }
static void spi_isr(void)  { (void)osThreadFlagsSet(s_task, FLAG_SPI); }
static void spi_start(void) { (void)osThreadFlagsClear(FLAG_SPI); }

static uint8_t wait_flag(uint32_t flag, uint32_t ms)
{
    return (uint8_t)((osThreadFlagsWait(flag, osFlagsWaitAny, ms) & osFlagsError) == 0u);
}

static uint8_t spi_wait(uint32_t ms) { return wait_flag(FLAG_SPI, ms); }

static uint8_t wait_samples(uint32_t ms, uint32_t *edge_cyc)
{
    const uint8_t came = wait_flag(FLAG_EDGE, ms);
    *edge_cyc = imu_int_cycles();
    return came;
}

static uint8_t wait_samples2(uint32_t ms, uint32_t *edge_cyc)
{
    s_on_spare = 1u;
    const uint8_t came = wait_flag(FLAG_EDGE2, ms);
    *edge_cyc = imu_int2_cycles();
    return came;
}

static void bus_reset(void)
{
    static const spi_imu_wait_t w = { spi_start, spi_isr, spi_wait };
    spi_imu_reset(&w);
}

static void     delay_ms(uint32_t ms) { (void)osDelay(ms); }
static uint32_t cycles(void)           { return DWT->CYCCNT; }
static uint32_t idle_cycles(void)      { return ulTaskGetIdleRunTimeCounter(); }

#if MOTORS_ENABLE
#define core_init with_motors_init
static void check_disarmed(void) { }
static void motors_step(void) { mout_step(osKernelGetTickCount()); }
#else
#define core_init no_arm_init
static void check_disarmed(void)
{
    if (!no_arm_ok() || !pins_motors_off()) fault_stop(FAULT_ARMED);
}
static void motors_step(void) { }
#endif

/* Before the flight loop: alive before and after every delay. The flight core answers the phone also without an IMU; there
 * is no attitude, so it refuses to arm. */
static void wait_alive(uint32_t ms)
{
    do {
        const uint32_t part = ms > 20u ? 20u : ms;
        const uint32_t now = osKernelGetTickCount();
        s_alive();
        if (!g_imu.in_loop) {
            check_disarmed();
            fc_service(now, 0u, NULL);
            check_disarmed();
            drone_tlm_step(now, 1, imu_int_count());
        }
        motors_step();                        /* the ESCs want their stops during a restart of the IMU too */
        delay_ms(part);
        ms -= part;
    } while (ms);
    s_alive();
}

/* ------------------------------------------------------------ start */
static void first_start(void)
{
    for (;;) {
        g_imu.attempts++;
        g_imu.link = (uint8_t)imu_app_start();
        g_imu.id = imu_app_id();
        if (g_imu.link == IMU_LINK_OK) return;
        wait_alive(RETRY_MS);
    }
}

/* On the flight board the estimator waits for the compass: no attitude and no arming without it. The bench board goes on
 * without one, when there is none at the start */
static uint8_t without_compass(void)
{
    sens_info_t i;
    for (uint32_t t = 0; t < SENS_WAIT_MS && !sens_tried(); t += 10u) wait_alive(10u);
    sens_info(SENS_MAG, &i);
    return (uint8_t)(!BOARD_COMPASS_NEEDED && !i.ok);
}

static size_t more_events(imu_event_t *ev, size_t cap) { return sens_take(osKernelGetTickCount(), ev, cap); }

static void on_event(const fc_event_t *e)
{
    if (e->code == PV2_E_IMU_LOST) g_imu.lost++;
    if (e->code == PV2_E_IMU_RECOVERED) g_imu.back++;
    logf_event(e);
}

static void imu_task(void *arg)
{
    (void)arg;
    static const float imu_map[9] = BOARD_IMU_MAP, mag_map[9] = BOARD_MAG_MAP, imu2_map[9] = BOARD_IMU2_MAP;
    const imu_app_board_t b = {
        .xfer = spi_imu_xfer, .bus_reset = bus_reset, .delay_ms = wait_alive, .now_ms = osKernelGetTickCount,
        .cycles = cycles, .idle_cycles = idle_cycles, .wait_samples = wait_samples, .wdg_feed = s_alive, .cycles_hz = SystemCoreClock,
        .on_state = drone_tlm_state, .on_init = drone_tlm_init_frame,
        .more_events = more_events, .raw = raw_log_put, .imu_map = imu_map, .mag_map = mag_map,
        .xfer2 = spi_imu2_xfer, .bus_reset2 = spi_imu2_reset, .wait_samples2 = wait_samples2, .imu2_map = imu2_map
    };
    s_task = osThreadGetId();
    core_init(ba_kill_take, on_event);
    imu_int_init(edge_isr);
    imu_int2_init(edge2_isr);
    imu_app_init(&b);
    first_start();
    (void)imu_app_start_spare();
    imu_app_loop_init(without_compass());
    g_imu.in_loop = 1u;
    floop_start();
    for (;;) {
        floop_step();
        motors_step();
        check_disarmed();
        drone_tlm_step(osKernelGetTickCount(), 0, imu_int_count());
    }
}

void imu_task_start(osThreadId_t *id, void (*alive)(void))
{
    const osThreadAttr_t a = { .name = "imu", .stack_size = IMU_TASK_STACK, .priority = osPriorityRealtime };
    s_alive = alive;
    *id = osThreadNew(imu_task, NULL, &a);
    if (!*id) fault_stop(FAULT_HEAP);
}

/* ------------------------------------------------------------ console */
static void report_attitude(const float q[4])
{
    const float s = 2.0f * (q[0] * q[2] - q[3] * q[1]);
    console_kd("roll", RAD2DEG * atan2f(2.0f * (q[0] * q[1] + q[2] * q[3]), 1.0f - 2.0f * (q[1] * q[1] + q[2] * q[2])));
    console_kd("pitch", RAD2DEG * asinf(fmaxf(-1.0f, fminf(1.0f, s))));
    console_kd("yaw", RAD2DEG * atan2f(2.0f * (q[0] * q[3] + q[1] * q[2]), 1.0f - 2.0f * (q[2] * q[2] + q[3] * q[3])));
}

/* the difference between the two IMUs, worst axis */
static float largest(const float v[3]) { return fmaxf(fabsf(v[0]), fmaxf(fabsf(v[1]), fabsf(v[2]))); }

static void report_missing(void)
{
    static const char *const why[] = { "ok", "NOT FOUND", "ERROR", "NO SAMPLES", "starting" };
    console_str("imu ");
    console_str(why[g_imu.link < 5u ? g_imu.link : 2u]);
    console_kx("id", g_imu.id);
    console_kv("attempts", g_imu.attempts);
}

/* irq2 stands still if INT1 of the second IMU is not wired: it would be needed only when the first one stops */
static void report_spare(void)
{
    static uint32_t gyro_last, irq_last;
    const volatile floop_diag_t *d = floop_diag();
    const isp_t *s = floop_spare();
    const uint32_t gyro = d->n_spare, irq = imu_int2_count();
    console_str("\r\nimu2 ");
    console_str(s->flying ? "IN USE" : s->used ? "USED" : !s->up ? "NOT FOUND" : s->differ ? "DISAGREES" : "ok");
    console_kv("gyro", gyro - gyro_last);
    console_kv("irq", irq - irq_last);
    console_kv("bus_err", d->spare_err);
    console_kd("gyro_dps", RAD2DEG * largest(s->add[0]));
    console_kd("acc_mg", 1000.0f * largest(s->add[1]));
    gyro_last = gyro;
    irq_last = irq;
}

static void report_loop(void)
{
    static uint32_t gyro_last, irq_last;
    const volatile floop_diag_t *d = floop_diag();
    const uint32_t gyro = d->n_gyro, irq = imu_int_count();
    static fsh_est_t e;                          /* a race keeps the previous one */
    fsh_est_read(&e);
    console_str(!e.imu_ok ? "imu LOST" : e.running ? "imu ok" : "imu ok, keep still");
    console_kv("gyro", gyro - gyro_last);
    console_kv("irq", irq - irq_last);
    console_kd("odr", d->odr_hz);
    console_kd("jitter_us", e.jitter_us);
    console_kd("loop_hz", e.loop_hz);
    console_kd("cpu", e.cpu_pct);
    console_kv("max_us", d->proc_cyc_max / (SystemCoreClock / 1000000u));
    console_kv("bus_err", d->bus_err);
    console_kv("ovr", d->fifo_ovr);
    console_kv("lost", g_imu.lost);
    console_kv("back", g_imu.back);
    if (e.running && e.imu_ok) report_attitude(e.q);
    gyro_last = gyro;
    irq_last = irq;
    report_spare();
}

#if MOTORS_ENABLE
/* one line: the wires, then speed, temperature and voltage of every motor that answers */
static void report_escs(const mout_info_t *i)
{
    console_str("\r\nesc");
    console_kv("answers", i->tlm_good);
    console_kv("missed", i->tlm_missed);
    console_kv("bad", i->tlm_bad);
    console_kv("line", g_esc_uart_errors);
    for (uint8_t m = 1u; m <= ml_now()->layout->n; ++m) {
        esc_tlm_t t;
        if (!with_motors_tlm(m, &t)) continue;
        console_str(" |");
        console_kv("m", m);
        console_kv("erpm", t.erpm);
        console_kd("c", t.temp_c);
        console_kd("v", t.volts);
    }
}
#endif

static void report_motors(void)
{
#if MOTORS_ENABLE
    mout_info_t i;
    mout_info(&i);
    console_str("\r\n");
    console_str(!i.up ? "motors OFF" : i.armed ? "motors ARMED" : i.ready ? "motors ready" : "motors wait");
    console_kv("frames", i.frames);
    console_kv("stuck", i.stuck);
    console_kv("gaps", i.gaps);
    console_kv("refused", i.refused);
    report_escs(&i);
#endif
}

void imu_report(void)
{
    if (g_imu.in_loop) report_loop();
    else               report_missing();
    report_motors();
    console_str("\r\n");
}
