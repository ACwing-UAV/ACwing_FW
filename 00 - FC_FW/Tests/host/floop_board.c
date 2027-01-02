/**
 * @file  floop_board.c
 * @brief A simulated board around the flight loop: start-up, bindings of flight_loop.h, motor outputs as PWM compare values.
 *
 * It does what app/main.c, app/imu_app.c and the motor outputs of 04 - FC_H7_FW do on the real one, with one IMU. Built with the firmware modules by the flight loop test and by perf_fw.py.
 */
#include "floop_board.h"
#include "app_config.h"
#include "app_link.h"
#include "app_task.h"
#include "est_config.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "flight_loop.h"
#include "imu_lsm6dsv16x.h"
#include "log_feed.h"
#include "motor_select.h"
#include "motors.h"
#include "proto_v2.h"
#include "tlm_ble.h"
#include "tlm_build.h"
#include <string.h>

#define WATERMARK   4u          /* FIFO words: 2 gyro + 2 acc -> interrupt at 960 Hz */
#define SERVICE_MS  4u
_Static_assert(BD_OUTPUTS == MOTORS_N, "one output per motor");

static volatile uint32_t s_irq_cyc, s_irq_count;
static uint32_t s_recover_err;
static int8_t   s_imu_init = 1;       /* 1 = in progress, 0 = ok, < 0 error */
static uint8_t  s_armed;
static imu_t    s_imu;

static const imu_config_t s_imu_cfg = {
    .odr = APP_IMU_ODR, .watermark_words = WATERMARK, .gy_lpf1_bw = APP_GY_LPF1_BW,
    .xl_lpf2_enable = APP_XL_LPF2_ENABLE, .xl_lpf2_bw = APP_XL_LPF2_BW
};

void board_irq(void)
{
    s_irq_cyc = bd_cycles();
    s_irq_count++;
}

/* ---- motor outputs (motors.h) ---- */
void motors_init(void) { s_armed = 0; bd_out_start(); }
void motors_arm(uint8_t armed)
{
    s_armed = armed ? 1u : 0u;
    if (!s_armed) { const float z[MOTORS_N] = { 0 }; motors_set(z); }
}
void motors_set(const float duty[MOTORS_N])
{
    for (unsigned i = 0; i < MOTORS_N; ++i) {
        float d = s_armed ? duty[i] : 0.0f;
        if (!(d > 0.0f)) d = 0.0f;                 /* also when it is not a number */
        if (d > 1.0f) d = 1.0f;
        bd_out(i, (uint32_t)(d * (float)BD_PWM_TOP + 0.5f));
    }
}
void motors_test(uint8_t motor, float duty) { (void)motor; (void)duty; }
uint8_t motors_tone(uint8_t motor, uint8_t tone) { (void)motor; (void)tone; return 0u; }
void motors_cut(void) { }

/* ---- flight loop ---- */
static uint8_t s_frame[TLM_FRAME_MAX];
static void on_state(const est_t *e)
{
    const size_t n = tlm_build_state(e, s_frame, sizeof s_frame);
    if (n) bd_frame(s_frame, (uint16_t)n);
}
static void on_init(const est_t *e)
{
    const size_t n = tlm_build_init(e, (float)APP_STEP_HZ / (float)APP_STEPS_PER_ACC, s_frame, sizeof s_frame);
    if (n) bd_frame(s_frame, (uint16_t)n);
}
static void feed(void) { if (!fc_app_stuck(bd_now_ms())) bd_watchdog(0xAAAAu); }
static uint8_t wait_samples(uint32_t timeout_ms, uint32_t *edge_cyc)
{
    const uint8_t got = bd_wait_irq(timeout_ms);
    *edge_cyc = s_irq_cyc;
    return got;
}
static int32_t fifo_read(uint8_t *raw, uint16_t len) { return bd_fifo_read(raw, len, 12); }

/* the watchdog stays fed while imu_init waits, unless the watch of the IMU has decided to let it expire */
static void delay_feed(uint32_t ms)
{
    floop_wdg_feed();
    bd_delay(ms);
    floop_wdg_feed();
}
static int32_t imu_restart(void)
{
    sensor_bus_t bus;
    bd_bus(&bus);
    const bus_delay_fn plain = bus.delay_ms;
    s_imu_init = 1;
    if (bd_bus_recover() != 0) s_recover_err++;
    bus.delay_ms = delay_feed;
    const int32_t st = imu_init(&s_imu, &bus, &s_imu_cfg);
    s_imu.bus.delay_ms = plain;
    s_imu.ctx.mdelay = plain;
    s_imu_init = (int8_t)st;
    return st;
}
static void imu_first_init(void)                    /* tried until it answers; without it the core refuses to arm */
{
    sensor_bus_t bus;
    bd_bus(&bus);
    for (;;) {
        const int32_t st = imu_init(&s_imu, &bus, &s_imu_cfg);
        s_imu_init = (int8_t)st;
        if (st == IMU_OK) return;
        bd_led();
        fc_service(bd_now_ms(), 0u, NULL);
        bd_delay(200);
    }
}

void board_loop(void)
{
    static const floop_board_t board = {
        .now_ms = bd_now_ms, .cycles = bd_cycles, .idle_cycles = bd_cycles, .wait_samples = wait_samples, .fifo_read = fifo_read,
        .imu_restart = imu_restart, .wdg_feed = feed, .on_state = on_state, .on_init = on_init,
        .more_events = bd_events
    };
    static const float M[9] = { -1.0f, 0.0f, 0.0f,   0.0f, 1.0f, 0.0f,   0.0f, 0.0f, 1.0f };     /* compass of the simulated board */
    est_config_t ec;
    imu_first_init();
    app_est_config(&ec);
    memcpy(ec.mag_map, M, sizeof M);
    ec.mag_latency_s = BD_MAG_AGE_S;
    ec.mag_latency_std_s = BD_MAG_AGE_STD_S;
    const floop_cfg_t cfg = { .imu = &s_imu, .est = &ec, .step_hz = APP_STEP_HZ, .watermark_words = WATERMARK,
                              .cycles_hz = BD_CPU_HZ, .service_ms = SERVICE_MS };
    floop_init(&board, &cfg);
    bd_watchdog(0xCCCCu);
    bd_watchdog(0x5555u);
    bd_watchdog(0xAAAAu);
    floop_start();
    for (;;) floop_step();
}

static void motor_test(uint8_t m, float duty) { motors_test(ml_output(ml_now(), m), duty); }

__attribute__((weak)) void bd_fc_config(fc_config_t *c) { (void)c; }

void board_start(void)
{
    static const float H[3] = { -31.61f, -16.44f, 26.23f };             /* uT, its offset */
    motors_init();
    (void)app_task_boot(H);
    fc_config_t fc = { .sensors = 0u, .n_motors = ml_boot(MOTORS_N)->layout->n, .motors_built = 1,
                             .motors_arm = motors_arm, .motor_test = motor_test, .on_event = logf_event, .kill_take = appl_kill_take };
    bd_fc_config(&fc);
    fc_init(&fc);
    logf_set_clock(bd_now_ms);
}

size_t board_status(uint8_t *frame, size_t cap)
{
    const volatile floop_diag_t *d = floop_diag();
    const est_t *e = floop_est();
    tlm_status_t st;
    memset(&st, 0, sizeof st);
    st.uptime_ms = bd_now_ms();
    st.irq_count = s_irq_count;
    st.bus_err = d->bus_err + s_recover_err;
    st.fifo_ovr = d->fifo_ovr;
    st.proc_cyc_max = d->proc_cyc_max;
    st.n_gyro = d->n_gyro;  st.n_acc = d->n_acc;  st.n_mag = d->n_mag;
    st.words_max = (uint16_t)d->words_max;
    st.calib_count = (uint16_t)e->cal.n;
    st.imu_init = s_imu_init;
    st.running = e->running;
    st.ble_drop = tlm_ble_dropped();
    st.ble_mtu = tlm_ble_mtu();
    st.ble_state = (uint8_t)tlm_ble_state();
    st.ble_err = tlm_ble_error();
    return tlm_encode(TLM_TYPE_STATUS, &st, sizeof st, frame, cap);
}
