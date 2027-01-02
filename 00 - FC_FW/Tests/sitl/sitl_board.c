/**
 * @file  sitl_board.c
 * @brief Hardware of ../host/floop_board.c with the sensors of the simulated drone: the samples come from the motion, the motion
 *        from the motors. The flight loop waits, and while it waits the time goes on and the other tasks run.
 *
 * As on the NUCLEO: one IMU at 960 Hz. Simulated: IMU, compass, barometer, ToF, optical flow, battery, telemetry of the ESCs.
 * Not simulated: GNSS, radio receiver, flight log, USB, the second IMU, the Bluetooth bridge.
 */
#include "sitl.h"
#include "floop_board.h"
#include "app_link.h"
#include "app_task.h"
#include "batt_task.h"
#include "cfg_store.h"
#include "fc_shared.h"
#include "flow_tof.h"
#include "proto_v2.h"
#include "test_frame.h"
#include "tlm_ble.h"
#include <math.h>
#include <string.h>

#define STEP_US      250u            /* of the drone */
#define ODR_HZ       951.0           /* not the nominal 960: no sensor has it */
#define MAG_US       10000u
#define BARO_US      20000u
#define EXT_MS       10u
#define APP_MS       5u
#define STATUS_MS    100u
#define TRUTH_MS     20u
#define CUR_V_PER_A  0.0098f         /* board_pins.h of the flight board */
#define LENS_M       0.0113f         /* the ToF above the floor when the drone stands */
#define TOF_MAX_M    4.0f
#define ERPM_MAX     300000.0f       /* electrical, at full thrust: ASSUMED */
#define SENSORS      (PV2_S_IMU | PV2_S_BARO | PV2_S_MAG_FC)

static const float k_hard[3] = { -31.61f, -16.44f, 26.23f };      /* uT, offset of the compass, as in floop_board.c */
extern uint16_t    g_ext_sensors;                                 /* host_stubs.c */

/* ------------------------------------------------------------ noise, the same in every run */
static uint64_t s_rng = 88172645463325252ull;
static double uniform(void)
{
    s_rng ^= s_rng << 13; s_rng ^= s_rng >> 7; s_rng ^= s_rng << 17;
    return (double)(s_rng >> 11) / 9007199254740992.0;
}
double sitl_gauss(void)
{
    double s = -6.0;
    for (int i = 0; i < 12; ++i) s += uniform();
    return s;
}

/* ------------------------------------------------------------ IMU */
#define FIFO_CAP 512u
static uint8_t  s_fifo[FIFO_CAP][IMU_FIFO_WORD_BYTES];
static uint32_t s_fifo_n;
static uint8_t  s_on, s_line, s_flag;

static void put16(uint8_t *d, double v)
{
    const int16_t i = (int16_t)lround(fmin(32767.0, fmax(-32767.0, v)));
    memcpy(d, &i, 2u);
}
static uint8_t *word(uint8_t tag)
{
    static uint8_t drop[IMU_FIFO_WORD_BYTES];
    uint8_t *w = s_fifo_n < FIFO_CAP ? s_fifo[s_fifo_n++] : drop;
    w[0] = (uint8_t)(tag << 3);
    return w + 1;
}
static void imu_line(void)                           /* high with the FIFO at the watermark; the interrupt is its edge */
{
    const uint8_t level = (uint8_t)(s_fifo_n >= 4u);
    if (level && !s_line) { s_flag = 1u; board_irq(); }
    s_line = level;
}
static void imu_sample(void)
{
    if (!s_on) return;
    uint8_t *g = word(LSM6DSV16X_GY_NC_TAG);
    for (int i = 0; i < 3; ++i) put16(g + 2 * i, (g_world.p.w[i] + 0.004 * (i + 1) + 0.005 * sitl_gauss()) * 57.29578 / 0.140);
    uint8_t *a = word(LSM6DSV16X_XL_NC_TAG);
    for (int i = 0; i < 3; ++i) put16(a + 2 * i, (g_world.f_b[i] + 0.01 * sitl_gauss()) / 0.488e-3);
    imu_line();
}

/* ------------------------------------------------------------ compass and barometer: the last sample of each */
static imu_event_t s_slow[2];
static uint8_t     s_fresh[2];

static void compass_sample(void)
{
    static const float field[3] = { 24.0f, 0.0f, -39.0f };         /* uT, the one of central Italy */
    float m[3];
    if (!g_faults.compass) return;
    sw_to_body(field, m);
    for (int i = 0; i < 3; ++i)                                    /* body -> sensor: diag(-1, 1, 1), floop_board.c */
        s_slow[0].v[i] = (i ? 1.0f : -1.0f) * (m[i] + k_hard[i] + 0.3f * (float)sitl_gauss());
    s_slow[0].type = IMU_EV_MAG;
    s_fresh[0] = 1u;
}
static void baro_sample(void)
{
    s_slow[1] = (imu_event_t){ .type = IMU_EV_BARO,
        .v = { 100300.0f - 12.01f * g_world.p.p[2] + 1.0f * (float)sitl_gauss(), 27.0f, 0.0f } };
    s_fresh[1] = 1u;
}
size_t bd_events(imu_event_t *ev, size_t cap)
{
    size_t n = 0;
    for (unsigned k = 0; k < 2u && n < cap; ++k) { if (s_fresh[k]) ev[n++] = s_slow[k]; s_fresh[k] = 0u; }
    return n;
}

/* ------------------------------------------------------------ ToF and optical flow */
static ext_sample_t s_ext[32];
static uint32_t     s_ext_w, s_ext_r;
int ext_take(ext_sample_t *s)
{
    if (s_ext_r == s_ext_w) return 0;
    *s = s_ext[s_ext_r++ % 32u];
    return 1;
}
static ext_sample_t *ext_new(uint8_t kind, uint32_t ms)
{
    ext_sample_t *x = &s_ext[s_ext_w++ % 32u];
    *x = (ext_sample_t){ .kind = kind, .t_ms = ms };
    return x;
}
static float range_m(void)                           /* along the axis of the body; above TOF_MAX_M: nothing seen */
{
    const float c = cosf(sw_tilt_deg() * 0.01745329f);
    return c > 0.2f ? (g_world.p.p[2] + LENS_M) / c : 99.0f;
}
static void tof_sample(uint32_t ms)
{
    const float r = range_m() + 0.003f * (float)sitl_gauss();
    ext_sample_t *x = ext_new(EXT_TOF, ms);
    x->status = (uint8_t)(r > TOF_MAX_M ? 4u : 0u);
    x->tof_mm = (uint16_t)lroundf(fminf(fmaxf(r, 0.0f), 8.0f) * 1000.0f);
}
static void flow_sample(uint32_t ms)                 /* the inverse of ground_speed() in flow_tof.c; the rest of a count is kept */
{
    static float rest[2];
    const float dt = EXT_MS * 1e-3f, h = fmaxf(range_m(), 0.02f);
    float v[3];
    sw_to_body(g_world.p.v, v);
    const float rate[2] = { v[1] / h + g_world.p.w[0], v[0] / h - g_world.p.w[1] };
    int16_t n[2];
    for (int i = 0; i < 2; ++i) {
        rest[i] += rate[i] * dt / FTOF_RAD_PER_COUNT + 0.2f * (float)sitl_gauss();
        n[i] = (int16_t)lroundf(fminf(200.0f, fmaxf(-200.0f, rest[i])));
        rest[i] -= (float)n[i];
    }
    ext_sample_t *x = ext_new(EXT_FLOW, ms);
    x->status = 1u; x->squal = (uint8_t)(h < 6.0f ? 90u : 10u);
    x->dx = n[0]; x->dy = n[1]; x->dt_s = dt;
}
static void ext_step_sim(uint32_t ms)
{
    g_ext_sensors = (uint16_t)((g_faults.tof ? PV2_S_TOF : 0u) | (g_faults.flow ? PV2_S_FLOW : 0u));
    if (g_faults.flow) flow_sample(ms);
    if (g_faults.tof && ms % (2u * EXT_MS) == 0u) tof_sample(ms);
}

/* ------------------------------------------------------------ battery and ESCs */
static int adc_read(float *vbat, float *cur)
{
    *vbat = 4.0f * g_world.vcell / 11.0f;
    *cur = g_world.amps * CUR_V_PER_A;
    return 0;
}
static uint8_t esc_says(uint8_t motor, esc_tlm_t *t)
{
    if (motor < 1u || motor > SITL_MOTORS) return 0u;
    const plant_t *p = &g_world.p;
    memset(t, 0, sizeof *t);
    t->erpm = (uint32_t)(ERPM_MAX * sqrtf(fmaxf(p->T[motor - 1u], 0.0f) / p->tmax));
    if (g_faults.thrust[motor - 1u] <= 0.0f) t->erpm = 0u;
    t->temp_c = 40; t->volts = 4.0f * g_world.vcell; t->ms = bd_now_ms();
    return 1u;
}
void bd_fc_config(fc_config_t *c)
{
    c->sensors = SENSORS;
    c->batt_monitor = 1u;
    c->esc_tlm = esc_says;
}

/* ------------------------------------------------------------ motor outputs */
static float s_duty[SITL_MOTORS];
void bd_out_start(void) { memset(s_duty, 0, sizeof s_duty); }
void bd_out(unsigned output, uint32_t cmp) { s_duty[output] = (float)cmp / (float)BD_PWM_TOP; }

/* ------------------------------------------------------------ telemetry */
static uint8_t s_init[256];
static size_t  s_init_n;
static size_t get_init(uint8_t *dst, size_t cap)
{
    if (!s_init_n || s_init_n > cap) return 0u;
    memcpy(dst, s_init, s_init_n);
    return s_init_n;
}
void bd_frame(const uint8_t *f, uint16_t n)          /* STATE at 240 Hz, INIT */
{
    if (f[2] == TLM_TYPE_INIT && n <= sizeof s_init) { memcpy(s_init, f, n); s_init_n = n; }
    sitl_frame(f, n);
}
static void phone_drain(void)                        /* the frames that the AppTask sent over Bluetooth, one by one */
{
    uint8_t b[512];
    for (uint16_t n; (n = tlm_ble_peek(b, sizeof b)) > 0u; ) {
        uint16_t i = 0u;
        while (i + 6u <= n && i + 6u + b[i + 3u] <= n) {
            const uint16_t len = (uint16_t)(6u + b[i + 3u]);
            phone_frame(b + i, len);
            sitl_frame(b + i, len);
            i = (uint16_t)(i + len);
        }
        if (!i) return;
        tlm_ble_consume(i);
    }
}
static void send_status(void)
{
    uint8_t f[160];
    sitl_frame(f, board_status(f, sizeof f));
}
static void send_truth(uint32_t ms)
{
    sitl_truth_t t = { .t_ms = ms };
    uint8_t f[80];
    memcpy(t.p, g_world.p.p, sizeof t.p); memcpy(t.v, g_world.p.v, sizeof t.v); memcpy(t.q, g_world.p.q, sizeof t.q);
    sitl_frame(f, tlm_encode(SITL_FT_TRUTH, &t, sizeof t, f, sizeof f));
}

/* ------------------------------------------------------------ time and the other tasks */
static uint64_t s_us, s_next_step, s_next_mag, s_next_baro;
static double   s_next_imu;
static uint32_t s_ms;

static void tasks(void)
{
    while (s_ms < (uint32_t)(s_us / 1000u)) {
        ++s_ms;
        if (s_ms % EXT_MS == 0u) ext_step_sim(s_ms);
        if (s_ms % BATT_TASK_PERIOD_MS == 0u) batt_task_step(s_ms);
        phone_step(s_ms);
        if (s_ms % APP_MS == 0u) { app_step(s_ms); phone_drain(); }
        if (s_ms % STATUS_MS == 0u) send_status();
        if (s_ms % TRUTH_MS == 0u) send_truth(s_ms);
        sitl_every_ms(s_ms);
    }
}
static void advance(uint64_t end)
{
    while (s_next_step <= end) {
        s_us = s_next_step;
        sw_step(s_duty, STEP_US * 1e-6f);
        if ((double)s_us >= s_next_imu) { imu_sample(); s_next_imu += 1e6 / ODR_HZ; }
        if (s_us >= s_next_mag)  { compass_sample(); s_next_mag += MAG_US; }
        if (s_us >= s_next_baro) { baro_sample(); s_next_baro += BARO_US; }
        s_next_step += STEP_US;
    }
    s_us = end;
}
uint32_t sitl_ms(void) { return s_ms; }
uint32_t bd_now_ms(void) { return (uint32_t)(s_us / 1000u); }
uint32_t bd_cycles(void) { return (uint32_t)(s_us * (BD_CPU_HZ / 1000000u)); }

uint8_t bd_wait_irq(uint32_t ms)
{
    const uint64_t end = s_us + ms * 1000ull;
    tasks();
    while (!s_flag && s_us < end) { advance(s_next_step < end ? s_next_step : end); tasks(); }
    const uint8_t got = s_flag;
    s_flag = 0u;
    return got;
}
void bd_delay(uint32_t ms) { advance(s_us + ms * 1000ull); tasks(); }

/* ------------------------------------------------------------ the bus of the IMU: link option --wrap */
void bd_bus(sensor_bus_t *b) { memset(b, 0, sizeof *b); b->delay_ms = bd_delay; }
int  bd_bus_recover(void) { return 0; }
void bd_watchdog(uint32_t key) { (void)key; }
void bd_led(void) { }
int32_t bd_fifo_read(uint8_t *raw, uint16_t len, uint32_t timeout_ms)
{
    (void)timeout_ms;
    const uint32_t n = len / IMU_FIFO_WORD_BYTES;
    memcpy(raw, s_fifo, n * IMU_FIFO_WORD_BYTES);
    s_fifo_n -= n;
    memmove(s_fifo, s_fifo + n, s_fifo_n * sizeof s_fifo[0]);
    imu_line();
    return 0;
}
int32_t __wrap_imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *c);
int32_t __wrap_imu_init(imu_t *imu, const sensor_bus_t *bus, const imu_config_t *c)
{
    (void)c;
    memset(imu, 0, sizeof *imu);
    imu->bus = *bus;
    imu->ctx.mdelay = bus->delay_ms;
    imu->odr_nom_hz = imu->odr_hz = 960.0f; imu->g_per_lsb = 0.488e-3f;
    s_on = 1u; s_fifo_n = 0u; s_line = 0u;
    return IMU_OK;
}
int32_t __wrap_imu_fifo_level(imu_t *imu, uint16_t *w);
int32_t __wrap_imu_fifo_level(imu_t *imu, uint16_t *w) { (void)imu; *w = (uint16_t)s_fifo_n; return IMU_OK; }
int32_t __wrap_imu_temperature(imu_t *imu, float *degc);
int32_t __wrap_imu_temperature(imu_t *imu, float *degc) { (void)imu; *degc = 41.5f; return IMU_OK; }

/* ------------------------------------------------------------ start */
/* a drone that was configured and calibrated on the bench: the frame is the Mech B1, every calibration is done */
static void saved_configuration(void)
{
    static cfg_image_t img;
    static float v[PARAM_COUNT];
    memset(&img, 0, sizeof img);
    params_defaults();
    test_frame_b1();
    for (unsigned i = 0; i < PARAM_COUNT; ++i) v[i] = PARAM(i);
    cfg_params_put(&img, v);
    memcpy(img.name, "ACwing SIM", 10u);
    cal_set_defaults(&img.cal, k_hard);
    img.cal.done_mask = 0xFFu;
    img.cal.compass_done = CAL_COMPASS_FC;
    (void)cfg_save(&img);
}

void sitl_run(void)
{
    sw_init();
    saved_configuration();
    board_start();
    const batt_task_cfg_t batt = { .batt = { .scale_v = 110.0f, .scale_i = 1.0f, .sens_v_per_a = CUR_V_PER_A, .has_current = 1u },
                                   .adc_read = adc_read };
    batt_task_init(&batt);
    const app_task_cfg_t app = { .hw_rev = 'S', .n_motors = SITL_MOTORS, .motor_outputs = SITL_MOTORS, .motors_built = 1u,
                                 .uid = { 'S', 'I', 'M' }, .get_init = get_init, .batt_monitor = 1u,
                                 .board_sensors = PV2_S_CURRENT, .esc_tlm = esc_says };
    app_init(&app);
    phone_init();
    board_loop();
}
