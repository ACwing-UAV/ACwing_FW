/**
 * @file  test_motors.c
 * @brief The image with the motors on, but for the registers: simulated IMU -> flight loop, flight core, control -> app/motor_out.c
 *        -> DShot words, read by eight ESCs that behave as AM32: ready after 1 s of stops, off after 0.5 s of silence.
 */
#include "imu_app.h"
#include "imu_model.h"
#include "test_frame.h"
#include "app_link.h"
#include "calib_mgr.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "motor_out.h"
#include "motor_select.h"
#include "params.h"
#include "proto_v2.h"
#include "usb_link.h"
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint16_t ext_sensors(void) { return 0u; }
int      ext_take(ext_sample_t *s) { (void)s; return 0; }

/* ================================================================ wires and ESCs */
typedef struct { uint8_t armed; int value; double zero_us, last_us; uint32_t frames; } esc_t;
static esc_t     E[8];
static dso_mem_t s_mem;
static double    s_busy_us, s_kill_us, s_off_us;      /* wire busy until; KILL latched; first stop on all the wires after it */
static uint8_t   s_kill, s_bridge, s_dead;
static uint32_t  s_overlap, s_damaged;

static int value_of(const uint32_t *w, unsigned ch)
{
    unsigned f = 0u;
    for (unsigned b = 0; b < 16u; ++b) f = (f << 1) | (w[b * 4u + ch] > 333u ? 1u : 0u);
    return ((f ^ (f >> 4) ^ (f >> 8) ^ (f >> 12)) & 0xFu) ? -1 : (int)(f >> 5);
}
static void esc_time(esc_t *e)
{
    if (g_m.us - e->last_us > 500000.0) { e->armed = 0u; e->value = 0; e->zero_us = g_m.us; }
}
static void esc_hear(esc_t *e, int v)
{
    esc_time(e);
    e->last_us = g_m.us;
    e->frames++;
    if (v < 0) { s_damaged++; return; }
    if (v) e->zero_us = g_m.us;
    if (!e->armed) { e->armed = (uint8_t)(g_m.us - e->zero_us > 1e6); return; }
    e->value = v >= 48 ? v : 0;
}
static unsigned turning(void) { unsigned n = 0; for (unsigned i = 0; i < 8u; ++i) { esc_time(&E[i]); n += E[i].value != 0; } return n; }

static uint8_t port_ready(void) { if (!s_dead && g_m.us >= s_busy_us) return 1u; imu_model_run(5.0); return 0u; }
static void port_start(const uint32_t *a, const uint32_t *b)
{
    if (g_m.us < s_busy_us) s_overlap++;
    s_busy_us = g_m.us + 110.0;
    for (unsigned i = 0; i < 4u; ++i) { esc_hear(&E[i], value_of(a, i)); esc_hear(&E[4u + i], value_of(b, i)); }
    if (s_kill_us > 0.0 && s_off_us == 0.0 && !turning()) s_off_us = g_m.us;
}
static uint32_t s_aborts, s_cuts;
static void port_abort(void) { s_aborts++; s_busy_us = g_m.us + 110.0; }
static void port_cut(void) { s_cuts++; }
static uint8_t kill_pending(void) { return s_kill; }
static uint8_t kill_take(void) { const uint8_t k = s_kill; s_kill = 0u; return k; }
static uint8_t bridge_ok(void) { return s_bridge; }

/* ================================================================ board, as with_motors.c and imu_task.c */
static uint32_t s_seen, s_beat_ms;
static uint8_t  s_phone;
static uint32_t now_ms(void) { return (uint32_t)(g_m.us / 1000.0); }
static uint32_t cycles(void) { return (uint32_t)(uint64_t)(g_m.us * 400.0); }
static uint32_t idle_cycles(void) { return (uint32_t)(uint64_t)(g_m.us * 300.0); }
static void feed(void) { }
static void bus_reset(void) { }
static void delay_ms(uint32_t ms)
{
    while (ms) { const uint32_t p = ms > 20u ? 20u : ms; mout_step(now_ms()); imu_model_run(p * 1000.0); ms -= p; }
}
static uint8_t wait_samples(uint32_t ms, uint32_t *edge)
{
    const double end = g_m.us + ms * 1000.0;
    while (g_m.edges == s_seen && g_m.us < end) imu_model_run(5.0);
    const uint8_t came = (uint8_t)(g_m.edges != s_seen);
    s_seen = g_m.edges;
    *edge = (uint32_t)(uint64_t)(g_m.edge_us * 400.0);
    return came;
}
static void test_hook(uint8_t m, float duty) { motors_test(ml_output(ml_now(), m), duty); }

static void set_up(uint8_t hw_ok, float layout)
{
    static const float along[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    static const imu_app_board_t b = { imu_model_xfer, bus_reset, delay_ms, now_ms, cycles, idle_cycles, wait_samples, feed, 400000000u, NULL, NULL, NULL, along, along };
    static const mout_port_t port = { port_ready, port_start, port_abort, port_cut, cycles, 400u, kill_pending, bridge_ok };
    static const float none[3];
    cal_set_t c;
    uint8_t why;
    memset(&g_m, 0, sizeof g_m);
    memset(E, 0, sizeof E);
    s_busy_us = s_kill_us = s_off_us = 0.0;
    s_kill = s_dead = 0u; s_bridge = s_phone = 1u;
    s_overlap = s_damaged = s_aborts = s_cuts = s_seen = s_beat_ms = 0u;
    g_fc_dbg_in_air = 0u;
    g_m.odr_hz = IMU_ODR * 0.985;
    g_m.acc_g[2] = 1.0f;
    imu_model_power_on();
    imu_model_run(50000.0);
    params_defaults();
    test_frame(FRAME_BENCH);
    CHECK(params_set(g_param_def[P_FLIGHT_AREA].id, 2.0f, &why) == PV2_ACK_OK, "outdoor");
    CHECK(params_set(g_param_def[P_MOTOR_LAYOUT].id, layout, &why) == PV2_ACK_OK, "layout");
    (void)ml_boot(8u);
    fsh_reset();
    cal_set_defaults(&c, none);
    (void)fsh_apply_post(PV2_CAL_GYRO, &c);
    (void)fsh_apply_post(PV2_CAL_ACCEL, &c);
    mout_init(&port, &s_mem, hw_ok, 200000000u);
    const fc_config_t fc = { .n_motors = ml_now()->layout->n, .motors_built = 1u, .motors_arm = motors_arm, .motor_test = test_hook,
                             .board_refusal = mout_refusal, .kill_take = kill_take, .usb_host = usbl_host };
    usbl_reset();
    fc_init(&fc);
    fc_set_ground_info(1u, 0u, 0u);
    imu_app_init(&b);
    CHECK(imu_app_start() == IMU_LINK_OK, "start");
    imu_app_loop_init(1u);
    floop_start();
}

static void run(double s)
{
    const double end = g_m.us + s * 1e6;
    fc_event_t e;
    while (g_m.us < end) {
        if (s_phone && now_ms() - s_beat_ms >= 50u) {
            const uint8_t beat[2] = { PV2_OP_HEARTBEAT, 0u };
            s_beat_ms = now_ms();
            appl_on_cmd_write(beat, sizeof beat, s_beat_ms);
        }
        floop_step();
        mout_step(now_ms());
        while (fc_take_event(&e)) { }
    }
}

static fc_res_t cmd(uint8_t op, const void *p, uint8_t n)
{
    fc_cmd_t c;
    fc_res_t r;
    memset(&c, 0, sizeof c); memset(&r, 0xEE, sizeof r);
    c.op = op; c.len = n;
    memcpy(c.p, p, n);
    (void)fc_post(&c);
    run(0.012);
    while (fc_take_result(&r)) { }
    return r;
}
static const uint8_t MAGIC[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
static fc_res_t arm(void) { return cmd(PV2_OP_ARM, MAGIC, 2u); }
static fc_res_t test(uint8_t m, uint8_t pct, uint16_t ms)
{
    const uint8_t p[5] = { m, pct, (uint8_t)ms, (uint8_t)(ms >> 8), PV2_PROPS_OFF_MAGIC };
    return cmd(PV2_OP_MOTOR_TEST, p, 5u);
}
static uint8_t core_armed(void) { fc_state_t s; fc_snapshot(&s); return s.armed; }
static mout_info_t info(void) { mout_info_t i; mout_info(&i); return i; }
static void check_wires(void)
{
    CHECK(!s_overlap && !s_damaged, "%u frames over another, %u damaged", (unsigned)s_overlap, (unsigned)s_damaged);
    CHECK(info().refused == 0u, "the core armed and the outputs did not");
}

/* ================================================================ tests */
static void test_arm(void)
{
    set_up(1u, 0.0f);
    run(2.5);
    fc_res_t r = arm();
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_CHECKS_FAILING && !core_armed(), "ARM before the ESCs are ready: %u/%u", r.result, r.reason);
    r = test(1u, 10u, 500u);
    CHECK(r.reason == PV2_R_CHECKS_FAILING, "motor test too: %u/%u", r.result, r.reason);
    run(3.0);
    CHECK(info().ready && turning() == 0u && E[0].armed && E[7].armed, "ready after 4 s of stops");
    s_bridge = 0u;
    r = arm();
    CHECK(r.reason == PV2_R_NO_BRIDGE, "no bridge: %u/%u", r.result, r.reason);
    s_bridge = 1u;
    usbl_set_configured(1u);
    r = arm();
    CHECK(r.reason == PV2_R_USB_CONNECTED && !core_armed(), "with a PC on the cable: %u/%u", r.result, r.reason);
    r = test(1u, 10u, 500u);
    CHECK(r.reason == PV2_R_USB_CONNECTED && turning() == 0u, "motor test too: %u/%u", r.result, r.reason);
    usbl_set_configured(0u);
    r = arm();
    CHECK(r.result == PV2_ACK_OK && core_armed() && info().armed, "ARM: %u/%u", r.result, r.reason);
    run(0.1);
    CHECK(turning() == 4u && E[0].value && E[3].value && !E[4].value && !E[7].value, "quad: %u motors turn, outputs 5-8 at stop", turning());
    const uint32_t f = E[0].frames;
    const double t = g_m.us;
    run(1.0);
    const double hz = (E[0].frames - f) / ((g_m.us - t) * 1e-6);
    CHECK(hz > 400.0 && hz < 1000.0 && E[7].frames == E[0].frames, "%.0f frames per second", hz);
    r = cmd(PV2_OP_DISARM, MAGIC, 0u);
    CHECK(r.result == PV2_ACK_OK && turning() == 0u && !info().armed, "DISARM");
    r = arm();
    CHECK(r.reason == PV2_R_CHECKS_FAILING && !core_armed(), "again after 1.5 s only: %u/%u", r.result, r.reason);
    run(1.6);
    CHECK(arm().result == PV2_ACK_OK, "ARM again");
    check_wires();
}

/* the KILL comes in an interrupt, at any moment of the turn */
static void test_kill(void)
{
    double worst = 0.0;
    set_up(1u, 0.0f);
    run(5.5);
    for (unsigned k = 0; k < 40u; ++k) {
        CHECK(arm().result == PV2_ACK_OK, "ARM %u", k);
        run(0.05 + 0.00013 * k);
        CHECK(turning() == 4u, "turning");
        imu_model_run(53.0 * k);                             /* the task is late by as much */
        s_kill = 1u; s_kill_us = g_m.us; s_off_us = 0.0;
        run(0.03);
        CHECK(s_off_us > 0.0 && turning() == 0u && !core_armed(), "KILL %u", k);
        if (s_off_us - s_kill_us > worst) worst = s_off_us - s_kill_us;
        s_kill_us = 0.0;
        (void)cmd(PV2_OP_KILL, "KILL", 4u);
        run(1.7);
    }
    /* between the flight core and the frame of the same turn: this very frame is a stop */
    CHECK(arm().result == PV2_ACK_OK, "ARM");
    run(0.1);
    floop_step();
    s_kill = 1u;
    mout_step(now_ms());
    CHECK(turning() == 0u, "the frame of the turn does not wait for the flight core");
    run(0.05);
    CHECK(turning() == 0u && !core_armed(), "then the flight core disarms too");
    CHECK(worst < 6000.0, "KILL to the stop frame: %.0f us", worst);
    printf("KILL to the stop frame: %.1f ms at most\n", worst / 1000.0);
    check_wires();
}

static void test_motor_test(void)
{
    set_up(1u, 0.0f);
    run(5.5);
    for (uint8_t m = 1u; m <= 4u; ++m) {                     /* one after the other, without a wait */
        const fc_res_t r = test(m, 10u, 300u);
        run(0.05);
        const uint8_t o = ml_output(ml_now(), m);
        CHECK(r.result == PV2_ACK_OK && turning() == 1u && E[o - 1u].value == dshot_throttle(0.1f), "motor %u: %u/%u, %u turn", m, r.result, r.reason, turning());
    }
    run(0.4);
    CHECK(turning() == 0u, "it ends by itself");
    CHECK(arm().reason == PV2_R_CHECKS_FAILING && !core_armed(), "no ARM right after a test");
    (void)test(2u, 10u, 3000u); run(0.05);
    s_kill = 1u; run(0.01);
    CHECK(turning() == 0u, "KILL during a test");
    run(0.3); (void)cmd(PV2_OP_KILL, "KILL", 4u); run(0.1);
    (void)test(2u, 10u, 3000u); run(0.05);
    CHECK(turning() == 1u, "test again");
    s_phone = 0u; run(1.3);
    CHECK(turning() == 0u, "the phone is gone: the test stops");
    check_wires();
}

/* the loop stops with the drone armed: the old throttle is not repeated, the ESCs stop */
static void test_silence(void)
{
    set_up(1u, 0.0f);
    run(5.5);
    (void)arm(); run(0.1);
    CHECK(turning() == 4u, "turning");
    const uint32_t f = E[0].frames;
    for (unsigned i = 0; i < 30u; ++i) { imu_model_run(10000.0); mout_step(now_ms()); }     /* the task, without the flight loop */
    CHECK(E[0].frames == f, "%u frames without a command", (unsigned)(E[0].frames - f));
    imu_model_run(250000.0);
    CHECK(turning() == 0u, "off by the time-out of the ESC");
}

static void test_imu_lost(void)
{
    set_up(1u, 0.0f);
    run(5.5);
    (void)arm(); run(0.1);
    g_m.fault = M_UNPLUGGED;
    run(0.15);
    CHECK(turning() == 0u && !core_armed(), "IMU lost: motors off");
    run(1.0);
    g_m.fault = M_OK;
    const uint32_t gaps = info().gaps;
    run(6.0);
    CHECK(info().ready && info().gaps == gaps, "stops during the restarts too: ready again");
    CHECK(arm().result == PV2_ACK_OK, "ARM after the return of the IMU");
    check_wires();
}

static void test_stuck(void)
{
    set_up(1u, 0.0f);
    run(5.5);
    s_dead = 1u;
    run(0.05);
    CHECK(info().stuck > 0u && s_aborts == info().stuck, "seen: %u", (unsigned)info().stuck);
    CHECK(arm().reason == PV2_R_CHECKS_FAILING, "no ARM");
    s_dead = 0u;
    run(3.0);
    CHECK(arm().reason == PV2_R_CHECKS_FAILING, "nor before the ESCs have had their stops");
    run(1.5);
    CHECK(arm().result == PV2_ACK_OK, "then yes");
}

static void test_layouts(void)
{
    static const struct { float id; unsigned n; } l[] = { { 0.0f, 4u }, { 1.0f, 6u }, { 2.0f, 8u } };
    for (unsigned i = 0; i < 3u; ++i) {
        set_up(1u, l[i].id);
        run(5.5);
        const uint8_t n = ml_now()->layout->n;
        const fc_res_t r = arm(); run(0.1);
        CHECK(r.result == PV2_ACK_OK && turning() == n && n == l[i].n, "layout %.0f: %u/%u, %u of %u turn", (double)l[i].id, r.result, r.reason, turning(), n);
    }
}

static void test_no_hardware(void)
{
    set_up(0u, 0.0f);
    run(5.5);
    const fc_res_t r = arm();
    CHECK(r.reason == PV2_R_MOTORS_DISABLED && !core_armed() && E[0].frames == 0u, "%u/%u", r.result, r.reason);
    motors_cut();
    CHECK(s_cuts == 0u, "nothing to cut");
    set_up(1u, 0.0f);
    motors_cut();
    CHECK(s_cuts == 1u, "the fault handler reaches the driver");
}

int main(void)
{
    test_arm();
    test_kill();
    test_motor_test();
    test_silence();
    test_imu_lost();
    test_stuck();
    test_layouts();
    test_no_hardware();
    printf("motors: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
