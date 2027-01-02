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
#include "checks.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fc_shared.h"
#include "log_format.h"
#include "log_queue.h"
#include "motor_out.h"
#include "motor_select.h"
#include "params.h"
#include "proto_v2.h"
#include "usb_link.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint16_t ext_sensors(void) { return 0u; }
int      ext_take(ext_sample_t *s) { (void)s; return 0; }
int      ext_gnss_read(ext_gnss_t *g) { (void)g; return 0; }

/* ================================================================ wires and ESCs */
typedef struct { uint8_t armed; int value; double zero_us, last_us; uint32_t frames, asked; uint8_t blocked, mute; uint32_t fall, siren; double tone_us, deaf_us; } esc_t;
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
static uint8_t asks(const uint32_t *w, unsigned ch) { return w[11u * 4u + ch] > 333u; }

/* the telemetry wire of each 4-in-1: a byte every 87 us, 0.3 ms after the frame */
static struct { double at; uint8_t b; } s_wire[2][256];
static uint32_t s_wn[2], s_wr[2], s_clash;
static uint8_t crc8(const uint8_t *b, unsigned n)
{
    uint8_t c = 0u;
    for (; n; --n) { c ^= *b++; for (int k = 0; k < 8; ++k) c = (uint8_t)(((unsigned)c << 1) ^ (c & 0x80u ? 7u : 0u)); }
    return c;
}
static unsigned speed(unsigned i) { return E[i].value && !E[i].blocked ? 200u + (unsigned)E[i].value / 4u + i : 0u; }     /* 100 erpm */
static void esc_answer(unsigned i)
{
    const unsigned k = i / 4u, r = speed(i);
    uint8_t b[10] = { (uint8_t)(50u + i), 1600u >> 8, 1600u & 255u, 0u, 100u, 0u, 7u, (uint8_t)(r >> 8), (uint8_t)r, 0u };
    E[i].asked++;
    if (E[i].mute) return;
    b[9] = crc8(b, 9u);
    if (s_wn[k] != s_wr[k] && s_wire[k][(s_wn[k] - 1u) & 255u].at > g_m.us) s_clash++;
    for (unsigned j = 0; j < 10u; ++j) { s_wire[k][s_wn[k] & 255u].at = g_m.us + 300.0 + 87.0 * j; s_wire[k][s_wn[k]++ & 255u].b = b[j]; }
}
static uint32_t port_tlm(uint8_t k, uint8_t *b, uint32_t cap)
{
    uint32_t n = 0u;
    while (n < cap && s_wr[k] != s_wn[k] && s_wire[k][s_wr[k] & 255u].at <= g_m.us) b[n++] = s_wire[k][s_wr[k]++ & 255u].b;
    return n;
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
    if (v || g_m.us < e->deaf_us) e->zero_us = g_m.us;
    if (!e->armed) { e->armed = (uint8_t)(g_m.us - e->zero_us > 1e6); return; }
    e->value = v >= 48 ? v : 0;
    /* a tone at the first frame; the repetitions come while it plays. The siren has the interrupts off: here the worst case, the ESC
     * comes back in the middle of a frame and restarts */
    if ((v == 2 || v == 3) && g_m.us - e->tone_us > 700000.0) {
        e->tone_us = g_m.us;
        if (v == 2) { e->fall++; return; }
        e->siren++; e->armed = 0u; e->deaf_us = g_m.us + 2600000.0;
    }
}
static unsigned turning(void) { unsigned n = 0; for (unsigned i = 0; i < 8u; ++i) { esc_time(&E[i]); n += E[i].value != 0; } return n; }

static uint8_t port_ready(void) { if (!s_dead && g_m.us >= s_busy_us) return 1u; imu_model_run(5.0); return 0u; }
static void port_start(const uint32_t *a, const uint32_t *b)
{
    if (g_m.us < s_busy_us) s_overlap++;
    s_busy_us = g_m.us + 110.0;
    for (unsigned i = 0; i < 4u; ++i) { esc_hear(&E[i], value_of(a, i)); esc_hear(&E[4u + i], value_of(b, i)); }
    for (unsigned i = 0; i < 4u; ++i) { if (asks(a, i)) esc_answer(i); if (asks(b, i)) esc_answer(4u + i); }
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
static uint32_t s_seen2;
static uint8_t s_two;                                        /* 1 = a board with two IMUs, 2 = the second does not answer at the start */
static uint8_t wait_samples2(uint32_t ms, uint32_t *edge)
{
    const double end = g_m.us + ms * 1000.0;
    while (g_m2.edges == s_seen2 && g_m.us < end) imu_model_run(5.0);
    const uint8_t came = (uint8_t)(g_m2.edges != s_seen2);
    s_seen2 = g_m2.edges;
    *edge = (uint32_t)(uint64_t)(g_m2.edge_us * 400.0);
    return came;
}
static uint8_t esc_tlm(uint8_t m, esc_tlm_t *t) { return mout_tlm(ml_output(ml_now(), m), now_ms(), t); }
static uint8_t s_no_wires;                                   /* a board without the telemetry wires */
static void test_hook(uint8_t m, float duty) { motors_test(ml_output(ml_now(), m), duty); }

static uint8_t tone_hook(uint8_t m, uint8_t tone) { return motors_tone(m ? ml_output(ml_now(), m) : 0u, tone); }

static struct { unsigned n; int32_t arg; uint8_t level; } s_ev[64];

static uint32_t s_raw[2];                                    /* words given to the raw record, for each IMU */
static void raw(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc) { (void)fifo; (void)cyc; s_raw[imu & 1u] += words; }
static uint8_t raw_ok(uint8_t imu, uint32_t before, float odr) { return (uint8_t)(fabsf((float)(s_raw[imu] - before) - 2.0f * odr) < 0.03f * odr); }

static void set_up(uint8_t hw_ok, float layout)
{
    static const float along[9] = { 1, 0, 0, 0, 1, 0, 0, 0, 1 };
    static const imu_app_board_t b = { imu_model_xfer, bus_reset, delay_ms, now_ms, cycles, idle_cycles, wait_samples, feed, 400000000u, NULL, NULL, NULL, raw, along, along, imu_model2_xfer, bus_reset, wait_samples2, along };
    static imu_app_board_t one;
    one = b;
    if (!s_two) one.xfer2 = NULL;
    mout_port_t port = { port_ready, port_start, port_abort, port_cut, cycles, 400u, kill_pending, bridge_ok, s_no_wires ? NULL : port_tlm, 0u };
    static const float none[3];
    cal_set_t c;
    uint8_t why;
    memset(&g_m, 0, sizeof g_m);
    memset(E, 0, sizeof E);
    memset(s_ev, 0, sizeof s_ev);
    s_wn[0] = s_wn[1] = s_wr[0] = s_wr[1] = s_clash = 0u;
    s_busy_us = s_kill_us = s_off_us = 0.0;
    s_kill = s_dead = 0u; s_bridge = s_phone = 1u;
    s_overlap = s_damaged = s_aborts = s_cuts = s_seen = s_beat_ms = 0u;
    g_fc_dbg_in_air = 0u;
    g_m.odr_hz = IMU_ODR * 0.985;
    g_m.acc_g[2] = 1.0f;
    imu_model_power_on();
    memset(&g_m2, 0, sizeof g_m2);
    s_seen2 = 0u;
    if (s_two) {
        g_m2.on = g_m2.noise = g_m.noise = 1u;
        g_m2.odr_hz = IMU_ODR * 1.012;
        g_m2.acc_g[2] = 1.0f;
        g_m2.fault = s_two == 2u ? M_UNPLUGGED : M_OK;
        imu_model2_power_on();
    }
    imu_model_run(50000.0);
    params_defaults();
    test_frame();
    CHECK(params_set(g_param_def[P_FLIGHT_AREA].id, 2.0f, &why) == PV2_ACK_OK, "outdoor");
    CHECK(params_set(g_param_def[P_MOTOR_LAYOUT].id, layout, &why) == PV2_ACK_OK, "layout");
    (void)ml_boot(8u);
    fsh_reset();
    cal_set_defaults(&c, none);
    (void)fsh_apply_post(PV2_CAL_GYRO, &c);
    (void)fsh_apply_post(PV2_CAL_ACCEL, &c);
    for (uint8_t m = 1u; m <= ml_now()->layout->n; ++m) port.tlm_outputs |= (uint8_t)(1u << (ml_output(ml_now(), m) - 1u));
    mout_init(&port, &s_mem, hw_ok, 200000000u);
    const fc_config_t fc = { .n_motors = ml_now()->layout->n, .motors_built = 1u, .motors_arm = motors_arm, .motor_test = test_hook, .motor_tone = tone_hook,
                             .board_refusal = mout_refusal, .kill_take = kill_take, .esc_tlm = esc_tlm, .usb_host = usbl_host };
    usbl_reset();
    fc_init(&fc);
    fc_set_ground_info(1u, 0u, 0u);
    imu_app_init(&one);
    CHECK(imu_app_start() == IMU_LINK_OK, "start");
    if (s_two) CHECK(imu_app_start_spare() == (s_two == 1u ? IMU_LINK_OK : IMU_LINK_ABSENT), "start of the second IMU");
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
        while (fc_take_event(&e)) if (e.code < 64u) { s_ev[e.code].n++; s_ev[e.code].arg = e.arg; s_ev[e.code].level = e.level; }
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
/* the item IMU of the checks, as the AppTask gives it to the core */
static void checks_imu(void)
{
    pv2_check_t it[PV2_CHECKS_MAX];
    uint8_t ready, batt;
    fsh_est_t e;
    memset(&e, 0, sizeof e);
    fsh_est_read(&e);
    const checks_in_t in = { .imu_ok = e.imu_ok, .imu_note = e.imu_note, .cal_done_mask = 0xFFu };
    (void)checks_build(&in, it, &ready, &batt);
    fc_set_ground_info(it[1].state != PV2_CK_FAIL, 0u, 0u);
}
static fc_res_t arm(void) { if (s_two) checks_imu(); return cmd(PV2_OP_ARM, MAGIC, 2u); }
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
    CHECK(!s_clash && !info().tlm_bad, "telemetry: %u answers together, %u wrong", (unsigned)s_clash, (unsigned)info().tlm_bad);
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
    run(0.6);                                                /* the tone of the refusal without the bridge */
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

/* ================================================================ two IMUs */
static fsh_est_t est(void) { fsh_est_t e; memset(&e, 0, sizeof e); fsh_est_read(&e); return e; }
static float roll_deg(void)
{
    const fsh_est_t e = est();
    const float *q = e.q;
    return 57.29578f * atan2f(2.0f * (q[0]*q[1] + q[2]*q[3]), 1.0f - 2.0f * (q[1]*q[1] + q[2]*q[2]));
}
static void both(float gx_dps, float roll)                   /* the drone turns about x; the second IMU has its own offsets */
{
    const float r = roll / 57.29578f;
    g_m.gyro_dps[0] = gx_dps; g_m2.gyro_dps[0] = gx_dps + 1.5f;
    g_m.acc_g[1] = g_m2.acc_g[1] = sinf(r); g_m.acc_g[2] = cosf(r); g_m2.acc_g[2] = cosf(r) + 0.03f;
}
static unsigned s_note(void) { return est().imu_note; }

/* how the first can fail: no answer, transactions that fail, no samples, the same sample for ever */
static void test_spare_takes_over(void)
{
    static const imu_model_fault_t how[] = { M_UNPLUGGED, M_BUS_ERROR, M_SILENT, M_OK };
    for (unsigned i = 0; i < 4u; ++i) {
        s_two = 1u;
        set_up(1u, 0.0f);
        both(0.0f, 0.0f);
        run(8.0);
        CHECK(s_note() == 0u && s_ev[PV2_E_IMU_SPARE].n == 0u, "%u: good at the start, note %u", i, s_note());
        CHECK(fabsf(floop_spare()->add[0][0] + 1.5f / 57.29578f) < 0.003f && fabsf(floop_spare()->add[1][2] + 0.03f) < 0.003f, "difference learnt: %.4f rad/s %.4f g",
              (double)floop_spare()->add[0][0], (double)floop_spare()->add[1][2]);
        const uint32_t w[2] = { s_raw[0], s_raw[1] };
        run(1.0);
        CHECK(raw_ok(0u, w[0], (float)g_m.odr_hz) && raw_ok(1u, w[1], (float)g_m2.odr_hz), "raw record of both: %u and %u words", s_raw[0] - w[0], s_raw[1] - w[1]);
        CHECK(arm().result == PV2_ACK_OK, "ARM");
        run(0.3);
        const unsigned n = turning();
        /* 60 deg/s; the first stops half way: the angle must have no gap */
        const float r0 = roll_deg();
        const double t0 = g_m.us;                            /* run() goes a little beyond its time: the angle from the clock */
        for (unsigned k = 0; k < 50u; ++k) {
            both(60.0f, (float)((g_m.us - t0) * 60e-6));
            if (k == 25u) { g_m.fault = how[i]; g_m.stuck = 1u; }
            run(0.01);
            CHECK(turning() == n && core_armed(), "%u: motors on at %u", i, k);
        }
        const float turned = (float)((g_m.us - t0) * 60e-6);
        both(0.0f, turned);
        run(0.1);
        CHECK(fabsf(roll_deg() - r0 - turned) < 1.0f, "%u: turned by %.2f deg of %.2f", i, (double)(roll_deg() - r0), (double)turned);
        CHECK(fabsf(floop_est()->omega[0]) < 0.006f, "%u: still, with the gyro of the first: %.4f rad/s", i, (double)floop_est()->omega[0]);
        CHECK(s_ev[PV2_E_IMU_SPARE].n == 1u && s_ev[PV2_E_IMU_SPARE].arg == PV2_IMU2_FLYING && s_ev[PV2_E_IMU_SPARE].level == PV2_EV_CRITICAL, "%u: told once", i);
        CHECK(!s_ev[PV2_E_IMU_LOST].n && s_note() == ISP_NOTE_USED && est().running, "%u: note %u", i, s_note());
        run(3.0);
        CHECK(fabsf(roll_deg() - r0 - turned) < 1.0f && fabsf(floop_diag()->odr_hz - (float)g_m2.odr_hz) < 2.0f, "%u: %.2f deg, rate %.1f", i, (double)(roll_deg() - r0), (double)floop_diag()->odr_hz);
        /* back: not used any more, and no second flight */
        g_m.fault = M_OK; g_m.stuck = 0u;
        const uint32_t t = g_m.transactions, r1 = s_raw[1];
        run(1.0);
        CHECK(raw_ok(1u, r1, (float)g_m2.odr_hz), "%u: the second one goes on in the raw record", i);
        CHECK(g_m.transactions == t && floop_spare()->flying, "%u: no way back", i);
        (void)cmd(PV2_OP_DISARM, "", 0u); run(0.5);
        both(0.0f, 0.0f);
        run(2.0);
        CHECK(!core_armed() && arm().reason == PV2_R_CHECKS_FAILING, "%u: no ARM until the restart", i);
        check_wires();
    }
    s_two = 0u;
}

static void test_both_lost(void)
{
    s_two = 1u;
    set_up(1u, 0.0f);
    run(7.0);
    (void)arm(); run(0.3);
    g_m.fault = M_UNPLUGGED; run(0.5);
    CHECK(core_armed(), "on the second");
    g_m2.fault = M_UNPLUGGED; run(0.1);
    CHECK(!core_armed() && turning() == 0u && s_ev[PV2_E_IMU_LOST].n == 1u, "both lost: motors off");
    g_m.fault = M_OK; run(6.0);
    CHECK(est().running && !floop_spare()->flying && arm().reason == PV2_R_CHECKS_FAILING, "attitude from the first again, no ARM");
    /* the second already dead: as a board with one IMU */
    set_up(1u, 0.0f);
    run(7.0);
    (void)arm(); run(0.3);
    g_m2.fault = M_UNPLUGGED; run(0.3);
    CHECK(core_armed() && s_ev[PV2_E_IMU_SPARE].arg == PV2_IMU2_STOPPED && s_note() == ISP_NOTE_NO_SPARE, "the spare stops in flight: only told");
    g_m.fault = M_SILENT; run(0.15);
    CHECK(!core_armed() && turning() == 0u && !floop_spare()->flying, "then the first: motors off");
    s_two = 0u;
}

static void test_no_spare(void)
{
    s_two = 2u;
    set_up(1u, 0.0f);
    run(6.0);
    CHECK(s_note() == ISP_NOTE_NO_SPARE && s_ev[PV2_E_IMU_SPARE].n == 0u && arm().result == PV2_ACK_OK, "not found at the start: warning, ARM allowed: note %u, %u events, %u", s_note(), s_ev[PV2_E_IMU_SPARE].n, arm().reason);
    const uint32_t t = g_m2.transactions;
    g_m2.fault = M_OK;
    imu_model2_power_on();
    run(8.0);
    CHECK(s_note() == ISP_NOTE_NO_SPARE && g_m2.transactions - t > 100u, "no restart while armed");
    (void)cmd(PV2_OP_DISARM, "", 0u);
    run(6.0);
    CHECK(s_note() == 0u && s_ev[PV2_E_IMU_SPARE].arg == PV2_IMU2_GOOD, "started on the ground, note %u", s_note());
    CHECK(imu_model2_reg(LSM6DSV16X_IF_CFG) & 1u, "I2C of the second off");
    CHECK(est().running && s_ev[PV2_E_IMU_LOST].n == 0u, "the first did not notice");
    s_two = 0u;
}

static void test_differ(void)
{
    s_two = 1u;
    set_up(1u, 0.0f);
    run(7.0);
    g_m2.acc_g[2] = 0.5f;                                    /* what a wrong full scale would give */
    run(1.0);
    CHECK(s_note() == ISP_NOTE_DIFFER && s_ev[PV2_E_IMU_SPARE].arg == PV2_IMU2_DIFFER && arm().reason == PV2_R_CHECKS_FAILING, "no ARM, note %u", s_note());
    g_m2.acc_g[2] = 1.0f;
    run(1.0);
    CHECK(s_note() == 0u && fabsf(floop_spare()->add[1][2]) < 0.01f && arm().result == PV2_ACK_OK, "agree again, nothing learnt: %.3f", (double)floop_spare()->add[1][2]);
    g_m2.gyro_dps[1] = 15.0f; run(1.0);
    CHECK(core_armed() && s_note() == ISP_NOTE_DIFFER && s_ev[PV2_E_IMU_SPARE].level == PV2_EV_ERROR && s_ev[PV2_E_IMU_SPARE].arg == PV2_IMU2_DIFFER, "in flight only told");
    g_m2.gyro_dps[1] = 0.0f; run(1.0);
    CHECK(s_note() == 0u, "and forgotten");
    /* a fast turn, 2 % of scale error, with the sampling not simultaneous: no alarm */
    const unsigned n = s_ev[PV2_E_IMU_SPARE].n;
    for (unsigned k = 0; k < 300u; ++k) {
        const float w = 600.0f * sinf(0.2f * (float)k);
        g_m.gyro_dps[2] = w; g_m2.gyro_dps[2] = 1.02f * w;
        run(0.01);
    }
    CHECK(s_ev[PV2_E_IMU_SPARE].n == n && core_armed(), "no false alarm in a turn");
    /* stuck on the ground */
    set_up(1u, 0.0f);
    run(7.0);
    g_m.stuck = 1u; run(1.0);
    CHECK(s_note() == ISP_NOTE_DIFFER && arm().reason == PV2_R_CHECKS_FAILING, "the first repeats itself: no ARM");
    s_two = 0u;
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

/* speed and temperature of every motor, whatever the output it is wired to; from the first stop frames on */
static unsigned right(uint8_t n)
{
    unsigned ok = 0u;
    for (uint8_t m = 1u; m <= n; ++m) {
        const unsigned o = ml_output(ml_now(), m) - 1u;
        esc_tlm_t t;
        if (!esc_tlm(m, &t)) continue;
        const float want = 100.0f * (float)speed(o);         /* the answer is some ms old: the throttle has moved a little */
        ok += t.temp_c == (int)(50u + o) && fabsf((float)t.erpm - want) <= 0.1f * want;
    }
    return ok;
}

static void test_telemetry(void)
{
    esc_tlm_t t;
    for (float id = 0.0f; id <= 4.0f; id += 1.0f) {
        set_up(1u, id);
        const uint8_t n = ml_now()->layout->n;
        run(5.5);
        CHECK(right(n) == n, "layout %.0f, stopped: %u of %u", (double)id, right(n), n);
        (void)arm(); run(1.0);
        CHECK(core_armed() && turning() == n && right(n) == n, "layout %.0f, armed: %u of %u", (double)id, right(n), n);
        run(1.0);
        unsigned other = 0u;
        for (unsigned i = 0; i < 8u; ++i) other += !(right(n), (E[i].asked != 0u) == (E[i].value != 0));
        CHECK(!other && !s_ev[PV2_E_MOTOR_STOPPED].n && !s_ev[PV2_E_MOTOR_HOT].n, "only the outputs with a motor are asked; no event");
        CHECK(info().tlm_good > 250u && !info().tlm_missed, "%u answers, %u missed", (unsigned)info().tlm_good, (unsigned)info().tlm_missed);
        check_wires();
        /* the flight log: 20 records a second, with the speeds that the ESCs gave */
        unsigned recs = 0u, good = 0u; uint8_t ty; uint32_t len; union { log_motor_t m; uint8_t b[LOG_REC_MAX]; } r;
        log_q_reset(); log_q_set_active(1u);
        for (unsigned k = 0; k < 40u; ++k) {
            run(0.05);
            while ((len = log_q_get(LOG_SRC_IMU, &ty, &r, sizeof r)) != 0u) {
                if (ty != LR_MOTOR) continue;
                recs++;
                good += len == sizeof r.m + 1u && r.m.n == n && r.m.poles == 14u && !r.m.suspect && !r.m.lost && r.m.pct[0] && r.m.erpm[n - 1u] && r.m.erpm[n - 1u] != LOG_NO_ERPM && (n == 8u || r.m.erpm[n] == LOG_NO_ERPM);
            }
        }
        log_q_set_active(0u);
        CHECK(recs >= 39u && recs <= 41u && good == recs, "layout %.0f, flight log: %u records in 2 s, %u right", (double)id, recs, good);
    }
    /* motor 2 is on output 4 */
    set_up(1u, 0.0f);
    run(5.5); (void)arm(); run(1.5);
    const uint8_t o = ml_output(ml_now(), 2u);
    E[o - 1u].blocked = 1u;
    run(0.4);
    CHECK(s_ev[PV2_E_MOTOR_STOPPED].n == 1u && s_ev[PV2_E_MOTOR_STOPPED].arg == 2 && s_ev[PV2_E_MOTOR_STOPPED].level == PV2_EV_CRITICAL && !core_armed() && s_ev[PV2_E_DISARMED].arg == PV2_DISARM_MOTOR && !turning(),
          "motor 2 stops on the ground: event %u, motor %d, disarmed", s_ev[PV2_E_MOTOR_STOPPED].n, (int)s_ev[PV2_E_MOTOR_STOPPED].arg);
    /* the signal wire of motor 3 breaks: its ESC does not hear the question either */
    set_up(1u, 0.0f);
    run(5.5); (void)arm(); run(1.5);
    E[ml_output(ml_now(), 3u) - 1u].mute = 1u;
    run(0.4);
    CHECK(!s_ev[PV2_E_MOTOR_STOPPED].n, "not at once");
    run(0.3);
    CHECK(s_ev[PV2_E_MOTOR_STOPPED].n == 1u && s_ev[PV2_E_MOTOR_STOPPED].arg == 3 && !core_armed(), "motor 3 silent: event %u, motor %d",
          s_ev[PV2_E_MOTOR_STOPPED].n, (int)s_ev[PV2_E_MOTOR_STOPPED].arg);
    /* X8: the telemetry wire of ESC B breaks, the one of ESC A works */
    set_up(1u, 4.0f);
    run(5.5); (void)arm(); run(1.5);
    for (unsigned i = 4u; i < 8u; ++i) E[i].mute = 1u;
    run(1.5);
    CHECK(right(8u) == 4u && !s_ev[PV2_E_MOTOR_STOPPED].n && core_armed(), "ESC B without telemetry: %u motors known, %u events", right(8u), s_ev[PV2_E_MOTOR_STOPPED].n);
    /* a wire that breaks: the values go away, nobody says that the motors have stopped */
    set_up(1u, 0.0f);
    run(5.5); (void)arm(); run(1.5);
    for (unsigned i = 0; i < 4u; ++i) E[i].mute = 1u;
    const uint32_t frames = info().frames;
    run(1.0);
    CHECK(!esc_tlm(1u, &t) && !s_ev[PV2_E_MOTOR_STOPPED].n && core_armed() && turning() == 4u && info().frames - frames > 400u && info().tlm_missed > 20u,
          "broken wire: the motors go on");
    check_wires();
    s_no_wires = 1u;
    set_up(1u, 0.0f);
    run(5.5); (void)arm(); run(1.5);
    CHECK(core_armed() && !esc_tlm(1u, &t) && !E[0].asked && !s_ev[PV2_E_MOTOR_STOPPED].n, "a board without the wires asks nobody");
    s_no_wires = 0u;
}

/* the tones of the flight core (App/control/fc_tones.c), to the ESCs */
static unsigned armed_escs(void) { unsigned n = 0; for (unsigned i = 0; i < 8u; ++i) n += E[i].armed; return n; }
static void test_tones(void)
{
    static const uint8_t SEC[1] = { 12u };
    set_up(1u, 0.0f);
    run(2.5);
    CHECK(cmd(PV2_OP_FIND, SEC, 1u).reason == PV2_R_CHECKS_FAILING && arm().result == PV2_ACK_REJECTED, "ESCs not ready yet");
    run(3.0);
    CHECK(!E[0].siren && !E[0].fall && turning() == 0u, "nothing played late");
    CHECK(cmd(PV2_OP_FIND, SEC, 1u).result == PV2_ACK_OK, "FIND");
    run(1.0);
    CHECK(E[0].siren == 1u && E[7].siren == 1u && armed_escs() == 0u, "siren on every output: %u", (unsigned)E[0].siren);
    CHECK(arm().reason == PV2_R_CHECKS_FAILING && !core_armed(), "no ARM while the ESCs may be restarting");
    run(2.0);
    CHECK(arm().reason == PV2_R_CHECKS_FAILING, "nor 3 s after the siren");
    run(1.3);
    CHECK(armed_escs() == 8u && arm().result == PV2_ACK_OK, "after 4 s all the ESCs listen again: ARM");
    run(0.3);
    CHECK(turning() == 4u && E[0].siren == 1u, "four motors turn, no more sirens");
    (void)cmd(PV2_OP_DISARM, MAGIC, 0u); run(2.0);
    /* motor 2, on output 4, is blocked: its own voice says it */
    (void)arm(); run(1.5);
    const uint8_t o = ml_output(ml_now(), 2u);
    E[o - 1u].blocked = 1u;
    run(0.5);
    CHECK(!core_armed() && !E[o - 1u].fall, "disarmed, no tone with the motors just stopped");
    run(12.0);
    for (uint8_t i = 1u; i <= 8u; ++i) CHECK((E[i - 1u].fall != 0u) == (i == o), "output %u: %u tones", i, (unsigned)E[i - 1u].fall);
    /* KILL in the middle of the ten frames */
    set_up(1u, 0.0f); run(5.5);
    (void)cmd(PV2_OP_FIND, SEC, 1u);
    CHECK(turning() == 0u, "no motor turns");
    s_kill = 1u; run(0.05); (void)cmd(PV2_OP_KILL, "KILL", 4u);
    const uint32_t before = E[0].siren;
    run(12.0);
    CHECK(E[0].siren == before && turning() == 0u && armed_escs() == 8u, "KILL: no more sirens");
    check_wires();
}

int main(void)
{
    test_arm();
    test_kill();
    test_motor_test();
    test_silence();
    test_imu_lost();
    test_spare_takes_over();
    test_both_lost();
    test_no_spare();
    test_differ();
    test_stuck();
    test_layouts();
    test_no_hardware();
    test_telemetry();
    test_tones();
    printf("motors: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
