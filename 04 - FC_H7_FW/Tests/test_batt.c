/**
 * @file  test_batt.c
 * @brief Battery on this board: voltages at the pins -> bsp/adc_meas.c on a model of the registers of ADC1 and ADC3 -> zero and sum of
 *        the two currents -> the battery task and the estimator of the shared code -> what the flight core is told.
 *
 * The model proves the settings against the reference manual as read here, not against the silicon.
 */
#define _GNU_SOURCE
#include "adc_meas.h"
#include "batt_board.h"
#include "batt_task.h"
#include "board_pins.h"
#include "cmsis_os2.h"
#include "cur_sum.h"
#include "fc_core.h"
#include "log_feed.h"
#include "motor_select.h"
#include "params.h"
#include "proto_v2.h"
#include "stm32h7xx.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <sys/mman.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)
#define NEAR(a, b, tol, what) CHECK(fabsf((float)(a) - (float)(b)) <= (tol), "%s: %.4f, not %.4f", what, (double)(a), (double)(b))

uint32_t   SystemCoreClock = 400000000u;
dwt_stub_t g_dwt;

/* ================================================================ converters */
typedef struct { ADC_TypeDef *a; uint32_t on_at, cal_at, busy_us, calibrated; uint8_t dead; } conv_t;
static conv_t   C1, C3;
static float    P_vbat, P_a, P_b, P_vref;            /* V at the pins, real VREF+ */
static uint32_t s_us, s_errors, s_feeds;
static double   s_cycles;

void iwdg_feed(void) { s_feeds++; }

static float pin_of(const conv_t *c, uint32_t ch)
{
    if (!(c->a->PCSEL & (1u << ch))) { s_errors++; return 0.0f; }
    if (c == &C3) return ch == 19u && (ADC3_COMMON->CCR & ADC_CCR_VREFEN) ? 1.216f : 0.0f;
    return ch == 19u ? P_vbat : ch == 4u ? P_a : ch == 8u ? P_b : 0.0f;
}
/* one result, with the oversampling as it is set */
static uint32_t result(const conv_t *c, uint32_t ch)
{
    const uint32_t r2 = c->a->CFGR2, n = ((r2 & ADC_CFGR2_OVSR) >> ADC_CFGR2_OVSR_Pos) + 1u, sh = (r2 & ADC_CFGR2_OVSS) >> ADC_CFGR2_OVSS_Pos;
    const float x = pin_of(c, ch) / P_vref * 65535.0f;
    const uint32_t raw = x <= 0.0f ? 0u : x >= 65535.0f ? 65535u : (uint32_t)(x + 0.5f);
    const uint32_t smp = ((ch < 10u ? c->a->SMPR1 : c->a->SMPR2) >> (3u * (ch % 10u))) & 7u;
    if (smp < 6u) s_errors++;                            /* 10 kOhm and 9 kOhm sources */
    return (r2 & ADC_CFGR2_JOVSE) ? (raw * n) >> sh : raw;
}
static void step(conv_t *c)
{
    ADC_TypeDef *const a = c->a;
    const uint32_t cr = a->CR;
    if (c->dead) { a->ISR = 0u; return; }                   /* the flags are cleared by writing 1 */
    if (!(cr & ADC_CR_ADVREGEN) || (cr & ADC_CR_DEEPPWD)) { c->on_at = s_us; return; }
    if (cr & ADC_CR_ADCAL) {
        if (!c->cal_at) { c->cal_at = s_us; if (s_us - c->on_at < 10u || (cr & (ADC_CR_ADEN | ADC_CR_ADCALDIF)) || !(cr & ADC_CR_ADCALLIN)) s_errors++; }
        if (s_us - c->cal_at > 21000u) { a->CR &= ~ADC_CR_ADCAL; c->calibrated = 1u; }
        return;
    }
    if (!(cr & ADC_CR_ADEN)) return;
    if (!c->calibrated) s_errors++;
    a->ISR |= ADC_ISR_ADRDY;
    if (!(cr & ADC_CR_JADSTART)) { c->busy_us = 0u; return; }
    if (!c->busy_us) {
        if (a->ISR & ~(ADC_ISR_JEOS | ADC_ISR_JEOC)) s_errors += (a->ISR & ADC_ISR_EOSMP) != 0u;      /* flags not cleared */
        a->ISR = ADC_ISR_ADRDY;
    }
    if ((c->busy_us += 10u) < 2400u) return;
    const uint32_t q = a->JSQR, len = (q & ADC_JSQR_JL) + 1u;
    volatile uint32_t *const out[4] = { &a->JDR1, &a->JDR2, &a->JDR3, &a->JDR4 };
    static const uint32_t pos[4] = { ADC_JSQR_JSQ1_Pos, ADC_JSQR_JSQ2_Pos, ADC_JSQR_JSQ3_Pos, ADC_JSQR_JSQ4_Pos };
    for (uint32_t i = 0; i < len; ++i) *out[i] = result(c, (q >> pos[i]) & 31u);
    a->ISR = ADC_ISR_ADRDY | ADC_ISR_JEOS | ADC_ISR_JEOC | ADC_ISR_EOSMP;
    a->CR &= ~ADC_CR_JADSTART;
    c->busy_us = 0u;
}
void test_poll(void)
{
    s_us += 10u;
    s_cycles += 4000.0;
    g_dwt.CYCCNT = (uint32_t)(uint64_t)s_cycles;
    step(&C1); step(&C3);
}
static void wait_us(uint32_t us) { for (uint32_t t = 0; t < us; t += 10u) test_poll(); }

static void power_on(void)
{
    memset((void *)(uintptr_t)ADC1_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)ADC3_BASE, 0, 0x400u);
    memset((void *)(uintptr_t)RCC_BASE, 0, 0x400u);
    memset(&C1, 0, sizeof C1); memset(&C3, 0, sizeof C3);
    C1.a = ADC1; C3.a = ADC3;
    ADC1->CR = ADC3->CR = ADC_CR_DEEPPWD;
    *(uint16_t *)0x1FF1E860 = (uint16_t)(1.216f / 3.3f * 65535.0f + 0.5f);
    P_vref = 3.3f; P_vbat = P_a = P_b = 0.0f;
    s_errors = s_feeds = 0u;
}

/* ================================================================ the rest of the board */
static fc_state_t s_fc;
static uint32_t   s_beats;
static fc_batt_sig_t s_sig;
static float      s_scale_i = 1.0f;
void fc_snapshot(fc_state_t *o) { *o = s_fc; }
int  fc_batt_signal(const fc_batt_sig_t *s) { s_sig = *s; return 0; }
void fc_batt_heartbeat(uint32_t now) { (void)now; s_beats++; }
void logf_power(uint32_t t, const batt_state_t *b) { (void)t; (void)b; }
uint32_t osKernelGetTickCount(void) { return s_us / 1000u; }
void console_str(const char *s) { (void)s; }
void console_kv(const char *n, uint32_t v) { (void)n; (void)v; }
void console_kd(const char *n, float v) { (void)n; (void)v; }
osThreadId_t osThreadNew(osThreadFunc_t f, void *a, const osThreadAttr_t *t) { (void)f; (void)a; (void)t; return NULL; }    /* run() is the task */
osStatus_t osDelayUntil(uint32_t t) { (void)t; return osOK; }

static void run(uint32_t ms) { for (uint32_t t = 0; t < ms; t += 20u) { wait_us(20000u); batt_task_step(osKernelGetTickCount()); } }
static batt_state_t now_batt(void) { batt_state_t b; memset(&b, 0, sizeof b); batt_read(&b); return b; }
static esc_current_t escs(void) { esc_current_t e = { { -1.0f, -1.0f }, 0u }; (void)batt_board_esc(&e); return e; }
static void battery(float volts) { P_vbat = volts / 11.0f; }
static void amps(float a, float b) { P_a = 0.010f + a * BOARD_CUR_V_PER_A; P_b = 0.018f + b * BOARD_CUR_V_PER_A; }      /* offsets: 1.0 A and 1.8 A */

static void start(float layout)
{
    uint8_t why;
    cal_set_t c;
    power_on();
    params_defaults();
    CHECK(params_set(g_param_def[P_MOTOR_LAYOUT].id, layout, &why) == PV2_ACK_OK, "layout");
    CHECK(params_set(g_param_def[P_BATT_CELLS].id, 4.0f, &why) == PV2_ACK_OK, "cells");
    CHECK(params_set(g_param_def[P_BATT_CAPACITY].id, 5000.0f, &why) == PV2_ACK_OK, "capacity");
    (void)ml_boot(8u);
    memset(&s_fc, 0, sizeof s_fc);
    memset(&c, 0, sizeof c);
    c.battery.scale_v = 110.0f; c.battery.scale_i = s_scale_i;
    s_beats = 0u;
    battery(16.0f); amps(0.0f, 0.0f);
    batt_board_start(&c);
}

/* ================================================================ tests */
static void test_adc(void)
{
    adc_meas_t m;
    power_on();
    CHECK(adc_meas_read(&m) == -1, "never started");
    P_vbat = 1.5f; P_a = 0.25f; P_b = 0.75f;
    CHECK(adc_meas_init() == 0 && s_errors == 0u, "init, %u errors", (unsigned)s_errors);
    CHECK(s_feeds >= 4u, "the watchdog is fed around each calibration");
    CHECK((RCC->D3CCIPR & RCC_D3CCIPR_ADCSEL) == RCC_D3CCIPR_ADCSEL_1 && (RCC->CR & RCC_CR_HSION), "clock");
    CHECK(adc_meas_read(&m) == -1, "not finished");
    for (unsigned k = 0; k < 20u; ++k) {
        P_vref = 3.1f + 0.02f * (float)k;                 /* the supply does not count */
        wait_us(20000u); (void)adc_meas_read(&m); wait_us(20000u);
        CHECK(adc_meas_read(&m) == 0, "a sample every 20 ms");
        NEAR(m.vref, P_vref, 0.001f, "vref"); NEAR(m.vbat, 1.5f, 0.001f, "vbat"); NEAR(m.cur[0], 0.25f, 0.001f, "A"); NEAR(m.cur[1], 0.75f, 0.001f, "B");
    }
    CHECK(s_errors == 0u, "%u register errors", (unsigned)s_errors);
    P_vref = 2.5f; wait_us(20000u); (void)adc_meas_read(&m); wait_us(20000u);
    CHECK(adc_meas_read(&m) == -1, "reference out of range");
    P_vref = 3.3f; wait_us(20000u); (void)adc_meas_read(&m); wait_us(20000u);
    CHECK(adc_meas_read(&m) == 0, "it comes back");
    power_on(); C3.dead = 1u;
    const uint32_t t0 = s_us;
    CHECK(adc_meas_init() == -1 && s_us - t0 < 90000u && adc_meas_read(&m) == -1, "ADC3 dead: %u us", (unsigned)(s_us - t0));
}

static void test_currents(void)
{
    start(2.0f);                                             /* octo: both ESCs */
    run(500u);
    CHECK(isnan(escs().amps[0]) && isnan(escs().amps[1]), "no value before the zero");
    run(7000u);
    NEAR(now_batt().vbat, 16.0f, 0.02f, "voltage"); NEAR(now_batt().current, 0.0f, 0.05f, "at rest");
    s_fc.armed = 1u;
    amps(20.0f, 12.0f); run(1000u);
    NEAR(escs().amps[0], 20.0f, 0.1f, "ESC A"); NEAR(escs().amps[1], 12.0f, 0.1f, "ESC B"); NEAR(now_batt().current, 32.0f, 0.2f, "both");
    CHECK(osKernelGetTickCount() - escs().ms <= 20u, "age");
    run(60000u);
    NEAR(now_batt().current, 32.0f, 0.2f, "the zero does not move in flight");
    NEAR(now_batt().used_mah, 32.0f * 61.0f / 3.6f, 8.0f, "charge");
    amps(25.0f, 0.0f); run(40u);
    NEAR(escs().amps[1], 0.0f, 0.1f, "ESC B stops: seen within two samples"); NEAR(escs().amps[0], 25.0f, 0.1f, "and A apart from it");
    amps(30.0f, 230.0f); run(40u);
    CHECK(isnan(escs().amps[1]) && !isnan(escs().amps[0]), "B at full scale: unknown, A still there");
    /* a motor test is not rest */
    s_fc.armed = 0u; s_fc.test_motor = 1u; amps(2.0f, 0.0f); run(3000u);
    NEAR(escs().amps[0], 2.0f, 0.1f, "motor test");
    s_fc.test_motor = 0u; run(900u);
    NEAR(escs().amps[0], 2.0f, 0.1f, "nor the first second after it");
}

/* R71, R72 (470k to 3V3_D) behind the 10k: pin = 0.979 x sensor + 69 mV. The board stands gnd volts above the ESC */
static float biased(float a, float gnd) { return (470.0f * (0.010f + a * 0.010f - gnd) + 10.0f * 3.3f) / 480.0f; }
static void test_bias(void)
{
    static const float k_gnd[] = { 0.0f, 0.010f, 0.037f };
    for (unsigned k = 0; k < 3u; ++k) {
        start(0.0f);
        P_a = biased(0.0f, k_gnd[k]); run(8000u);
        NEAR(now_batt().current, 0.0f, 0.05f, "at rest");
        s_fc.armed = 1u;
        P_a = biased(3.1f, k_gnd[k]); run(1000u); NEAR(escs().amps[0], 3.1f, 0.1f, "hover");
        P_a = biased(20.0f, k_gnd[k]); run(1000u); NEAR(escs().amps[0], 20.0f, 0.1f, "20 A");
        P_a = biased(180.0f, k_gnd[k]); run(1000u); NEAR(escs().amps[0], 180.0f, 0.5f, "four motors at 45 A: still known");
    }
    start(0.0f);
    P_a = 3.25f; run(8000u);                                 /* open wire */
    CHECK(isnan(escs().amps[0]), "open wire at rest: unknown");
    P_a = biased(0.0f, 0.0f); run(8000u);
    s_fc.armed = 1u;
    P_a = 2.4f; run(1000u);                                  /* opened in flight, on a hot board */
    CHECK(isnan(escs().amps[0]) && now_batt().used_mah < 1.0f, "open wire in flight: unknown, not 240 A");
}

static void test_missing(void)
{
    start(0.0f);                                             /* quad on ESC A: the input of B is open */
    P_b = 1.7f; run(8000u);
    s_fc.armed = 1u; amps(20.0f, 0.0f); P_b = 2.9f; run(1000u);
    NEAR(now_batt().current, 20.0f, 0.1f, "quad: B does not count");
    CHECK(isnan(escs().amps[1]), "no ESC B");
    /* octo, and the ESC B has no sensor: total unknown, state of charge from the voltage */
    start(2.0f);
    P_b = 1.7f;
    for (unsigned k = 0; k < 400u; ++k) { wait_us(20000u); P_b = 1.7f; batt_task_step(osKernelGetTickCount()); }
    s_fc.armed = 1u; P_a = 0.010f + 20.0f * BOARD_CUR_V_PER_A; run(1000u);
    CHECK(isnan(escs().amps[1]) && now_batt().current == 0.0f && now_batt().remain_s < 0.0f, "no total: %.1f A", (double)now_batt().current);
    NEAR(escs().amps[0], 20.0f, 0.1f, "A still there");
    CHECK(now_batt().present && now_batt().pct > 40u && now_batt().pct < 100u && now_batt().vbat > 15.9f, "voltage good: %u %%", now_batt().pct);
}

static void test_failures(void)
{
    start(0.0f);
    run(3000u);
    CHECK(s_beats > 100u && s_sig.present && s_sig.level == PV2_BATT_OK, "alive");
    s_fc.armed = 1u;
    battery(13.0f); run(4000u);                              /* 3.25 V per cell */
    CHECK(s_sig.level == PV2_BATT_EMERGENCY, "level %u", s_sig.level);
    /* the ADC stops in flight: the good voltage before must not live on */
    start(0.0f); run(3000u);
    C1.dead = 1u; run(300u);
    const uint32_t n = s_beats;
    run(3000u);
    CHECK(s_beats == n, "no heartbeat without samples");
    C1.dead = 0u; run(200u);
    CHECK(s_beats > n, "back with the samples");
    /* it never started */
    power_on(); C1.dead = 1u;
    cal_set_t c; memset(&c, 0, sizeof c); s_beats = 0u;
    batt_board_start(&c); run(3000u);
    CHECK(s_beats == 0u && !now_batt().present, "ADC dead from the start: battery unknown");
}

int main(void)
{
    static const uint32_t area[][2] = { { 0x40000000u, 0x30000u }, { 0x58024000u, 0x3000u }, { 0x1FF1E000u, 0x1000u } };
    for (unsigned i = 0; i < 3u; ++i)
        if (mmap((void *)(uintptr_t)area[i][0], area[i][1], PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0) == MAP_FAILED) {
            perror("mmap"); return 1;
        }
    test_adc();
    test_currents();
    test_bias();
    test_missing();
    test_failures();
    printf("battery: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
