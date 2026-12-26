/**
 * @file  test_sens.c
 * @brief app/sens_app.c with the two drivers of App/ on simulated sensors: start, units, faults of the bus and of each sensor
 *        alone, restart, and the samples given to the flight loop.
 */
#include "sens_app.h"
#include "iis2mdc.h"
#include "lps22df.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ two sensors on a bus */
typedef struct {
    uint8_t  addr, r[256];
    uint8_t  absent, silent;           /* no answer; answers but does not measure */
    uint32_t next_ms, reads, resets;
} dev_t;
static dev_t    s_dev[2];
static uint32_t s_ms, s_bus_resets, s_delays;
static uint8_t  s_hung;                 /* a sensor holds the line until the bus is reset */

static void baro_value(double pa, double degc)
{
    const int32_t p = (int32_t)lround(pa * 40.96), t = (int32_t)lround(degc * 100.0);
    for (int i = 0; i < 3; ++i) s_dev[0].r[0x28 + i] = (uint8_t)(p >> (8 * i));
    s_dev[0].r[0x2B] = (uint8_t)t; s_dev[0].r[0x2C] = (uint8_t)(t >> 8);
}
static void mag_value(double x, double y, double z)
{
    const double v[3] = { x, y, z };
    for (int i = 0; i < 3; ++i) {
        const int32_t k = (int32_t)lround(v[i] / 0.15);
        s_dev[1].r[0x68 + 2 * i] = (uint8_t)k; s_dev[1].r[0x69 + 2 * i] = (uint8_t)(k >> 8);
    }
}
static void power_on(unsigned i)
{
    dev_t *const d = &s_dev[i];
    const uint8_t absent = d->absent, silent = d->silent;
    const uint32_t resets = d->resets, reads = d->reads;
    memset(d, 0, sizeof *d);
    d->absent = absent; d->silent = silent; d->resets = resets; d->reads = reads;
    d->addr = i ? 0x1Eu : 0x5Du;
    if (i) { d->r[0x4F] = 0x40u; d->r[0x60] = 0x03u; mag_value(20.0, -5.0, 43.0); }
    else   { d->r[0x0F] = 0xB4u; d->r[0x12] = 0x01u; baro_value(101325.0, 25.0); }
}
/* 50 Hz only when configured as the driver must do it */
static uint8_t runs(unsigned i)
{
    const uint8_t *r = s_dev[i].r;
    return i ? (uint8_t)(r[0x60] == 0x88u && r[0x61] == 0x03u && r[0x62] == 0x10u)
             : (uint8_t)(r[0x10] == 0x2Au && r[0x11] == 0x18u && r[0x12] == 0x01u);
}
static void measure(void)
{
    for (unsigned i = 0; i < 2u; ++i) {
        dev_t *const d = &s_dev[i];
        if (s_ms < d->next_ms || d->silent || !runs(i)) continue;
        d->next_ms = s_ms + 20u;
        d->r[i ? 0x67 : 0x27] |= i ? 0x08u : 0x03u;
    }
}
static dev_t *answers(uint8_t addr7)
{
    if (s_hung) return NULL;
    for (unsigned i = 0; i < 2u; ++i) if (s_dev[i].addr == addr7 && !s_dev[i].absent) return &s_dev[i];
    return NULL;
}
static int32_t rd(uint8_t a, uint8_t reg, uint8_t *b, uint16_t n)
{
    dev_t *const d = answers(a);
    if (!d) { memset(b, 0xA5, n); return -1; }
    d->reads++;
    measure();
    memcpy(b, &d->r[reg], n);
    const uint8_t st = d == &s_dev[1] ? 0x67u : 0x27u;
    if (reg == st && n > 1u) d->r[st] = 0u;
    return 0;
}
static int32_t wr(uint8_t a, uint8_t reg, const uint8_t *b, uint16_t n)
{
    dev_t *const d = answers(a);
    if (!d) return -1;
    const unsigned i = d == &s_dev[1];
    if (reg == (i ? 0x60u : 0x11u) && (b[0] & (i ? 0x20u : 0x04u))) { power_on(i); d->resets++; return 0; }
    memcpy(&d->r[reg], b, n);
    return 0;
}
static void bus_reset(void) { s_bus_resets++; s_hung = 0u; }
static void delay(uint32_t ms) { s_ms += ms; s_delays++; }

static double s_pa, s_ut[3];
static uint32_t s_n[2];
static void take(void)
{
    imu_event_t e[2];
    const size_t n = sens_take(s_ms, e, 2u);
    for (size_t i = 0; i < n; ++i) {
        if (e[i].type == IMU_EV_BARO) { s_n[0]++; s_pa = e[i].v[0]; }
        else if (e[i].type == IMU_EV_MAG) { s_n[1]++; for (int k = 0; k < 3; ++k) s_ut[k] = e[i].v[k]; }
        else CHECK(0, "event type %u", e[i].type);
    }
}
static void run(uint32_t ms)
{
    const uint32_t end = s_ms + ms;
    s_n[0] = s_n[1] = 0u;
    while (s_ms < end) { sens_step(s_ms); take(); s_ms += SENS_PERIOD_MS; }
}
static void set_up(void)
{
    static const sens_bus_t b = { rd, wr, bus_reset, delay };
    memset(s_dev, 0, sizeof s_dev);
    power_on(0u); power_on(1u);
    s_ms = 1000u; s_bus_resets = s_delays = 0u; s_hung = 0u;
    sens_init(&b);
}
static sens_info_t info(unsigned i) { sens_info_t x; sens_info(i, &x); return x; }

/* ------------------------------------------------------------ */
static void test_normal(void)
{
    set_up();
    CHECK(!sens_tried(), "nothing tried yet");
    sens_step(s_ms);
    CHECK(sens_tried() && info(0).ok && info(1).ok, "found at the first attempt");
    run(1000u);
    CHECK(s_n[0] >= 48u && s_n[0] <= 51u && s_n[1] >= 48u && s_n[1] <= 51u, "50 Hz: %u %u", (unsigned)s_n[0], (unsigned)s_n[1]);
    CHECK(fabs(s_pa - 101325.0) < 0.1 && fabs((double)info(0).v[1] - 25.0) < 0.01, "%.2f Pa, %.2f C", s_pa, (double)info(0).v[1]);
    CHECK(fabs(s_ut[0] - 20.0) < 0.1 && fabs(s_ut[1] + 5.0) < 0.1 && fabs(s_ut[2] - 43.0) < 0.1, "%.2f %.2f %.2f uT", s_ut[0], s_ut[1], s_ut[2]);
    CHECK(info(0).errors == 0u && info(1).errors == 0u && info(0).starts == 1u, "no errors");
    baro_value(50000.0, -12.5);
    run(100u);
    CHECK(fabs(s_pa - 50000.0) < 0.1 && fabs((double)info(0).v[1] + 12.5) < 0.01, "%.2f Pa, %.2f C", s_pa, (double)info(0).v[1]);
}

/* one missing: the other works, and the missing one is found when it is connected */
static void test_missing(void)
{
    for (unsigned i = 0; i < 2u; ++i) {
        set_up();
        s_dev[i].absent = 1u;
        run(5000u);
        CHECK(sens_tried() && !info(i).ok && info(!i).ok && s_n[i] == 0u && s_n[!i] > 230u, "sensor %u missing: %u", i, (unsigned)s_n[!i]);
        CHECK(s_bus_resets >= 5u && s_bus_resets <= 7u, "one attempt per second: %u", (unsigned)s_bus_resets);
        s_dev[i].absent = 0u;
        run(2000u);
        CHECK(info(i).ok && s_n[i] > 40u, "sensor %u connected later", i);
    }
    set_up();
    s_dev[0].r[0x0F] = 0xB1u;                        /* another barometer of the family: other registers */
    run(3000u);
    CHECK(!info(0).ok && s_n[0] == 0u, "wrong WHO_AM_I");
}

static void test_lost(void)
{
    for (unsigned i = 0; i < 2u; ++i) {
        set_up();
        run(500u);
        s_dev[i].absent = 1u;                        /* supply lost, then back with empty registers */
        run(500u);
        CHECK(!info(i).ok && info(i).errors == SENS_ERR_LIMIT && info(!i).ok, "sensor %u lost: %u errors", i, (unsigned)info(i).errors);
        s_dev[i].absent = 0u; power_on(i);
        run(1500u);
        CHECK(info(i).ok && info(i).starts == 2u && s_n[i] > 20u, "sensor %u back", i);

        power_on(i);                                 /* a short interruption: it answers, not configured */
        run(1600u);
        CHECK(info(i).ok && info(i).starts == 3u && s_n[i] > 5u, "sensor %u configured again: starts %u", i, (unsigned)info(i).starts);
        CHECK(info(!i).starts == 1u, "the other one not touched");
    }
}

static void test_bus(void)
{
    set_up();
    run(500u);
    s_hung = 1u;
    const uint32_t r = s_bus_resets;
    run(3000u);
    CHECK(s_bus_resets > r && info(0).ok && info(1).ok && s_n[0] > 50u && s_n[1] > 50u, "a hung bus is freed");
    set_up();
    run(500u);
    for (unsigned k = 0; k < 20u; ++k) {             /* single errors do not restart anything */
        s_dev[0].absent = 1u; run(20u);
        s_dev[0].absent = 0u; run(100u);
    }
    CHECK(info(0).starts == 1u && info(0).errors >= 20u, "starts %u errors %u", (unsigned)info(0).starts, (unsigned)info(0).errors);
}

static void test_bad_values(void)
{
    set_up();
    run(200u);
    baro_value(0.0, 0.0);
    run(100u);
    CHECK(s_n[0] == 0u, "0 Pa is not a pressure");
    set_up();
    s_dev[1].silent = 1u;
    run(3000u);
    CHECK(s_n[1] == 0u && info(1).starts >= 2u && info(0).ok, "it answers and does not measure: configured again");
}

static void test_take(void)
{
    imu_event_t e[2];
    set_up();
    for (unsigned k = 0; k < 10u; ++k) { sens_step(s_ms); s_ms += 10u; }      /* nobody takes: only the newest is kept */
    CHECK(sens_take(s_ms, e, 0u) == 0u && sens_take(s_ms, e, 1u) == 1u, "room for one");
    CHECK(sens_take(s_ms, e, 2u) == 1u && sens_take(s_ms, e, 2u) == 0u, "each sample once");
    for (unsigned k = 0; k < 4u; ++k) { sens_step(s_ms); s_ms += 10u; }
    CHECK(sens_take(s_ms + 100u, e, 2u) == 0u, "old samples are dropped");
    for (unsigned k = 0; k < 4u; ++k) { sens_step(s_ms); s_ms += 10u; }
    CHECK(sens_take(s_ms, e, 2u) == 2u, "then the new ones");
}

int main(void)
{
    test_normal();
    test_missing();
    test_lost();
    test_bus();
    test_bad_values();
    test_take();
    printf("barometer and compass: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
