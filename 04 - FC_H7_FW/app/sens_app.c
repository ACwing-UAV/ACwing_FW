/**
 * @file  sens_app.c
 */
#include "sens_app.h"
#include "iis2mdc.h"
#include "lps22df.h"
#include "spsc.h"
#include <string.h>

/* Two places in turn, then the number: the reader never sees the one being written, because it interrupts the writer and not
 * the other way round */
typedef struct {
    imu_event_t       ev[2];
    uint32_t          ms[2];
    volatile uint32_t n;                    /* samples written so far */
    uint32_t          taken;                /* reader only */
} slot_t;

typedef struct {
    sens_info_t info;
    uint32_t    try_ms, sample_ms;
    uint8_t     tried, errs;                /* errs: in a row */
    slot_t      out;
} dev_t;

static sens_bus_t s_b;
static dev_t      s_d[SENS_N];
static lps22df_t  s_baro;
static iis2mdc_t  s_mag;

/* ------------------------------------------------------------ the two sensors */
static int32_t bus_read(void *addr, uint8_t reg, uint8_t *d, uint16_t n)        { return s_b.read(*(const uint8_t *)addr, reg, d, n); }
static int32_t bus_write(void *addr, uint8_t reg, const uint8_t *d, uint16_t n) { return s_b.write(*(const uint8_t *)addr, reg, d, n); }

static int32_t configure(unsigned i)
{
    static uint8_t addr[SENS_N] = { LPS22DF_ADDR_7BIT, IIS2MDC_ADDR_7BIT };
    const sensor_bus_t bus = { .write = bus_write, .read = bus_read, .delay_ms = s_b.delay_ms, .handle = &addr[i] };
    return i == SENS_BARO ? lps22df_init(&s_baro, &bus) : iis2mdc_init(&s_mag, &bus);
}

static int32_t poll(unsigned i, imu_event_t *e)
{
    memset(e, 0, sizeof *e);
    if (i == SENS_BARO) {
        e->type = IMU_EV_BARO;
        return lps22df_poll(&s_baro, &e->v[0], &e->v[1]);
    }
    int16_t raw[3] = { 0, 0, 0 };
    const int32_t st = iis2mdc_poll(&s_mag, raw);
    e->type = IMU_EV_MAG;
    for (int k = 0; k < 3; ++k) e->v[k] = (float)raw[k] * (0.1f * IIS2MDC_MG_PER_LSB);     /* 1 mG = 0.1 uT */
    return st;
}

/* ------------------------------------------------------------ start, polling, restart */
static void put(dev_t *d, const imu_event_t *e, uint32_t now)
{
    slot_t *const o = &d->out;
    const uint32_t n = o->n + 1u;
    o->ev[n & 1u] = *e;
    o->ms[n & 1u] = now;
    SPSC_BARRIER();
    o->n = n;
}

static void try_start(unsigned i, uint32_t now)
{
    dev_t *const d = &s_d[i];
    if (d->tried && now - d->try_ms < SENS_RETRY_MS) return;
    d->try_ms = now;
    s_b.reset();
    if (configure(i) == 0) {
        d->info.ok = 1u;
        d->info.starts++;
        d->errs = 0u;
        d->sample_ms = now;
    }
    d->tried = 1u;
}

static void take_sample(unsigned i, uint32_t now)
{
    dev_t *const d = &s_d[i];
    imu_event_t e;
    const int32_t st = poll(i, &e);
    if (st < 0) { d->info.errors++; d->errs++; }
    else        d->errs = 0u;
    if (st > 0) {
        d->info.samples++;
        memcpy(d->info.v, e.v, sizeof d->info.v);
        d->sample_ms = now;
        put(d, &e, now);
    }
    if (d->errs >= SENS_ERR_LIMIT || now - d->sample_ms > SENS_SILENT_MS) d->info.ok = 0u;
}

void sens_init(const sens_bus_t *bus)
{
    s_b = *bus;
    memset(s_d, 0, sizeof s_d);
}

void sens_step(uint32_t now)
{
    for (unsigned i = 0; i < SENS_N; ++i) {
        if (s_d[i].info.ok) take_sample(i, now);
        else                try_start(i, now);
    }
}

uint8_t sens_tried(void) { return (uint8_t)(s_d[SENS_BARO].tried && s_d[SENS_MAG].tried); }

void sens_info(unsigned i, sens_info_t *out) { *out = s_d[i < SENS_N ? i : 0u].info; }

size_t sens_take(uint32_t now, imu_event_t *ev, size_t cap)
{
    size_t k = 0u;
    for (unsigned i = 0; i < SENS_N && k < cap; ++i) {
        slot_t *const o = &s_d[i].out;
        const uint32_t n = o->n;
        if (n == o->taken) continue;
        SPSC_BARRIER();
        o->taken = n;
        if (now - o->ms[n & 1u] <= SENS_OLD_MS) ev[k++] = o->ev[n & 1u];
    }
    return k;
}
