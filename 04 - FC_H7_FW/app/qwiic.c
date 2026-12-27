/**
 * @file  qwiic.c
 */
#include "qwiic.h"
#include "flow_bridge.h"
#include "iis2mdc.h"
#include "m10.h"
#include "proto_v2.h"
#include "teseo.h"
#include <string.h>

typedef struct { uint8_t addr, port; uint16_t bit; } dev_t;

static qw_hw_t  s_hw;
static dev_t    s_dev[QW_DEVS];
static uint8_t  s_on[QW_PORTS], s_wait[QW_PORTS];           /* s_wait: searches left with the supply off */
static uint32_t s_faults[QW_PORTS];
static uint8_t  s_seen[QW_PORTS], s_saving[QW_PORTS];       /* a device was found here; off because of the battery */
static uint32_t s_steps[QW_PORTS];                          /* since it was switched on */

/* ------------------------------------------------------------ registers of a device */
static int32_t rd(const void *h, uint16_t reg, uint8_t size, uint8_t *d, uint16_t n)
{
    const dev_t *const v = h;
    return v->port == QW_NO_PORT || !s_on[v->port] ? -1 : s_hw.read(v->port, v->addr, reg, size, d, n);
}
static int32_t wr(const void *h, uint16_t reg, uint8_t size, const uint8_t *d, uint16_t n)
{
    const dev_t *const v = h;
    return v->port == QW_NO_PORT || !s_on[v->port] ? -1 : s_hw.write(v->port, v->addr, reg, size, d, n);
}
static int32_t rd8(void *h, uint8_t reg, uint8_t *d, uint16_t n)         { return rd(h, reg, 1u, d, n); }
static int32_t wr8(void *h, uint8_t reg, const uint8_t *d, uint16_t n)   { return wr(h, reg, 1u, d, n); }
static int32_t recv(void *h, uint8_t *d, uint16_t n)                     { return rd(h, 0u, 0u, d, n); }
static int32_t rd16(void *h, uint16_t reg, uint8_t *d, uint16_t n)       { return rd(h, reg, 2u, d, n); }
static int32_t wr16(void *h, uint16_t reg, const uint8_t *d, uint16_t n) { return wr(h, reg, 2u, d, n); }

/* ------------------------------------------------------------ supply */
static void set_power(uint8_t port, uint8_t on)
{
    s_hw.power(port, on);
    s_on[port] = on;
    s_steps[port] = 0u;
}

static uint8_t unused(uint8_t port) { return (uint8_t)(!s_seen[port] && s_steps[port] >= QW_LEARN_MS / EXT_PERIOD_MS); }

static void save_port(uint8_t port, uint8_t battery_low)
{
    if (s_on[port]) s_steps[port]++;
    if (battery_low && s_on[port] && unused(port)) {
        set_power(port, 0u);
        s_saving[port] = 1u;
    } else if (!battery_low && s_saving[port]) {
        s_saving[port] = 0u;
        set_power(port, 1u);
    }
}

static void service(void)
{
    const uint8_t low = (uint8_t)(s_hw.supply_short && s_hw.supply_short());
    for (uint8_t p = 0; p < QW_PORTS; ++p) save_port(p, low);
}

/* ------------------------------------------------------------ search */
static void switch_on(void)
{
    uint8_t any = 0u;
    for (uint8_t p = 0; p < QW_PORTS; ++p) {
        if (s_on[p] || s_saving[p]) continue;
        if (s_wait[p]) { s_wait[p]--; continue; }
        set_power(p, 1u);
        any = 1u;
    }
    if (any) s_hw.delay_ms(QW_START_MS);
}

static uint8_t answers(uint8_t port, const dev_t *d)
{
    return (uint8_t)(port != QW_NO_PORT && s_on[port] && s_hw.ping(port, d->addr) == 0);
}

/* the port where it was comes first. No answer: it stays there, because one missed call is not a device that left */
static uint8_t locate(dev_t *d)
{
    if (answers(d->port, d)) return 1u;
    for (uint8_t p = 0; p < QW_PORTS; ++p) {
        if (p == d->port || !answers(p, d)) continue;
        d->port = p;
        return 1u;
    }
    return 0u;
}

static void switch_off_if_shorted(uint8_t port, uint8_t used)
{
    if (!s_on[port] || used || s_hw.power_good(port)) return;
    set_power(port, 0u);
    s_wait[port] = QW_OFF_ROUNDS;
    s_faults[port]++;
}

static uint16_t find(void)
{
    uint16_t found = 0u;
    uint8_t used[QW_PORTS] = { 0u };
    switch_on();
    for (uint8_t p = 0; p < QW_PORTS; ++p) if (s_on[p]) s_hw.reset(p);
    for (unsigned i = 0; i < QW_DEVS; ++i) {
        if (!locate(&s_dev[i])) continue;
        found |= s_dev[i].bit;
        used[s_dev[i].port] = s_seen[s_dev[i].port] = 1u;
    }
    for (uint8_t p = 0; p < QW_PORTS; ++p) switch_off_if_shorted(p, used[p]);
    return found;
}

void qw_init(const qw_hw_t *hw, ext_buses_t *b)
{
    static const dev_t k[QW_DEVS] = {
        [QW_TOF]  = { VL53L1X_ADDR_7BIT,     QW_NO_PORT, PV2_S_TOF },
        [QW_FLOW] = { FLOW_BRIDGE_ADDR_7BIT, QW_NO_PORT, PV2_S_FLOW },
        [QW_GNSS] = { M10_ADDR_7BIT,         QW_NO_PORT, PV2_S_GNSS },
        [QW_TESEO] = { TESEO_ADDR_7BIT,      QW_NO_PORT, PV2_S_GNSS },
        [QW_MAG]  = { IIS2MDC_ADDR_7BIT,     QW_NO_PORT, PV2_S_MAG_GPS },
        [QW_FLOW_ROM] = { FLOW_ROM_ADDR_7BIT, QW_NO_PORT, EXT_S_FLOW_ROM },
    };
    s_hw = *hw;
    memcpy(s_dev, k, sizeof s_dev);
    memset(s_on, 0, sizeof s_on);
    memset(s_wait, 0, sizeof s_wait);
    memset(s_faults, 0, sizeof s_faults);
    memset(s_seen, 0, sizeof s_seen);
    memset(s_saving, 0, sizeof s_saving);
    memset(s_steps, 0, sizeof s_steps);
    b->tof  = (vl53_bus_t){ .write = wr16, .read = rd16, .delay_ms = hw->delay_ms, .handle = &s_dev[QW_TOF] };
    b->flow = (sensor_bus_t){ .write = wr8, .read = rd8, .delay_ms = hw->delay_ms, .handle = &s_dev[QW_FLOW] };
    b->gnss = b->teseo = b->mag = b->flow;
    b->gnss.handle = &s_dev[QW_GNSS];
    b->teseo.handle = &s_dev[QW_TESEO];
    b->teseo.recv = recv;
    b->mag.handle = &s_dev[QW_MAG];
    b->flow_rom = b->flow;
    b->flow_rom.handle = &s_dev[QW_FLOW_ROM];
    b->flow_rom.recv = recv;
    b->find = find;
    b->service = service;
}

void qw_info(qw_info_t *out)
{
    for (unsigned p = 0; p < QW_PORTS; ++p) { out->on[p] = s_on[p]; out->saving[p] = s_saving[p]; out->faults[p] = s_faults[p]; }
    for (unsigned i = 0; i < QW_DEVS; ++i) out->port[i] = s_dev[i].port;
}
