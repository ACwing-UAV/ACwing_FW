/**
 * @file  test_qwiic.c
 * @brief app/qwiic.c under app/ext_sens.c of App/, with the real drivers: devices on either port, supply, short circuit, hung
 *        bus, cables pulled out and moved.
 */
#include "qwiic.h"
#include "proto_v2.h"
#include "teseo_model.h"
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ four devices, two ports */
typedef struct { uint8_t addr; int port; uint8_t r[0x200]; uint32_t next_ms, resets; } model_t;      /* port -1: not connected */
static model_t s_m[QW_DEVS];
static struct { uint8_t on, shorted, pg_broken, hung; uint32_t switched_on, resets, calls_off; } s_p[QW_PORTS];
static uint32_t s_ms, s_slept, s_rom_frames;
static uint8_t  s_rom_port;

static void defaults(unsigned i)
{
    model_t *const m = &s_m[i];
    memset(m->r, 0, sizeof m->r);
    m->next_ms = 0u;
    if (i == QW_TOF)  { m->r[0xE5] = 1; m->r[0x10F] = 0xEA; m->r[0x110] = 0xCC; m->r[0x30] = 1; m->r[0xDF] = 0x40; }
    if (i == QW_FLOW) { m->r[0] = 0xF1; m->r[1] = 0x10; m->r[2] = 0x01; m->r[8] = 90; }
    if (i == QW_MAG)  { m->r[0x4F] = 0x40; }
}
static model_t *at(uint8_t port, uint8_t addr)
{
    if (!s_p[port].on) { s_p[port].calls_off++; return NULL; }
    if (s_p[port].shorted || s_p[port].hung) return NULL;
    for (unsigned i = 0; i < QW_DEVS; ++i) if (s_m[i].port == port && s_m[i].addr == addr) return &s_m[i];
    return NULL;
}
static void measure(model_t *m)
{
    if (s_ms < m->next_ms) return;
    if (m == &s_m[QW_TOF] && m->r[0x87] == 0x40) { m->r[0x31] = 1; m->r[0x89] = 9; m->r[0x96] = 1200u >> 8; m->r[0x97] = 1200u & 0xFF; m->next_ms = s_ms + 33u; }
    if (m == &s_m[QW_FLOW]) { m->r[2] = 0x03; m->r[4] = 5; m->r[0x0B] = 100; m->next_ms = s_ms + 10u; }
    if (m == &s_m[QW_MAG] && m->r[0x60] == 0x88) { m->r[0x67] = 0x08; m->r[0x68] = 100; m->next_ms = s_ms + 20u; }
}
static int32_t rd(uint8_t p, uint8_t a, uint16_t reg, uint8_t size, uint8_t *d, uint16_t n)
{
    model_t *const m = at(p, a);
    if (!m) return -1;
    if (m == &s_m[QW_FLOW_ROM]) { CHECK(size == 0u && n == 1u, "one answer"); d[0] = 0x1Fu; return 0; }
    if (m == &s_m[QW_TESEO]) { CHECK(size == 0u, "no register number"); tm_advance(s_ms); return tm_recv(d, n); }
    CHECK(size == (m == &s_m[QW_TOF] ? 2u : 1u), "size of the register number");
    measure(m);
    memcpy(d, &m->r[reg], n);
    if (m == &s_m[QW_FLOW] && reg == 2u) m->r[2] = 0x01;
    if (m == &s_m[QW_MAG] && reg == 0x67u) m->r[0x67] = 0;
    return 0;
}
static int32_t wr(uint8_t p, uint8_t a, uint16_t reg, uint8_t size, const uint8_t *d, uint16_t n)
{
    model_t *const m = at(p, a);
    if (!m) return -1;
    CHECK(size == (m == &s_m[QW_TOF] ? 2u : 1u), "size of the register number");
    if (m == &s_m[QW_FLOW_ROM]) { s_rom_frames++; s_rom_port = p; return 0; }
    if (m == &s_m[QW_TESEO]) {
        uint8_t b[64] = { (uint8_t)reg };
        memcpy(b + 1, d, n);
        return tm_send(b, (uint16_t)(n + 1u));
    }
    if (m == &s_m[QW_MAG] && reg == 0x60u && (d[0] & 0x20u)) { defaults(QW_MAG); return 0; }
    memcpy(&m->r[reg], d, n);
    if (m == &s_m[QW_TOF] && reg == 0x86u) m->r[0x31] = 0;
    return 0;
}
static int32_t ping(uint8_t p, uint8_t a) { return at(p, a) ? 0 : -1; }
static void reset(uint8_t p) { CHECK(s_p[p].on, "reset of port %u without supply", p); s_p[p].resets++; s_p[p].hung = 0; }
static void power(uint8_t p, uint8_t on)
{
    if (on && !s_p[p].on) {
        s_p[p].switched_on++;
        for (unsigned i = 0; i < QW_DEVS; ++i) if (s_m[i].port == p) defaults(i);
    }
    s_p[p].on = on;
}
static uint8_t good(uint8_t p) { return (uint8_t)(s_p[p].on && !s_p[p].shorted && !s_p[p].pg_broken); }
static void delay(uint32_t ms) { s_ms += ms; s_slept += ms; }

static uint32_t s_n[4];                 /* samples by kind */
static uint16_t s_mm;
static void run(uint32_t ms)
{
    const uint32_t end = s_ms + ms;
    memset(s_n, 0, sizeof s_n);
    while (s_ms < end) {
        ext_sample_t s;
        ext_step(s_ms);
        while (ext_take(&s)) { s_n[s.kind]++; if (s.kind == EXT_TOF) s_mm = s.tof_mm; }
        s_ms += EXT_PERIOD_MS;
    }
}
static uint8_t s_low;
static uint8_t battery_low(void) { return s_low; }
static void set_up(int tof, int flow, int mag)
{
    static const qw_hw_t hw = { rd, wr, ping, reset, power, good, delay, battery_low };
    static const uint8_t a[QW_DEVS] = { [QW_TOF] = 0x29, [QW_FLOW] = 0x3B, [QW_GNSS] = 0x42, [QW_TESEO] = 0x3A, [QW_MAG] = 0x1E, [QW_FLOW_ROM] = 0x64 };
    const int port[QW_DEVS] = { [QW_TOF] = tof, [QW_FLOW] = flow, [QW_GNSS] = -1, [QW_TESEO] = -1, [QW_MAG] = mag, [QW_FLOW_ROM] = -1 };
    ext_buses_t b = { 0 };
    memset(s_p, 0, sizeof s_p);
    for (unsigned i = 0; i < QW_DEVS; ++i) { s_m[i].addr = a[i]; s_m[i].port = port[i]; defaults(i); }
    s_ms = 1000u;
    s_low = 0u;
    qw_init(&hw, &b);
    ext_init(&b);
}
static qw_info_t info(void) { qw_info_t i; qw_info(&i); return i; }

/* ------------------------------------------------------------ */
static void test_any_port(void)
{
    for (int k = 0; k < 8; ++k) {
        const int tof = k & 1, flow = (k >> 1) & 1, mag = (k >> 2) & 1;
        set_up(tof, flow, mag);
        CHECK(!s_p[0].on && !s_p[1].on, "off before the task");
        run(1000u);
        const qw_info_t i = info();
        CHECK(ext_sensors() == (PV2_S_TOF | PV2_S_FLOW | PV2_S_MAG_GPS), "case %d: %04x", k, ext_sensors());
        CHECK(i.port[QW_TOF] == tof && i.port[QW_FLOW] == flow && i.port[QW_MAG] == mag && i.port[QW_GNSS] == QW_NO_PORT, "case %d", k);
        CHECK(s_n[EXT_TOF] >= 22u && s_n[EXT_FLOW] >= 85u && s_n[EXT_MAG] >= 40u && s_mm == 1200u,
              "case %d: %u %u %u", k, (unsigned)s_n[EXT_TOF], (unsigned)s_n[EXT_FLOW], (unsigned)s_n[EXT_MAG]);
        CHECK(ext_errors() == 0u && i.faults[0] == 0u && i.faults[1] == 0u, "no errors");
    }
}

/* what is missing costs nothing: the others are read all the time */
static void test_missing(void)
{
    set_up(-1, 0, 0);
    run(1000u);
    s_slept = 0u;
    run(10000u);
    CHECK(ext_sensors() == (PV2_S_FLOW | PV2_S_MAG_GPS) && s_n[EXT_FLOW] >= 995u, "%u flow frames", (unsigned)s_n[EXT_FLOW]);
    CHECK(s_slept == 0u, "waited %u ms for a ToF that is not there", (unsigned)s_slept);
    s_m[QW_TOF].port = 1;
    run(1300u);
    CHECK((ext_sensors() & PV2_S_TOF) && info().port[QW_TOF] == 1u, "connected later");
}

static void test_moved(void)
{
    set_up(0, 0, 1);
    run(1000u);
    s_m[QW_TOF].port = s_m[QW_FLOW].port = -1;                  /* the cable of the Flow board */
    run(1000u);
    CHECK(ext_sensors() == PV2_S_MAG_GPS && s_n[EXT_MAG] > 40u, "lost, the compass goes on: %04x", ext_sensors());
    s_m[QW_TOF].port = s_m[QW_FLOW].port = 0; defaults(QW_TOF);
    run(1300u);
    CHECK(ext_sensors() == (PV2_S_TOF | PV2_S_FLOW | PV2_S_MAG_GPS), "back within 1.3 s: %04x", ext_sensors());
    s_m[QW_TOF].port = s_m[QW_FLOW].port = 1; defaults(QW_TOF);
    run(2500u);
    const qw_info_t i = info();
    CHECK((ext_sensors() & PV2_S_TOF) && i.port[QW_TOF] == 1u && i.port[QW_FLOW] == 1u, "on the other port");
}

static void test_hung(void)
{
    set_up(0, 0, 1);
    run(1000u);
    s_p[0].hung = 1;
    run(2000u);
    CHECK((ext_sensors() & (PV2_S_TOF | PV2_S_FLOW)) == (PV2_S_TOF | PV2_S_FLOW) && s_p[0].hung == 0, "a hung bus is freed");
    CHECK(s_n[EXT_MAG] > 80u, "the other port goes on: %u", (unsigned)s_n[EXT_MAG]);
}

/* supply lost for a moment: they answer again, but they do not measure until they are configured */
static void test_supply_dip(void)
{
    set_up(0, 0, 1);
    run(1000u);
    defaults(QW_TOF); defaults(QW_MAG);
    run(1000u);
    CHECK(!(ext_sensors() & (PV2_S_TOF | PV2_S_MAG_GPS)), "silent sensors are lost: %04x", ext_sensors());
    run(1200u);
    CHECK((ext_sensors() & PV2_S_TOF) && (ext_sensors() & PV2_S_MAG_GPS) && s_n[EXT_TOF] > 5u && s_n[EXT_MAG] > 5u, "configured again");
}

static void test_short(void)
{
    set_up(0, 0, 1);
    s_p[1].shorted = 1;
    run(20000u);
    qw_info_t i = info();
    CHECK(i.faults[1] >= 3u && i.faults[1] <= 4u && i.faults[0] == 0u, "one attempt every 6 s: %u", (unsigned)i.faults[1]);
    CHECK((ext_sensors() & PV2_S_TOF) && s_n[EXT_FLOW] > 1950u, "the other port works: %u", (unsigned)s_n[EXT_FLOW]);
    CHECK(s_p[1].calls_off == 0u, "nothing is called on a port without supply");
    s_p[1].shorted = 0;
    run(7000u);
    i = info();
    CHECK(i.on[1] && (ext_sensors() & PV2_S_MAG_GPS), "repaired");
}

/* a broken power good signal must not take the ToF away */
static void test_power_good_broken(void)
{
    set_up(0, 0, -1);
    s_p[0].pg_broken = 1;
    run(10000u);
    CHECK(info().faults[0] == 0u && s_p[0].switched_on == 1u && (ext_sensors() & PV2_S_TOF), "the port stays on");
}

/* the receiver of the GPS rev C: configured on one port, then its cable goes to the other one */
static void test_teseo(void)
{
    ext_gnss_t g;
    set_up(0, 0, 1);
    tm_factory();
    s_m[QW_TESEO].port = 1;
    run(8000u);
    qw_info_t i = info();
    CHECK((ext_sensors() & PV2_S_GNSS) && i.port[QW_TESEO] == 1u && i.port[QW_GNSS] == QW_NO_PORT && g_tm.saves == 1u, "found and configured: %04x", ext_sensors());
    CHECK(ext_gnss_read(&g) && gnss_pvt_usable(&g.pvt) && !g.pvt.no_vel_d && s_n[EXT_FLOW] >= 790u, "position; the others go on: %u", (unsigned)s_n[EXT_FLOW]);
    s_m[QW_TESEO].port = 0;
    run(6000u);
    i = info();
    CHECK((ext_sensors() & PV2_S_GNSS) && i.port[QW_TESEO] == 0u && g_tm.saves == 1u, "on the other port, not written again");
}

/* a flow board in its bootloader, on port B: called there, and the other devices are read all the time */
static uint8_t still(void) { return 1u; }
static void test_flow_rom(void)
{
    static uint8_t img[1024];
    static const flow_image_t fi = { img, sizeof img };
    static const qw_hw_t hw = { rd, wr, ping, reset, power, good, delay, NULL };
    ext_buses_t b = { 0 };
    memcpy(img + FLOW_IMAGE_ID, "ACWF\1\1", 6);
    set_up(0, -1, 0);
    s_m[QW_FLOW_ROM].port = 1;
    qw_init(&hw, &b);
    b.flow_img = &fi;
    b.still = still;
    ext_init(&b);
    s_rom_frames = 0u;
    run(1000u);
    CHECK(info().port[QW_FLOW_ROM] == 1u && s_rom_frames > 2u && s_rom_port == 1u, "%u frames", (unsigned)s_rom_frames);
    CHECK(s_n[EXT_TOF] >= 22u && s_n[EXT_MAG] >= 40u, "%u %u", (unsigned)s_n[EXT_TOF], (unsigned)s_n[EXT_MAG]);
}

/* battery low: only a port where nothing was ever found goes off */
static void test_battery_low(void)
{
    set_up(0, 0, -1);
    run(20000u);
    CHECK(info().on[0] && info().on[1], "battery good: both on");
    s_low = 1u;
    run(1000u);
    qw_info_t i = info();
    CHECK(i.on[0] && !i.on[1] && i.saving[1] && !s_p[1].on, "the empty port is off");
    CHECK(s_n[EXT_FLOW] >= 95u && (ext_sensors() & PV2_S_TOF), "the devices go on: %u", (unsigned)s_n[EXT_FLOW]);
    s_p[1].calls_off = 0u;
    s_m[QW_TOF].port = s_m[QW_FLOW].port = -1;                          /* the cable moves in flight */
    run(10000u);
    i = info();
    CHECK(i.on[0] && !i.saving[0] && ext_sensors() == 0u, "a port that had a device stays on while it is silent");
    CHECK(s_p[1].calls_off == 0u && i.faults[0] == 0u && i.faults[1] == 0u, "nothing is called on the port that is off; not a fault");
    s_m[QW_TOF].port = s_m[QW_FLOW].port = 0; defaults(QW_TOF);
    run(1300u);
    CHECK((ext_sensors() & PV2_S_TOF) && (ext_sensors() & PV2_S_FLOW), "and it comes back");
    s_low = 0u;
    run(1500u);
    CHECK(info().on[1] && !info().saving[1], "battery good again: on");
}

/* everything on one port: no more searches, and the empty one goes off all the same */
static void test_battery_low_all_found(void)
{
    set_up(0, 0, 0);
    s_m[QW_TESEO].port = 0;
    tm_factory();
    run(10000u);
    CHECK(ext_sensors() == (PV2_S_TOF | PV2_S_FLOW | PV2_S_MAG_GPS | PV2_S_GNSS), "%04x", ext_sensors());
    s_low = 1u;
    run(100u);
    CHECK(info().on[0] && !info().on[1], "off");
    s_low = 0u;
    run(100u);
    CHECK(info().on[1], "on");
}

/* low already at the start: a device that starts slowly is still found */
static void test_battery_low_at_start(void)
{
    set_up(0, -1, -1);
    s_low = 1u;
    run(3000u);
    CHECK(info().on[1], "still learning");
    s_m[QW_MAG].port = 1; defaults(QW_MAG);
    run(10000u);
    CHECK(info().on[1] && (ext_sensors() & PV2_S_MAG_GPS), "found after 3 s, and it stays");
}

/* a port in short circuit, then the battery low: its faults do not switch it on again */
static void test_battery_low_shorted(void)
{
    set_up(0, 0, -1);
    s_p[1].shorted = 1;
    run(12000u);
    s_low = 1u;
    run(20000u);
    CHECK(s_n[EXT_FLOW] > 1950u && (ext_sensors() & PV2_S_TOF), "the other port works");
    CHECK(info().faults[0] == 0u, "no fault there");
}

int main(void)
{
    test_any_port();
    test_missing();
    test_moved();
    test_hung();
    test_supply_dip();
    test_short();
    test_power_good_broken();
    test_teseo();
    test_flow_rom();
    test_battery_low();
    test_battery_low_all_found();
    test_battery_low_at_start();
    test_battery_low_shorted();
    printf("qwiic: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
