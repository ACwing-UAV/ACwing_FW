/**
 * @file  test_teseo.c
 * @brief drivers/teseo and app/gnss_rx.c: text, solutions, configuration of the module, faults. The module is teseo_model.c.
 */
#include "ext_sens.h"
#include "gnss_nav.h"
#include "gnss_rx.h"
#include "nmea.h"
#include "proto_v2.h"
#include "teseo.h"
#include "teseo_model.h"
#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static int feed(nmea_t *p, const char *s) { int n = 0; while (*s) n += nmea_byte(p, (uint8_t)*s++); return n; }

/* ------------------------------------------------------------ text */
static void test_sentence(void)
{
    nmea_t p = { 0 };
    /* example of UM3009 */
    CHECK(feed(&p, "$PSTMKFCOV,8.7,50.9,25.4,150.7,0.4,0.1,0.0,0.2*49\r\n") == 1 && p.bad == 0u, "good sentence");
    CHECK(nmea_is(p.s, "PSTMKFCOV") && !nmea_is(p.s, "PSTMKFCO") && !nmea_is(p.s, "PSTMKFCOVX"), "whole name");
    CHECK(feed(&p, "$PSTMKFCOV,8.8,50.9,25.4,150.7,0.4,0.1,0.0,0.2*49\r\n") == 0 && p.bad == 1u, "wrong checksum");
    CHECK(feed(&p, "$PSTMSAVE$PSTMSAVEPAROK*5C\r\n") == 1 && nmea_is(p.s, "PSTMSAVEPAROK"), "a new $ starts again");
    CHECK(feed(&p, "$GPGGA*5Z$GPGGA\x01*56\r\n") == 0, "not hexadecimal, not text");
    CHECK(feed(&p, "*56\r\nGPGGA*56\r\n") == 0, "no $");
    char l[200] = "$";
    memset(l + 1, 'A', 129); strcpy(l + 130, "*41\r\n");
    CHECK(feed(&p, l) == 0, "too long");
    memset(l + 1, 'A', 128); strcpy(l + 129, "*00\r\n");
    CHECK(feed(&p, l) == 1 && strlen(p.s) == 128u, "the longest");
    CHECK(feed(&p, "$PSTMSAVEPAROK*5c\r\n") == 1, "small letters");
}

static int32_t n3(const char *f, uint8_t d) { int32_t v = -999; return nmea_num(f, d, &v) == 0 ? v : -999; }
static void test_numbers(void)
{
    CHECK(n3("12.3456,", 3) == 12346 && n3("12.3454", 3) == 12345 && n3("-0.612", 3) == -612 && n3("+7", 2) == 700, "decimals");
    CHECK(n3("0.9996", 3) == 1000 && n3("-0.0005", 3) == -1 && n3("00012", 0) == 12 && n3(".5", 1) == 5, "rounding");
    CHECK(n3("2.000000E-01", 3) == 200 && n3("1.0e+00", 3) == 1000 && n3("2E1", 0) == 20, "exponents");
    CHECK(n3("", 3) == -999 && n3(",", 3) == -999 && n3("-", 3) == -999 && n3(".", 3) == -999 && n3("1.2.3", 3) == -999 && n3("12a", 0) == -999 &&
          n3("1E", 0) == -999 && n3("1Ex", 0) == -999 && n3("1E999", 0) == -999 && n3("1E-9", 3) == -999, "not numbers");
    CHECK(n3("2147483647", 0) == 2147483647 && n3("2147483648", 0) == -999 && n3("2147483.648", 3) == -999 && n3("18446744073709551617", 0) == -999 &&
          n3("214748365", 1) == -999 && n3("9", 200) == -999, "32 bits");
    uint32_t h = 7;
    CHECK(nmea_hex("0x1F,", &h) == 0 && h == 0x1Fu && nmea_hex("DEADbeef", &h) == 0 && h == 0xDEADBEEFu, "hexadecimal");
    CHECK(nmea_hex("", &h) && nmea_hex("0x", &h) && nmea_hex("12G", &h) && nmea_hex("123456789", &h) && h == 0xDEADBEEFu, "not hexadecimal");
    CHECK(!strcmp(nmea_field("A,B,,D", 3), "D") && nmea_field("A,B,,D", 2)[0] == ',' && nmea_field("A,B", 9)[0] == '\0', "fields");
    char o[20];
    CHECK(nmea_command("PSTMSAVEPAR", o, sizeof o) == 17u && !memcmp(o, "$PSTMSAVEPAR*58\r\n", 17), "command");
    CHECK(nmea_command("PSTMSAVEPAR", o, 17u) == 17u && nmea_command("PSTMSAVEPAR", o, 16u) == 0u && nmea_command("", o, 5u) == 0u, "room");
}

/* ------------------------------------------------------------ solutions */
static teseo_pvt_t s_t;
static gnss_pvt_t  s_v;
static int say(const char *s) { return teseo_pvt_sentence(&s_t, s, &s_v); }
#define GGA(t) "GNGGA," t ",4527.85266,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,"
#define RMC(t) "GNRMC," t ",A,4527.85266,N,00911.51898,E,1.94384,90.0,261226,,,A"
#define RAW(t) "PSTMPVRAW," t ",4527.85266,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,-0.612,0.123,0.634,2.3,3.4"

static void test_solution(void)
{
    teseo_pvt_reset(&s_t);
    CHECK(!say("GNGSA,A,3,02,05,07,13,,,,,,,,,1.6,0.8,1.4,1") && !say("PSTMKFCOV,2.5,3.0,3.3,16.0,0.3,0.1,0.1,0.1"), "these make no solution");
    CHECK(!say(GGA("235959.800")) && say(RMC("235959.800")) == 1, "two are enough at the start");
    CHECK(s_v.no_vel_d == 1u && s_v.vel_ned_mms[0] == 0 && abs(s_v.vel_ned_mms[1] - 1000) <= 1 && s_v.vel_ned_mms[2] == 0, "speed and course: %d %d", (int)s_v.vel_ned_mms[0], (int)s_v.vel_ned_mms[1]);
    CHECK(abs(s_v.lat_e7 - 454642110) <= 1 && abs(s_v.lon_e7 - 91919830) <= 1 && s_v.h_msl_mm == 121300 && s_v.h_ellips_mm == 168800, "position %d %d", (int)s_v.lat_e7, (int)s_v.lon_e7);
    CHECK(s_v.fix_type == GNSS_FIX_3D && s_v.flags == 1u && s_v.num_sv == 12u && s_v.pdop_x100 == 160u && gnss_pvt_usable(&s_v), "fix");
    CHECK(s_v.h_acc_mm == 2500u && s_v.v_acc_mm == 4000u && s_v.s_acc_mms == 300u, "accuracy %u", (unsigned)s_v.v_acc_mm);
    CHECK(s_v.year == 2026 && s_v.month == 12 && s_v.day == 26 && s_v.hour == 23 && s_v.min == 59 && s_v.sec == 59 && s_v.valid == 3u && s_v.itow_ms == 86399800u, "time");
    CHECK(!say(RAW("235959.800")), "its raw one comes late");

    /* from now on it is waited for, in any order */
    CHECK(!say(GGA("000000.000")) && !say(RMC("000000.000")) && say(RAW("000000.000")) == 1, "raw last");
    CHECK(s_v.no_vel_d == 0u && s_v.vel_ned_mms[0] == -612 && s_v.vel_ned_mms[1] == 123 && s_v.vel_ned_mms[2] == -634 && s_v.itow_ms == 0u, "NED, down is minus");
    CHECK(!say(RAW("000000.200")) && !say(RMC("000000.200")) && say(GGA("000000.200")) == 1 && !s_v.no_vel_d, "raw first");
    /* one missing: with the next one, without the vertical velocity */
    CHECK(!say(GGA("000000.400")) && !say(RMC("000000.400")) && say(GGA("000000.600")) == 1 && s_v.itow_ms == 400u && s_v.no_vel_d, "one raw missing");
    CHECK(!say(RMC("000000.600")) && say(RAW("000000.600")) == 1 && !s_v.no_vel_d && s_v.itow_ms == 600u, "and it is back");
    /* no more raw: after TESEO_KEEP it is not waited for */
    int late = 0;
    CHECK(!say(GGA("000001.000")) && !say(RMC("000001.000")), "waits");
    late += say(GGA("000002.000")); (void)say(RMC("000002.000")); late += say(GGA("000003.000"));
    const int at_once = say(RMC("000003.000"));
    CHECK(late == 2 && at_once == 1 && s_v.itow_ms == 3000u, "raw given up: %d %d", late, at_once);
    /* without a fix the raw one is there, empty: nothing waits for it */
#define EMPTY_GGA(t) "GNGGA," t ",,,,,0,00,99.0,,M,,M,,"
#define EMPTY_RMC(t) "GNRMC," t ",V,,,,,,,261226,,,N"
    (void)say("PSTMPVRAW,000003.500,,,,,0,00,99.0,,M,,M,,,,99.0,99.0");
    CHECK(!say(EMPTY_RMC("000003.600")) && !say(EMPTY_GGA("000003.600")) && say("PSTMPVRAW,000003.600,,,,,0,00,99.0,,M,,M,,,,99.0,99.0") == 1 &&
          s_v.fix_type == GNSS_FIX_NONE && s_v.no_vel_d, "no fix, at once");
    /* no time, and the raw one lost: the next GGA closes it */
    CHECK(!say(EMPTY_GGA("")) && !say(EMPTY_RMC("")) && say(EMPTY_GGA("")) == 1 && s_v.valid == 0u, "no time");
    teseo_pvt_reset(&s_t);
    /* RMC lost: this solution is not whole */
    CHECK(!say(GGA("000004.000")) && !say(GGA("000005.000")) && say(RMC("000005.000")) == 1 && s_v.itow_ms == 5000u, "half a solution is dropped");
}

/* without a new GSA the fix is no longer 3D: nothing navigates on it */
static void test_old_parts(void)
{
    teseo_pvt_reset(&s_t);
    (void)say(GGA("120000.000")); CHECK(say(RMC("120000.000")) == 1 && s_v.fix_type == GNSS_FIX_2D && !gnss_pvt_usable(&s_v) && s_v.pdop_x100 == 0xFFFFu &&
          s_v.h_acc_mm == GNSS_ACC_UNKNOWN && s_v.v_acc_mm == GNSS_ACC_UNKNOWN && s_v.s_acc_mms == GNSS_ACC_UNKNOWN, "no GSA, no KFCOV");
    (void)say("GPGSA,A,3,02,05,07,13,,,,,,,,,1.6,0.8,1.4"); (void)say("PSTMKFCOV,2.5,3.0,3.3,16.0,0.3,0.1,0.1,0.1");
    int good = 0, cov = 0;
    static const char *const t[] = { "120001.000", "120002.000", "120003.000", "120004.000", "120005.000" };
    for (int i = 0; i < 5; ++i) {
        char b[120];
        snprintf(b, sizeof b, "GNGGA,%s,4527.85266,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,", t[i]); (void)say(b);
        snprintf(b, sizeof b, "GNRMC,%s,A,4527.85266,N,00911.51898,E,1.9,90.0,261226,,,A", t[i]); (void)say(b);
        good += s_v.fix_type == GNSS_FIX_3D;
        cov += s_v.h_acc_mm == 2500u && s_v.v_acc_mm == 4000u;
    }
    CHECK(good == (int)TESEO_KEEP && cov == (int)TESEO_KEEP, "kept for %d and %d solutions", good, cov);
    (void)say("GNGSA,A,1,,,,,,,,,,,,,99.0,99.0,99.0,1");
    (void)say(GGA("120006.000")); (void)say(RMC("120006.000"));
    CHECK(s_v.fix_type == GNSS_FIX_2D, "GSA says no 3D");
}

static uint8_t fix_with(const char *gga, const char *rmc)
{
    teseo_pvt_reset(&s_t);
    (void)say("GNGSA,A,3,02,05,07,13,,,,,,,,,1.6,0.8,1.4,1");
    const int a = say(gga), b = say(rmc);
    CHECK(a + b == 1, "one solution: %s", gga);
    return (uint8_t)(gnss_pvt_usable(&s_v) ? 3u : s_v.fix_type != GNSS_FIX_NONE);
}
static void test_no_fix(void)
{
    CHECK(fix_with(GGA("120000.000"), RMC("120000.000")) == 3u, "the right one");
    CHECK(fix_with("GNGGA,120000.000,4527.85266,N,00911.51898,E,2,12,0.9,121.30,M,47.5,M,,", RMC("120000.000")) == 3u, "differential");
    CHECK(fix_with("GNGGA,120000.000,4527.85266,N,00911.51898,E,6,12,0.9,121.30,M,47.5,M,,", RMC("120000.000")) == 0u, "a guess is no fix");
    CHECK(fix_with("GNGGA,120000.000,,,,,0,00,99.0,,M,,M,,", "GNRMC,120000.000,V,,,,,,,261226,,,N") == 0u && s_v.invalid_llh, "no fix");
    CHECK(fix_with(GGA("120000.000"), "GNRMC,120000.000,V,4527.85266,N,00911.51898,E,1.9,90.0,261226,,,A") == 0u && s_v.valid == 3u, "RMC not valid");
    CHECK(fix_with("GNGGA,,,,,,0,00,99.0,,M,,M,,", "GNRMC,,V,,,,,,,,,,N") == 0u && s_v.valid == 0u, "no time");
    static const char *const bad[] = {
        "GNGGA,120000.000,9100.00000,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,", "GNGGA,120000.000,4560.00000,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,",
        "GNGGA,120000.000,4527.85266,X,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,", "GNGGA,120000.000,4527.85266,N,18000.10000,E,1,12,0.9,121.30,M,47.5,M,,",
        "GNGGA,120000.000,4527.85266,N,99911.51898,E,1,12,0.9,121.30,M,47.5,M,,", "GNGGA,120000.000,7,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,",
        "GNGGA,120000.000,4527.85266,N,00911.51898,E,1,12,0.9,,M,47.5,M,,", "GNGGA,120000.000,4527.85266,N,00911.51898,,1,12,0.9,121.30,M,47.5,M,," };
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i) CHECK(fix_with(bad[i], RMC("120000.000")) != 3u && s_v.invalid_llh, "bad position %u", i);
    CHECK(fix_with("GPGGA,120000.000,3351.00000,S,15112.60000,W,1,08,0.9,-3.20,M,20.0,M,,", RMC("120000.000")) == 3u && s_v.lat_e7 == -338500000 &&
          s_v.lon_e7 == -1512100000 && s_v.h_msl_mm == -3200, "south, west, under the sea: %d %d", (int)s_v.lat_e7, (int)s_v.lon_e7);
    static const char *const t[] = { "246000.000", "126000.000", "125961.000", "-1", "12000x" };
    for (unsigned i = 0; i < 5; ++i) {
        char g[120], r[120];
        snprintf(g, sizeof g, "GNGGA,%s,4527.85266,N,00911.51898,E,1,12,0.9,121.30,M,47.5,M,,", t[i]);
        snprintf(r, sizeof r, "GNRMC,%s,A,4527.85266,N,00911.51898,E,1.9,90.0,261226,,,A", t[i]);
        (void)fix_with(g, r);
        CHECK(s_v.valid == 0u, "bad time %u", i);
    }
}

/* ------------------------------------------------------------ the module */
static uint32_t s_no_read;
static int32_t t_recv(void *h, uint8_t *d, uint16_t n) { (void)h; CHECK(n == 16u, "blocks of 16"); return tm_recv(d, n); }
static int32_t t_wr(void *h, uint8_t first, const uint8_t *d, uint16_t n)
{
    uint8_t b[128];
    (void)h;
    b[0] = first; memcpy(b + 1, d, n);
    return tm_send(b, (uint16_t)(n + 1u));
}
static int32_t t_rd(void *h, uint8_t r, uint8_t *d, uint16_t n) { (void)h; (void)r; (void)d; (void)n; s_no_read++; return -1; }
static const sensor_bus_t k_bus = { .write = t_wr, .read = t_rd, .recv = t_recv };

static teseo_t    s_g;
static gnss_pvt_t s_p;
static uint32_t   s_ms, s_new;
static int32_t run(uint32_t ms)
{
    int32_t last = 0;
    s_new = 0u;
    for (const uint32_t end = s_ms + ms; s_ms < end; s_ms += 10u) {
        tm_advance(s_ms);
        last = teseo_poll(&s_g, s_ms, &s_p);
        s_new += last == TESEO_NEW_PVT;
        if (last == TESEO_E_LOST) return last;
    }
    return last;
}
static void begin(uint8_t may_save)
{
    s_ms = 0u;
    memset(&s_g, 0, sizeof s_g);
    CHECK(teseo_init(&s_g, &k_bus, 0u, may_save) == 0, "it answers");
}
static uint8_t same(const tm_cfg_t *a, const tm_cfg_t *b) { return (uint8_t)!memcmp(a, b, sizeof *a); }

static void test_configure(void)
{
    for (uint8_t form = 0; form < 2u; ++form) {
        tm_factory();
        g_tm.decimal_form = form;
        begin(1u);
        run(6000u);
        CHECK(s_g.state == TESEO_RUN && s_g.configured && same(&g_tm.flash, &TM_RIGHT) && same(&g_tm.used, &TM_RIGHT), "configured from the factory");
        CHECK(g_tm.saves == 1u && g_tm.restarts == 1u && g_tm.sets == 4u && g_tm.bad_commands == 0u, "%u saves, %u restarts, %u bad", (unsigned)g_tm.saves, (unsigned)g_tm.restarts, (unsigned)g_tm.bad_commands);
        run(4000u);
        CHECK(s_new == 20u, "5 a second: %u in 4 s", (unsigned)s_new);
        CHECK(gnss_pvt_usable(&s_p) && !s_p.no_vel_d && s_p.vel_ned_mms[0] == 1500 && s_p.vel_ned_mms[1] == -2000 && s_p.vel_ned_mms[2] == 700 &&
              abs(s_p.lat_e7 - g_tm.lat_e7) <= 1 && abs(s_p.lon_e7 - g_tm.lon_e7) <= 1 && s_p.num_sv == 17u, "the truth");
        CHECK(g_tm.dropped == 0u && s_g.rx.bad == 0u, "nothing lost");
        /* on again: already right, nothing is written */
        tm_power_cycle(s_ms);
        g_tm.saves = g_tm.sets = g_tm.restarts = 0u;
        s_ms += 1000u; tm_advance(s_ms);
        CHECK(teseo_init(&s_g, &k_bus, s_ms, 1u) == 0, "back");
        run(2000u);
        CHECK(s_g.configured && s_new >= 5u && !g_tm.saves && !g_tm.sets && !g_tm.restarts, "only read: %u solutions", (unsigned)s_new);
    }
}

/* one value wrong is enough */
static void test_each_value(void)
{
    for (int i = 0; i < 4; ++i) {
        tm_factory();
        g_tm.flash = TM_RIGHT;
        if (i == 0) g_tm.flash.low |= 0x80000u;
        if (i == 1) g_tm.flash.high = 0u;
        if (i == 2) g_tm.flash.app |= 0x8000u;
        if (i == 3) g_tm.flash.period_ms = 100u;
        tm_power_cycle(0u); g_tm.ready_ms = 0u;
        begin(1u);
        run(6000u);
        CHECK(s_g.configured && g_tm.saves == 1u && same(&g_tm.used, &TM_RIGHT), "value %d", i);
    }
}

/* the end of a sentence comes later than its beginning */
static uint8_t  s_piece[2][16];
static unsigned s_at;
static int32_t two_pieces(void *h, uint8_t *d, uint16_t n) { (void)h; if (s_at < 2u) memcpy(d, s_piece[s_at++], n); else memset(d, 0xFF, n); return 0; }
static void test_split(void)
{
    const sensor_bus_t bus = { .write = t_wr, .read = t_rd, .recv = two_pieces };
    memset(&s_g, 0, sizeof s_g);
    s_at = 2u;
    CHECK(teseo_init(&s_g, &bus, 0u, 0u) == 0, "it answers");
    memset(s_piece, 0xFF, sizeof s_piece);
    memcpy(s_piece[0], "$PSTMSAV", 8); memcpy(s_piece[1], "EPAR*58\r\n", 9);
    s_at = 0u;
    (void)teseo_poll(&s_g, 10u, &s_p); (void)teseo_poll(&s_g, 40u, &s_p);
    CHECK(s_at == 2u && !strcmp(s_g.rx.s, "PSTMSAVEPAR") && s_g.rx.bad == 0u && s_g.rx.state == 0u, "in two reads");
}

/* the time from the end of the text of a solution to the driver, and the load of the bus */
static void test_latency(void)
{
    tm_factory(); g_tm.flash = TM_RIGHT; tm_power_cycle(0u); s_ms = 1000u; tm_advance(s_ms);
    memset(&s_g, 0, sizeof s_g);
    CHECK(teseo_init(&s_g, &k_bus, s_ms, 1u) == 0, "it answers");
    run(2000u);
    uint32_t worst = 0u;
    g_tm.reads = 0u;
    const uint32_t t0 = s_ms;
    for (int i = 0; i < 1000; ++i, s_ms += 10u) {
        const uint32_t out = g_tm.next_ms - g_tm.used.period_ms;
        tm_advance(s_ms);
        if (teseo_poll(&s_g, s_ms, &s_p) == TESEO_NEW_PVT && s_ms - out > worst) worst = s_ms - out;
    }
    CHECK(worst <= 80u, "%u ms after the module", (unsigned)worst);
    CHECK(g_tm.reads * 1000u / (s_ms - t0) <= 260u, "%u reads a second", (unsigned)(g_tm.reads * 1000u / (s_ms - t0)));
}

static void test_in_flight(void)
{
    tm_factory();
    begin(0u);
    run(8000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && !g_tm.sets && !g_tm.saves && !g_tm.restarts, "never touched");
    CHECK(s_new >= 6u && gnss_pvt_usable(&s_p) && s_p.no_vel_d && s_p.vel_ned_mms[2] == 0, "one a second, no vertical velocity: %u", (unsigned)s_new);
}

static void test_flash_wear(void)
{
    tm_factory();
    g_tm.no_save = 1u;                              /* says OK and does not keep it */
    begin(1u);
    run(20000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && g_tm.saves == TESEO_SAVES, "%u saves", (unsigned)g_tm.saves);
    for (int i = 0; i < 5; ++i) { CHECK(teseo_init(&s_g, &k_bus, s_ms, 1u) == 0, "again"); run(10000u); }
    CHECK(g_tm.saves == TESEO_SAVES && s_new >= 8u, "no more, whatever happens: %u", (unsigned)g_tm.saves);
}

static void test_refusals(void)
{
    tm_factory(); g_tm.refuse = 232u; begin(1u); run(20000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && g_tm.flash.period_ms == 200u && g_tm.flash.low == TM_RIGHT.low && s_p.no_vel_d && gnss_pvt_usable(&s_p), "one value refused: the others are used");
    tm_factory(); g_tm.save_error = 1u; begin(1u); run(6000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && !g_tm.restarts && s_new >= 4u, "not saved: no restart");
    tm_factory(); g_tm.mute = 1u; begin(1u); run(8000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && g_tm.commands == TESEO_TRIES && s_new >= 4u, "no replies: %u commands, %u solutions", (unsigned)g_tm.commands, (unsigned)s_new);
    tm_factory(); g_tm.get_error = 200u; begin(1u); run(5000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && !g_tm.sets && g_tm.flash.app == TM_FACTORY.app, "unknown bits are not written");
    tm_factory(); g_tm.get_error = 303u; begin(1u); run(20000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && g_tm.saves == TESEO_SAVES && g_tm.flash.period_ms == 200u, "cannot be read back, but it is there");
    /* silent only while it saves */
    tm_factory(); begin(1u);
    while (s_g.state != TESEO_SAVE) run(10u);
    g_tm.mute = 1u;
    run(9000u);
    CHECK(s_g.state == TESEO_SAVE, "the flash may take 10 s");
    run(2000u);
    CHECK(s_g.state == TESEO_RUN && !s_g.configured && !g_tm.restarts, "then it goes on without a restart");
}

static void test_no_raw(void)
{
    tm_factory(); g_tm.no_raw = 1u; begin(1u); run(6000u); run(4000u);
    CHECK(s_g.configured && s_new == 20u && s_p.no_vel_d && s_p.vel_ned_mms[2] == 0 && abs(s_p.vel_ned_mms[0] - 1500) < 60 && abs(s_p.vel_ned_mms[1] + 2000) < 60,
          "a firmware without PSTMPVRAW: %u, %d %d", (unsigned)s_new, (int)s_p.vel_ned_mms[0], (int)s_p.vel_ned_mms[1]);
}

static void test_bus(void)
{
    /* a slow start of the module costs no tries */
    tm_factory(); g_tm.boot_ms = 3500u; begin(1u); run(12000u);
    CHECK(s_g.configured && g_tm.saves == 1u, "restart of 3.5 s");
    /* the cable for two seconds: it goes on by itself */
    g_tm.present = 0u; run(2000u); g_tm.present = 1u; run(1000u);
    CHECK(s_g.state == TESEO_RUN && s_new >= 4u, "back after 2 s");
    g_tm.present = 0u;
    const uint32_t t0 = s_ms;
    CHECK(run(10000u) == TESEO_E_LOST && s_ms - t0 >= 2800u && s_ms - t0 <= 3200u, "lost after %u ms", (unsigned)(s_ms - t0));
    CHECK(teseo_poll(&s_g, s_ms, &s_p) == TESEO_E_LOST, "until it is probed");
    CHECK(teseo_init(&s_g, &k_bus, s_ms, 1u) != 0, "not there");
    const sensor_bus_t none = { .write = t_wr, .read = t_rd };
    CHECK(teseo_init(&s_g, &none, 0u, 1u) != 0, "a bus that cannot do it");
    g_tm.present = 1u;
    CHECK(teseo_init(&s_g, &k_bus, s_ms, 1u) == 0 && s_g.saves == 1u, "the count of the saves is kept");
    run(3000u);
    g_tm.present = 0u; s_g.state = TESEO_CHECK; s_g.waiting = 0u;
    CHECK(run(10000u) == TESEO_E_LOST, "lost during the configuration");
}

/* ------------------------------------------------------------ under ExtTask */
static int32_t no16w(void *h, uint16_t r, const uint8_t *d, uint16_t n) { (void)h; (void)r; (void)d; (void)n; return -1; }
static int32_t no16r(void *h, uint16_t r, uint8_t *d, uint16_t n)       { (void)h; (void)r; (void)d; (void)n; return -1; }
static void no_delay(uint32_t ms) { (void)ms; }

static void ext_run(uint32_t ms) { for (const uint32_t end = s_ms + ms; s_ms < end; s_ms += 10u) { tm_advance(s_ms); ext_step(s_ms); } }
static void test_ext(void)
{
    ext_buses_t b = { .tof = { .write = no16w, .read = no16r, .delay_ms = no_delay }, .flow = { .write = t_wr, .read = t_rd, .delay_ms = no_delay } };
    ext_gnss_t g = { 0 };
    b.gnss = (sensor_bus_t){ .write = t_wr, .read = t_rd };      /* no M10 answers */
    b.teseo = k_bus;
    tm_factory(); g_tm.present = 0u;
    s_ms = 0u;
    ext_init(&b);
    ext_run(1000u);
    CHECK(!(ext_sensors() & PV2_S_GNSS) && gnss_rx_kind() == GNSS_RX_NONE && !gnss_rx_running() && !gnss_rx_configured(), "no receiver");
    g_tm.present = 1u;
    ext_run(12000u);
    CHECK((ext_sensors() & PV2_S_GNSS) && gnss_rx_kind() == GNSS_RX_TESEO && gnss_rx_running() && gnss_rx_configured() && g_tm.saves == 1u, "found and configured");
    CHECK(ext_gnss_read(&g) && g.count > 5u && gnss_good(&g, s_ms), "solutions");
    pv2_nav_t n; memset(&n, 0, sizeof n);
    gnss_nav_fill(&n, 1u, 1u, &g, s_ms);
    CHECK(n.fix == 3u && n.sats == 17u && n.hdop_x100 == 160u && n.vel_ned_cms[2] == 70, "NAV frame");
    /* another module, in flight: a solution was already given, so it is not restarted */
    g_tm.present = 0u; ext_run(4000u);
    CHECK(!(ext_sensors() & PV2_S_GNSS), "lost");
    tm_factory();
    ext_run(9000u);
    CHECK((ext_sensors() & PV2_S_GNSS) && gnss_rx_running() && !gnss_rx_configured() && !g_tm.saves && !g_tm.restarts, "left as it is");
    (void)ext_gnss_read(&g);
    CHECK(gnss_good(&g, s_ms), "and it gives the position");
    for (unsigned i = 0; i <= TESEO_SAVES; ++i) {               /* each start of the firmware counts from zero */
        tm_factory(); s_ms = 0u;
        ext_init(&b);
        CHECK(gnss_rx_kind() == GNSS_RX_NONE, "start");
        ext_run(6000u);
        CHECK(gnss_rx_configured() && g_tm.saves == 1u, "start %u", i);
    }
}

int main(void)
{
    test_sentence();
    test_numbers();
    test_solution();
    test_old_parts();
    test_no_fix();
    test_configure();
    test_each_value();
    test_split();
    test_latency();
    test_in_flight();
    test_flash_wear();
    test_refusals();
    test_no_raw();
    test_bus();
    test_ext();
    printf("teseo: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
