/**
 * @file  teseo_model.c
 */
#include "teseo_model.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

tm_t g_tm;
const tm_cfg_t TM_FACTORY = { 0x00980056u, 0u, 0x0063F64Cu, 1000u };
const tm_cfg_t TM_RIGHT   = { 0x08000046u, 0x4000u, 0x0063364Cu, 200u };
#define FIFO 4096u
static uint8_t  s_fifo[FIFO];
static uint32_t s_head, s_tail, s_now;

void tm_text(const char *body)
{
    char t[256];
    uint8_t sum = 0;
    for (const char *p = body; *p; ++p) sum ^= (uint8_t)*p;
    const int n = snprintf(t, sizeof t, "$%s*%02X\r\n", body, sum);
    if (s_head - s_tail + (uint32_t)n > FIFO) { g_tm.dropped++; return; }
    for (int i = 0; i < n; ++i) s_fifo[s_head++ % FIFO] = (uint8_t)t[i];
}

/* ------------------------------------------------------------ start */
static void start(uint32_t now)
{
    s_now = now;
    s_head = s_tail = 0u;
    g_tm.ram = g_tm.used = g_tm.flash;
    g_tm.ready_ms = now + g_tm.boot_ms;
    g_tm.next_ms = g_tm.ready_ms;
}
void tm_factory(void)
{
    memset(&g_tm, 0, sizeof g_tm);
    g_tm.present = 1u;
    g_tm.fix = 3u;
    g_tm.flash = TM_FACTORY;
    g_tm.lat_e7 = 454642110; g_tm.lon_e7 = 91919830; g_tm.alt_mm = 121300;
    g_tm.ned_mms[0] = 1500; g_tm.ned_mms[1] = -2000; g_tm.ned_mms[2] = 700;
    g_tm.day_ms = 43200000u;
    g_tm.boot_ms = 0u;
    start(0u);
    g_tm.boot_ms = 900u;
}
void tm_power_cycle(uint32_t now) { start(now); }

/* ------------------------------------------------------------ solutions */
static void coord(char *o, int32_t e7, char plus, char minus, int deg_digits)
{
    const double a = fabs(e7 * 1e-7);
    const int d = (int)a;
    sprintf(o, "%0*d%08.5f,%c", deg_digits, d, (a - d) * 60.0, e7 < 0 ? minus : plus);
}
static void solution(void)
{
    const uint32_t t = g_tm.day_ms;
    char hms[16], lat[24], lon[24], b[200];
    const unsigned ok = g_tm.fix >= 2u;
    snprintf(hms, sizeof hms, "%02u%02u%02u.%03u", (unsigned)(t / 3600000u % 24u), (unsigned)(t / 60000u % 60u), (unsigned)(t / 1000u % 60u), (unsigned)(t % 1000u));
    coord(lat, g_tm.lat_e7, 'N', 'S', 2);
    coord(lon, g_tm.lon_e7, 'E', 'W', 3);
    const double vn = g_tm.ned_mms[0] * 1e-3, ve = g_tm.ned_mms[1] * 1e-3, vd = g_tm.ned_mms[2] * 1e-3;
    double course = atan2(ve, vn) * 57.29577951308232;
    if (course < 0) course += 360.0;
    const tm_cfg_t *const c = &g_tm.used;
    if (c->low & 0x40u) {
        if (ok) snprintf(b, sizeof b, "GNRMC,%s,A,%s,%s,%.1f,%.1f,261226,,,A", hms, lat, lon, hypot(vn, ve) / 0.514444, course);
        else snprintf(b, sizeof b, "GNRMC,%s,V,,,,,,,261226,,,N", hms);
        tm_text(b);
    }
    if (c->low & 0x2u) {
        if (ok) snprintf(b, sizeof b, "GNGGA,%s,%s,%s,1,17,0.8,%06.2f,M,47.5,M,,", hms, lat, lon, g_tm.alt_mm * 1e-3);
        else snprintf(b, sizeof b, "GNGGA,%s,,,,,0,00,99.0,,M,,M,,", hms);
        tm_text(b);
    }
    if (c->low & 0x10u) tm_text("GNVTG,0.0,T,,M,0.0,N,0.0,K,A");
    if (c->low & 0x4u) {
        snprintf(b, sizeof b, "GNGSA,A,%u,02,05,07,13,15,18,20,27,30,,,,1.6,0.8,1.4,1", ok ? g_tm.fix : 1u);
        tm_text(b);
        snprintf(b, sizeof b, "GNGSA,A,%u,03,08,13,15,21,26,,,,,,,1.6,0.8,1.4,3", ok ? g_tm.fix : 1u);
        tm_text(b);
    }
    if (c->low & 0x80000u) for (unsigned i = 0; i < 4u; ++i) tm_text("GPGSV,4,1,14,02,65,120,41,05,43,210,38,07,30,060,35,13,22,300,33");
    if (c->low & 0x100000u) tm_text("GNGLL,,,,,,V,N");
    if (c->low & 0x800000u) tm_text("PSTMCPU,21.07,0,98");
    if ((c->high & 0x4000u) && !g_tm.no_raw) {
        if (ok) snprintf(b, sizeof b, "PSTMPVRAW,%s,%s,%s,1,17,0.8,%06.2f,M,47.5,M,%.3f,%.3f,%.3f,1.6,0.9", hms, lat, lon, g_tm.alt_mm * 1e-3, vn, ve, -vd);
        else snprintf(b, sizeof b, "PSTMPVRAW,%s,,,,,0,00,99.0,,M,,M,,,,99.0,99.0", hms);
        tm_text(b);
    }
    if (c->low & 0x8000000u) tm_text(ok ? "PSTMKFCOV,2.5,3.0,3.3,16.0,0.3,0.1,0.1,0.1" : "PSTMKFCOV,,,,,,,,");
}
void tm_advance(uint32_t now)
{
    s_now = now;
    while ((int32_t)(now - g_tm.next_ms) >= 0) {
        g_tm.next_ms += g_tm.used.period_ms;
        g_tm.day_ms += g_tm.used.period_ms;
        if (g_tm.present) solution();
    }
}

/* ------------------------------------------------------------ commands */
static void get(uint32_t id)
{
    char b[80];
    const tm_cfg_t *const c = id / 1000u == 3u ? &g_tm.flash : &g_tm.ram;
    const uint32_t k = id % 1000u, v = k == 231u ? c->low : k == 232u ? c->high : c->app;
    if (g_tm.get_error == k) { tm_text("PSTMGETPARERROR"); return; }
    if (k == 303u) snprintf(b, sizeof b, g_tm.decimal_form ? "PSTMSETPAR,%u,%E" : "PSTMSETPAR,%u,%.2f", (unsigned)id, c->period_ms * 1e-3);
    else snprintf(b, sizeof b, g_tm.decimal_form ? "PSTMSETPAR,%u,0x%08X" : "PSTMSETPAR,%u,%x", (unsigned)id, (unsigned)v);
    tm_text(b);
}
static void set(uint32_t id, const char *value)
{
    char b[40];
    const uint32_t k = id % 1000u, v = (uint32_t)strtoul(value, NULL, 16);
    g_tm.sets++;
    if (g_tm.refuse == k || id / 1000u != 1u) { tm_text("PSTMSETPARERROR"); return; }
    if (k == 231u) g_tm.ram.low = v;
    else if (k == 232u) g_tm.ram.high = v;
    else if (k == 200u) g_tm.ram.app = v;
    else if (k == 303u) g_tm.ram.period_ms = (uint32_t)lrint(strtod(value, NULL) * 1000.0);
    else g_tm.bad_commands++;
    snprintf(b, sizeof b, "PSTMSETPAROK,%u", (unsigned)id);
    tm_text(b);
}
static void command(char *s)
{
    g_tm.commands++;
    char *const star = strrchr(s, '*');
    uint8_t sum = 0;
    if (s[0] != '$' || !star || strcmp(star + 3, "\r\n") != 0) { g_tm.bad_commands++; return; }
    for (const char *p = s + 1; p < star; ++p) sum ^= (uint8_t)*p;
    if (strtoul(star + 1, NULL, 16) != sum) { g_tm.bad_commands++; return; }
    *star = '\0';
    if (g_tm.mute) return;
    if (!strncmp(s, "$PSTMGETPAR,", 12)) get((uint32_t)atoi(s + 12));
    else if (!strncmp(s, "$PSTMSETPAR,", 12)) set((uint32_t)atoi(s + 12), strchr(s + 12, ',') + 1);
    else if (!strcmp(s, "$PSTMSAVEPAR")) {
        g_tm.saves++;
        if (!g_tm.no_save) g_tm.flash = g_tm.ram;
        tm_text(g_tm.save_error ? "PSTMSAVEPARERROR" : "PSTMSAVEPAROK");
    } else if (!strcmp(s, "$PSTMSRR")) { g_tm.restarts++; start(s_now); }
    else g_tm.bad_commands++;
}

/* ------------------------------------------------------------ bus */
static int here(void) { return g_tm.present && (int32_t)(s_now - g_tm.ready_ms) >= 0; }
int32_t tm_recv(uint8_t *d, uint16_t n)
{
    if (!here()) return -1;
    g_tm.reads++;
    for (uint16_t i = 0; i < n; ++i) d[i] = s_tail != s_head ? s_fifo[s_tail++ % FIFO] : 0xFFu;
    return 0;
}
int32_t tm_send(const uint8_t *d, uint16_t n)
{
    char b[128];
    if (!here()) return -1;
    if (n >= sizeof b) { g_tm.bad_commands++; return 0; }
    memcpy(b, d, n);
    b[n] = '\0';
    command(b);
    return 0;
}
