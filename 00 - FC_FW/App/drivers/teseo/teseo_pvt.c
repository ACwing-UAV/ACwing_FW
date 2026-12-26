/**
 * @file  teseo_pvt.c
 */
#include "teseo_pvt.h"
#include "nmea.h"
#include <math.h>
#include <string.h>

enum { H_GGA = 1u, H_RMC = 2u, H_RAW = 4u };
#define NEVER     255u
#define RAD_E5    1.74532925e-7f            /* 1e-5 deg in rad */

void teseo_pvt_reset(teseo_pvt_t *t)
{
    memset(t, 0, sizeof *t);
    t->time_ms = -2;                        /* no solution begun */
    t->raw_age = t->gsa_age = t->cov_age = NEVER;
}

/* ------------------------------------------------------------ fields */
static int32_t num(const char *s, uint8_t k, uint8_t decimals, int32_t other)
{
    int32_t v;
    return nmea_num(nmea_field(s, k), decimals, &v) == 0 ? v : other;
}

/* hhmmss.sss */
static int32_t time_of(const char *f)
{
    int32_t v;
    if (nmea_num(f, 3u, &v) != 0 || v < 0) return -1;
    const int32_t h = v / 10000000, m = v / 100000 % 100, ms = v % 100000;
    return h < 24 && m < 60 && ms < 61000 ? (h * 60 + m) * 60000 + ms : -1;
}

/* dddmm.mmmmm and the letter of the hemisphere, to 1e-7 deg */
static int angle(const char *s, uint8_t k, char plus, char minus, int32_t max_deg, int32_t *e7)
{
    const char *const f = nmea_field(s, k), side = *nmea_field(s, (uint8_t)(k + 1u));
    uint8_t n = 0u;
    while (f[n] >= '0' && f[n] <= '9') n++;
    if (n < 3u || n > 5u || (side != plus && side != minus)) return -1;
    int32_t deg = 0, min_e6;
    for (uint8_t i = 0; i + 2u < n; ++i) deg = 10 * deg + (f[i] - '0');
    if (nmea_num(f + n - 2u, 6u, &min_e6) != 0 || min_e6 >= 60000000) return -1;
    if (deg > max_deg) return -1;
    const int32_t v = deg * 10000000 + (min_e6 + 3) / 6;
    if (v > max_deg * 10000000) return -1;
    *e7 = side == minus ? -v : v;
    return 0;
}

static uint8_t quality_ok(int32_t q) { return (uint8_t)(q == 1 || q == 2 || q == 4 || q == 5); }      /* 6 is a guess */

/* ------------------------------------------------------------ sentences */
static void gga(teseo_pvt_t *t, const char *s)
{
    gnss_pvt_t *const v = &t->v;
    int32_t alt;
    v->flags = quality_ok(num(s, 6u, 0u, 0));
    v->num_sv = (uint8_t)num(s, 7u, 0u, 0);
    v->invalid_llh = (uint8_t)(angle(s, 2u, 'N', 'S', 90, &v->lat_e7) != 0 || angle(s, 4u, 'E', 'W', 180, &v->lon_e7) != 0 ||
                               nmea_num(nmea_field(s, 9u), 3u, &alt) != 0);
    if (v->invalid_llh) return;
    v->h_msl_mm = alt;
    v->h_ellips_mm = alt + num(s, 11u, 3u, 0);
}

static void rmc(teseo_pvt_t *t, const char *s)
{
    gnss_pvt_t *const v = &t->v;
    const int32_t date = num(s, 9u, 0u, 0);                                         /* ddmmyy */
    if (!nmea_is(nmea_field(s, 2u), "A")) v->valid |= 0x80u;                        /* see finish() */
    v->gspeed_mms = (int32_t)((float)num(s, 7u, 3u, 0) * 0.514444f + 0.5f);         /* knots */
    v->head_mot_e5 = num(s, 8u, 5u, 0);
    if (date <= 0) return;
    v->day = (uint8_t)(date / 10000); v->month = (uint8_t)(date / 100 % 100); v->year = (uint16_t)(2000 + date % 100);
    v->valid |= 1u;
}

static uint8_t raw(teseo_pvt_t *t, const char *s)
{
    t->raw_age = 0u;                                                                /* the next solution waits for its own */
    if (!quality_ok(num(s, 6u, 0u, 0))) return 1u;                                  /* it is there, without a fix */
    int32_t v[3];
    for (uint8_t i = 0; i < 3u; ++i) if (nmea_num(nmea_field(s, (uint8_t)(13u + i)), 3u, &v[i]) != 0) return 0u;
    t->raw_ned[0] = v[0]; t->raw_ned[1] = v[1]; t->raw_ned[2] = -v[2];
    t->v.no_vel_d = 0u;
    return 1u;
}

static void gsa(teseo_pvt_t *t, const char *s)
{
    const int32_t dop = num(s, 15u, 2u, 0xFFFF);
    t->gsa_fix = (uint8_t)num(s, 2u, 0u, 1);
    t->gsa_pdop = (uint16_t)(dop > 0 && dop < 0xFFFF ? dop : 0xFFFF);
    t->gsa_age = 0u;
}

/* std or variance of 0 or less is no accuracy */
static uint32_t acc(int32_t v) { return v > 0 ? (uint32_t)v : GNSS_ACC_UNKNOWN; }

static void kfcov(teseo_pvt_t *t, const char *s)
{
    const int32_t var = num(s, 4u, 3u, -1);                                         /* m2 */
    t->cov_h_mm = acc(num(s, 1u, 3u, -1));
    t->cov_v_mm = var > 0 ? (uint32_t)(sqrtf((float)var * 1e-3f) * 1000.0f) : GNSS_ACC_UNKNOWN;
    t->cov_s_mms = acc(num(s, 5u, 3u, -1));
    t->cov_age = 0u;
}

/* ------------------------------------------------------------ the solution */
static void grow_old(uint8_t *age) { if (*age < NEVER - 1u) (*age)++; }

static void begin(teseo_pvt_t *t, int32_t time_ms)
{
    memset(&t->v, 0, sizeof t->v);
    t->v.no_vel_d = 1u;
    t->time_ms = time_ms;
    t->have = 0u;
}

static uint8_t fix_of(const teseo_pvt_t *t)
{
    if (!t->v.flags) return GNSS_FIX_NONE;
    return t->gsa_age < TESEO_KEEP && t->gsa_fix == 3u ? GNSS_FIX_3D : GNSS_FIX_2D;
}

static void set_time(teseo_pvt_t *t)
{
    gnss_pvt_t *const v = &t->v;
    if (t->time_ms < 0) { v->valid = 0u; return; }
    const uint32_t s = (uint32_t)t->time_ms / 1000u;
    v->itow_ms = (uint32_t)t->time_ms;
    v->hour = (uint8_t)(s / 3600u); v->min = (uint8_t)(s / 60u % 60u); v->sec = (uint8_t)(s % 60u);
    v->valid |= 2u;
}

static void set_velocity(teseo_pvt_t *t)
{
    gnss_pvt_t *const v = &t->v;
    if (!v->no_vel_d) { memcpy(v->vel_ned_mms, t->raw_ned, sizeof v->vel_ned_mms); return; }
    const float c = (float)v->head_mot_e5 * RAD_E5;
    v->vel_ned_mms[0] = (int32_t)((float)v->gspeed_mms * cosf(c));
    v->vel_ned_mms[1] = (int32_t)((float)v->gspeed_mms * sinf(c));
}

static int finish(teseo_pvt_t *t, gnss_pvt_t *out)
{
    gnss_pvt_t *const v = &t->v;
    if (v->valid & 0x80u) v->flags = 0u;                    /* RMC says "not valid" */
    v->valid &= 0x7Fu;
    set_time(t);
    v->fix_type = fix_of(t);
    v->pdop_x100 = t->gsa_age < TESEO_KEEP ? t->gsa_pdop : 0xFFFFu;
    const uint8_t cov = (uint8_t)(t->cov_age < TESEO_KEEP);
    v->h_acc_mm = cov ? t->cov_h_mm : GNSS_ACC_UNKNOWN;
    v->v_acc_mm = cov ? t->cov_v_mm : GNSS_ACC_UNKNOWN;
    v->s_acc_mms = cov ? t->cov_s_mms : GNSS_ACC_UNKNOWN;
    set_velocity(t);
    *out = *v;
    grow_old(&t->raw_age); grow_old(&t->gsa_age); grow_old(&t->cov_age);
    t->time_ms = -2;
    t->have = 0u;
    return 1;
}

static uint8_t complete(const teseo_pvt_t *t)
{
    const uint8_t need = (uint8_t)(H_GGA | H_RMC | (t->raw_age < TESEO_KEEP ? H_RAW : 0u));
    return (uint8_t)((t->have & need) == need);
}

int teseo_pvt_sentence(teseo_pvt_t *t, const char *s, gnss_pvt_t *out)
{
    const char *const kind = s[0] && s[1] ? s + 2 : s;                              /* after GP, GN, GA, ... */
    if (nmea_is(kind, "GSA")) { gsa(t, s); return 0; }
    if (nmea_is(s, "PSTMKFCOV")) { kfcov(t, s); return 0; }
    const uint8_t part = nmea_is(kind, "GGA") ? H_GGA : nmea_is(kind, "RMC") ? H_RMC : nmea_is(s, "PSTMPVRAW") ? H_RAW : 0u;
    if (!part) return 0;

    const int32_t time_ms = time_of(nmea_field(s, 1u));
    int ready = 0;
    if (time_ms != t->time_ms || (t->have & part)) {
        /* the one before is still open: its PSTMPVRAW did not come */
        if ((t->have & (H_GGA | H_RMC)) == (H_GGA | H_RMC)) ready = finish(t, out);
        begin(t, time_ms);
    }
    if (part == H_GGA) gga(t, s);
    if (part == H_RMC) rmc(t, s);
    if (part == H_RAW && !raw(t, s)) return ready;
    t->have |= part;
    return complete(t) ? finish(t, out) : ready;
}
