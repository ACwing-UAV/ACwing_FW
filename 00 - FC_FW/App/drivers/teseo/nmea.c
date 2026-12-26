/**
 * @file  nmea.c
 */
#include "nmea.h"

enum { S_START = 0, S_TEXT, S_SUM1, S_SUM2 };

static int hex_of(char c)
{
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
}

static int text(nmea_t *p, uint8_t b)
{
    if (b == '*') { p->s[p->n] = '\0'; p->state = S_SUM1; return 0; }
    if (b < 0x20u || b > 0x7Eu || p->n >= NMEA_MAX) { p->bad++; p->state = S_START; return 0; }
    p->s[p->n++] = (char)b;
    p->sum ^= b;
    return 0;
}

int nmea_byte(nmea_t *p, uint8_t b)
{
    if (b == '$') { p->n = 0u; p->sum = 0u; p->state = S_TEXT; return 0; }
    if (p->state == S_START) return 0;
    if (p->state == S_TEXT) return text(p, b);
    const int h = hex_of((char)b);
    if (h < 0) { p->bad++; p->state = S_START; return 0; }
    if (p->state == S_SUM1) { p->got = (uint8_t)(h << 4); p->state = S_SUM2; return 0; }
    p->state = S_START;
    if ((p->got | h) == p->sum) return 1;
    p->bad++;
    return 0;
}

const char *nmea_field(const char *s, uint8_t k)
{
    for (; k; ++s) {
        if (!*s) return s;
        if (*s == ',') k--;
    }
    return s;
}

static uint8_t end(char c) { return (uint8_t)(c == '\0' || c == ','); }

uint8_t nmea_is(const char *f, const char *name)
{
    while (*name) if (*f++ != *name++) return 0u;
    return end(*f);
}

/* the exponent after the E, 0 without one; 99 = not a number */
static int16_t exponent(const char *f)
{
    int16_t e = 0;
    while (!end(*f) && *f != 'E' && *f != 'e') f++;
    if (end(*f)) return 0;
    const uint8_t neg = (uint8_t)(*++f == '-');
    if (*f == '-' || *f == '+') f++;
    if (end(*f)) return 99;
    for (; !end(*f); ++f) {
        if (*f < '0' || *f > '9' || e > 9) return 99;
        e = (int16_t)(10 * e + (*f - '0'));
    }
    return neg ? (int16_t)-e : e;
}

int nmea_num(const char *f, uint8_t decimals, int32_t *v)
{
    const int16_t e = exponent(f);
    const uint8_t neg = (uint8_t)(*f == '-');
    int64_t x = 0;
    int16_t left = (int16_t)(decimals + e);     /* decimals still wanted; one more digit rounds */
    uint8_t digits = 0u, point = 0u, up = 0u;
    if (e == 99 || left < 0) return -1;
    if (*f == '-' || *f == '+') f++;
    for (; !end(*f) && *f != 'E' && *f != 'e'; ++f) {
        if (*f == '.' && !point) { point = 1u; continue; }
        if (*f < '0' || *f > '9') return -1;
        digits = 1u;
        if (point && left <= 0) {
            if (left == 0) up = (uint8_t)(*f >= '5');
            left = -1;
            continue;
        }
        x = 10 * x + (*f - '0');
        if (point) left--;
        if (x > INT32_MAX) return -1;
    }
    if (!digits) return -1;
    for (; left > 0 && x <= INT32_MAX; --left) x *= 10;
    x += up;
    if (x > INT32_MAX) return -1;
    *v = (int32_t)(neg ? -x : x);
    return 0;
}

int nmea_hex(const char *f, uint32_t *v)
{
    uint32_t x = 0u;
    if (f[0] == '0' && (f[1] == 'x' || f[1] == 'X')) f += 2;
    if (end(*f)) return -1;
    for (; !end(*f); ++f) {
        const int h = hex_of(*f);
        if (h < 0 || x >> 28) return -1;
        x = x << 4 | (uint32_t)h;
    }
    *v = x;
    return 0;
}

uint16_t nmea_command(const char *body, char *out, uint16_t cap)
{
    static const char hex[] = "0123456789ABCDEF";
    uint16_t n = 0u;
    uint8_t sum = 0u;
    if (cap < 6u) return 0u;
    out[n++] = '$';
    for (; *body; ++body) {
        if (n + 5u >= cap) return 0u;
        out[n++] = *body;
        sum ^= (uint8_t)*body;
    }
    out[n++] = '*';
    out[n++] = hex[sum >> 4];
    out[n++] = hex[sum & 15u];
    out[n++] = '\r';
    out[n++] = '\n';
    return n;
}
