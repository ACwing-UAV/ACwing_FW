/**
 * @file  teseo.c
 */
#include "teseo.h"
#include <string.h>

/* ------------------------------------------------------------ the four values */
#define MSG_LOW   0x08000046u               /* GGA 0x2, GSA 0x4, RMC 0x40, PSTMKFCOV 0x8000000 */
#define MSG_HIGH  0x00004000u               /* PSTMPVRAW */
#define APP_OFF   0x0000C000u               /* bit 15 stop detection, bit 14 walking mode */

static const char *const k_id[] = { "231", "232", "200", "303" };
enum { V_LOW = 0, V_HIGH, V_APP, V_PERIOD, V_N };
_Static_assert(sizeof k_id / sizeof k_id[0] == V_N, "one name for each value");
_Static_assert(TESEO_PERIOD_MS >= 100u && TESEO_PERIOD_MS < 1000u && TESEO_PERIOD_MS % 100u == 0u, "period_text() writes one decimal");

/* what a $PSTMSETPAR line of the module says about the value i: 1 = right */
static uint8_t is_right(teseo_t *t, uint8_t i, const char *value)
{
    int32_t ms;
    uint32_t v;
    if (i == V_PERIOD) return (uint8_t)(nmea_num(value, 3u, &ms) == 0 && ms == (int32_t)TESEO_PERIOD_MS);
    if (nmea_hex(value, &v) != 0) return 0u;
    if (i == V_LOW) return (uint8_t)(v == MSG_LOW);
    if (i == V_HIGH) return (uint8_t)(v == MSG_HIGH);
    t->app_onoff = v;
    return (uint8_t)((v & APP_OFF) == 0u);
}

/* ------------------------------------------------------------ commands */
static char *put(char *p, const char *s) { while (*s) *p++ = *s++; *p = '\0'; return p; }

static char *put_hex(char *p, uint32_t v)
{
    p = put(p, "0x");
    for (int8_t s = 28; s >= 0; s = (int8_t)(s - 4)) *p++ = "0123456789ABCDEF"[v >> s & 15u];
    *p = '\0';
    return p;
}

static void put_value(const teseo_t *t, uint8_t i, char *p)
{
    if (i == V_PERIOD) { p = put(p, "0."); *p++ = (char)('0' + TESEO_PERIOD_MS / 100u); *p = '\0'; return; }
    (void)put_hex(p, i == V_LOW ? MSG_LOW : i == V_HIGH ? MSG_HIGH : t->app_onoff & ~APP_OFF);
}

static int32_t send(const teseo_t *t, const char *body)
{
    char f[48];
    const uint16_t n = nmea_command(body, f, sizeof f);
    /* the first byte as the "register": the same bytes on the wire as a plain write */
    return n && t->bus.write(t->bus.handle, (uint8_t)f[0], (const uint8_t *)&f[1], (uint16_t)(n - 1u)) == 0 ? 0 : TESEO_E_BUS;
}

/* 3xxx = the flash of the module, 1xxx = the values in use */
static int32_t send_step(const teseo_t *t)
{
    char b[40];
    if (t->state == TESEO_SAVE) return send(t, "PSTMSAVEPAR");
    char *p = put(b, t->state == TESEO_CHECK ? "PSTMGETPAR,3" : "PSTMSETPAR,1");
    p = put(p, k_id[t->item]);
    if (t->state == TESEO_SET) { p = put(p, ","); put_value(t, t->item, p); }
    return send(t, b);
}

static void hold(teseo_t *t, uint32_t now, uint32_t ms) { t->wait_from = now; t->wait_ms = ms; }

static int32_t bus_error(teseo_t *t, uint32_t now)
{
    if (++t->errors >= TESEO_ERRORS) { t->state = TESEO_OFF; return TESEO_E_LOST; }
    hold(t, now, TESEO_ERROR_MS);
    return TESEO_E_BUS;
}

/* ------------------------------------------------------------ steps of the configuration */
static void go(teseo_t *t, uint8_t state)
{
    t->state = state;
    t->item = t->tries = t->waiting = 0u;
}

static void run(teseo_t *t, uint8_t configured)
{
    go(t, TESEO_RUN);
    t->configured = configured;
    teseo_pvt_reset(&t->pvt);
}

static void checked(teseo_t *t)
{
    if (!t->differ) { run(t, 1u); return; }
    if (!t->may_save || t->saves >= TESEO_SAVES) { run(t, 0u); return; }
    go(t, TESEO_SET);
}

static void saved(teseo_t *t, uint32_t now)
{
    t->saves++;
    (void)send(t, "PSTMSRR");                                   /* no reply: the module is restarting */
    go(t, TESEO_BOOT);
    hold(t, now, TESEO_BOOT_MS);
}

static void next_item(teseo_t *t)
{
    t->waiting = t->tries = 0u;
    if (++t->item < V_N) return;
    if (t->state == TESEO_CHECK) checked(t);
    else go(t, TESEO_SAVE);
}

/* the parameter k of a line is the value that was asked for, with or without the digit of the block */
static uint8_t about(const char *f, const char *id)
{
    uint8_t n = 0u;
    while (f[n] >= '0' && f[n] <= '9') n++;
    return (uint8_t)(n >= 3u && nmea_is(f + n - 3u, id));
}

static void on_reply(teseo_t *t, const char *s, uint32_t now)
{
    if (!t->waiting) return;
    if (t->state == TESEO_CHECK) {
        const uint8_t error = nmea_is(s, "PSTMGETPARERROR");
        if (!error && !(nmea_is(s, "PSTMSETPAR") && about(nmea_field(s, 1u), k_id[t->item]))) return;
        if (error || !is_right(t, t->item, nmea_field(s, 2u))) t->differ = 1u;
        if (error && t->item == V_APP) { run(t, 0u); return; }  /* its other bits are not known: not written */
        next_item(t);
    } else if (t->state == TESEO_SET) {
        /* a value refused leaves the others useful: the check after the restart says that it is missing */
        if (nmea_is(s, "PSTMSETPAROK") || nmea_is(s, "PSTMSETPARERROR")) next_item(t);
    } else if (t->state == TESEO_SAVE) {
        if (nmea_is(s, "PSTMSAVEPAROK")) saved(t, now);
        else if (nmea_is(s, "PSTMSAVEPARERROR")) run(t, 0u);
    }
}

static int32_t configure(teseo_t *t, uint32_t now)
{
    if (t->state == TESEO_BOOT) { t->differ = 0u; go(t, TESEO_CHECK); }
    if (t->waiting && now - t->sent_ms < (t->state == TESEO_SAVE ? TESEO_SAVE_MS : TESEO_REPLY_MS)) return TESEO_NONE;
    if (t->tries >= TESEO_TRIES || (t->tries && t->state == TESEO_SAVE)) { run(t, 0u); return TESEO_NONE; }
    t->waiting = 0u;
    if (send_step(t) != 0) return bus_error(t, now);            /* not a try: the module may still be starting */
    t->tries++;
    t->sent_ms = now;
    t->waiting = 1u;
    return TESEO_NONE;
}

/* ------------------------------------------------------------ the text */
static int32_t take(teseo_t *t, const uint8_t *d, uint32_t now, gnss_pvt_t *pvt)
{
    int32_t r = TESEO_NONE;
    for (uint8_t i = 0; i < TESEO_CHUNK; ++i) {
        if (d[i] == 0xFFu || !nmea_byte(&t->rx, d[i])) continue;
        if (t->state != TESEO_RUN) on_reply(t, t->rx.s, now);
        else if (teseo_pvt_sentence(&t->pvt, t->rx.s, pvt)) r = TESEO_NEW_PVT;
    }
    return r;
}

static int32_t read_text(teseo_t *t, uint32_t now, gnss_pvt_t *pvt)
{
    int32_t r = TESEO_NONE;
    uint8_t d[TESEO_CHUNK];
    for (uint16_t n = 0; n < TESEO_POLL_MAX && t->state != TESEO_BOOT; n = (uint16_t)(n + TESEO_CHUNK)) {
        if (t->bus.recv(t->bus.handle, d, TESEO_CHUNK) != 0) { const int32_t e = bus_error(t, now); return r ? r : e; }
        t->errors = 0u;
        if (take(t, d, now, pvt)) r = TESEO_NEW_PVT;
        if (d[TESEO_CHUNK - 1u] == 0xFFu && t->state != TESEO_BOOT) { hold(t, now, TESEO_IDLE_MS); break; }
    }
    return r;
}

/* ------------------------------------------------------------ */
int32_t teseo_init(teseo_t *t, const sensor_bus_t *bus, uint32_t now, uint8_t may_save)
{
    const uint8_t saves = t->saves;
    uint8_t d[TESEO_CHUNK];
    if (!bus->recv || bus->recv(bus->handle, d, TESEO_CHUNK) != 0) return TESEO_E_BUS;
    memset(t, 0, sizeof *t);
    t->bus = *bus;
    t->saves = saves;
    t->may_save = may_save;
    hold(t, now, 0u);
    go(t, TESEO_CHECK);
    return 0;
}

int32_t teseo_poll(teseo_t *t, uint32_t now, gnss_pvt_t *pvt)
{
    if (t->state == TESEO_OFF) return TESEO_E_LOST;
    if (now - t->wait_from < t->wait_ms) return TESEO_NONE;
    if (t->state != TESEO_RUN) { const int32_t r = configure(t, now); if (r) return r; }
    return read_text(t, now, pvt);
}
