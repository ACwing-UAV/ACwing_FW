/**
 * @file  bridge_fc.c
 * @brief The flight-MCU end of the serial link (see bridge_fc.h).
 */
#include "bridge_fc.h"
#include "proto_v2.h"
#include <string.h>

void bfc_init(bfc_t *h, const bfc_cfg_t *cfg)
{
    memset(h, 0, sizeof *h);
    h->cfg = *cfg;
    bl_rx_init(&h->rx);
}

/* ------------------------------------------------------------ receiver */
/* phone time on this clock; never older than one already given (and never before the clock's own start) */
static uint32_t app_time(bfc_t *h, uint32_t now, uint16_t age)
{
    const uint32_t t = now - age;
    if (!h->app_ever || (int32_t)(t - h->app_ms) > 0) h->app_ms = t;
    h->app_ever = 1u;
    return h->app_ms;
}

static void to_sink(bfc_t *h, const uint8_t *c, uint8_t len, uint16_t age, uint32_t now)
{
    if (h->cfg.on_cmd) h->cfg.on_cmd(c, len, app_time(h, now, age));
}

/* a repetition of the KILL that the flight core has already taken (its ACK was lost) */
static int kill_repeated(const bfc_t *h, uint16_t gen, uint32_t now)
{
    return h->kill_set != 0u && h->kill_set == h->kill_taken && gen == h->ack_gen && (now - h->kill_ms) < BFC_KILL_SAME_MS;
}

static void on_kill(bfc_t *h, const bl_frame_t *f, uint32_t now)
{
    if (f->len < 2u || f->len > 2u + BL_CMD_MAX || !bl_is_kill(&f->payload[2], (uint16_t)(f->len - 2u))) {
        h->bad_len++;
        return;
    }
    const uint16_t gen = bl_rd16(f->payload);
    const int again = kill_repeated(h, gen, now);
    if (!again) h->kill_set++;                          /* the motors first */
    h->kills++;
    h->kill_ms = now;
    h->ack_gen = gen;
    BL_BARRIER();
    h->ack_seq++;
    if (!again) to_sink(h, &f->payload[2], (uint8_t)(f->len - 2u), f->age_ms, now);
}

static void on_app(bfc_t *h, const bl_frame_t *f, uint32_t now)
{
    if (f->len == 0u || f->len > BL_CMD_MAX) { h->bad_len++; return; }
    if (f->age_ms > bl_age_limit(f->payload[0])) { h->stale++; return; }
    to_sink(h, f->payload, f->len, f->age_ms, now);
}

/* FW_DATA: long, no age */
static void on_bulk(bfc_t *h, const bl_frame_t *f, uint32_t now)
{
    if (f->len == 0u || f->payload[0] != PV2_OP_FW_DATA) { h->bad_len++; return; }
    to_sink(h, f->payload, f->len, f->age_ms, now);
}

static void set_window(bfc_t *h, uint16_t rx_end, uint16_t limit, uint32_t now)
{
    h->win = ((uint32_t)rx_end << 16) | limit;
    BL_BARRIER();
    h->win_ms = now;
    h->win_ever = 1u;
}

static void on_status(bfc_t *h, const bl_frame_t *f, uint32_t now)
{
    bl_status_t s;
    uint16_t end, lim;
    if (!bl_status_get(f->payload, f->len, &s, &end, &lim)) { h->bad_len++; return; }
    h->st_lock++;
    BL_BARRIER();
    h->st = s;
    BL_BARRIER();
    h->st_lock++;
    set_window(h, end, lim, now);
    h->status_seq++;
}

static void on_credit(bfc_t *h, const bl_frame_t *f, uint32_t now)
{
    if (f->len != 4u) { h->bad_len++; return; }
    set_window(h, bl_rd16(&f->payload[0]), bl_rd16(&f->payload[2]), now);
}

void bfc_rx(bfc_t *h, const uint8_t *data, uint32_t n, uint32_t now)
{
    bl_frame_t f;
    for (uint32_t i = 0; i < n; ++i) {
        if (!bl_rx_byte(&h->rx, data[i], &f)) continue;
        switch (f.type) {
        case BL_T_KILL:   on_kill(h, &f, now);   break;
        case BL_T_APP:    on_app(h, &f, now);    break;
        case BL_T_BULK:   on_bulk(h, &f, now);   break;
        case BL_T_STATUS: on_status(h, &f, now); break;
        case BL_T_CREDIT: on_credit(h, &f, now); break;
        default:          break;                 /* a newer bridge: ignored */
        }
    }
}

int bfc_status(const bfc_t *h, bl_status_t *s)
{
    const uint32_t q = h->st_lock;
    if (q == 0u || (q & 1u)) return 0;
    BL_BARRIER();
    *s = h->st;
    BL_BARRIER();
    return h->st_lock == q;
}

/* ------------------------------------------------------------ kill latch */
uint8_t bfc_kill_pending(const bfc_t *h) { return (uint8_t)(h->kill_set != h->kill_taken); }

uint8_t bfc_kill_take(bfc_t *h)
{
    const uint32_t s = h->kill_set;
    const uint8_t was = (uint8_t)(s != h->kill_taken);
    h->kill_taken = s;                                  /* one that arrives now stays pending */
    return was;
}

/* ------------------------------------------------------------ sender */
static uint16_t send(bfc_t *h, uint8_t type, const void *p, uint16_t len, uint8_t *out, uint16_t cap)
{
    const uint16_t n = bl_encode(type, h->tx_ctr, 0u, p, len, out, cap);
    if (n) h->tx_ctr++;
    return n;
}

static uint16_t send_kill_ack(bfc_t *h, uint8_t *out, uint16_t cap)
{
    const uint32_t q = h->ack_seq;
    if (q == h->ack_done) return 0u;
    BL_BARRIER();
    uint8_t p[2];
    bl_wr16(p, h->ack_gen);
    h->ack_done = q;
    return send(h, BL_T_KILL_ACK, p, sizeof p, out, cap);
}

uint16_t bfc_credit(const bfc_t *h)
{
    if (!h->win_ever) return 0u;
    const uint16_t c = (uint16_t)((uint16_t)h->win - h->sent);
    return (c > BFC_WINDOW_MAX) ? 0u : c;               /* "negative" or impossible: none */
}

/* DATA lost on the wire, or a bridge that restarted: its offset is not ours. Taken over once nothing of ours can
 * still be on the way (no DATA sent for a while, and a window received since then). */
static void resync(bfc_t *h, uint32_t now)
{
    if (!h->win_ever || (now - h->data_ms) < BFC_RESYNC_MS) return;
    const uint32_t t = h->win_ms;
    BL_BARRIER();
    const uint16_t rx_end = (uint16_t)(h->win >> 16);
    if ((int32_t)(t - h->data_ms) >= (int32_t)(BFC_RESYNC_MS / 2u)) h->sent = rx_end;
}

static uint16_t send_data(bfc_t *h, uint32_t now, uint16_t chunk_max, uint8_t *out, uint16_t cap)
{
    if (!h->cfg.peek || !h->cfg.consume) return 0u;
    resync(h, now);
    uint16_t max = bfc_credit(h);
    if (max > chunk_max)    max = chunk_max;
    if (max > BL_CHUNK_MAX) max = BL_CHUNK_MAX;
    if (max == 0u) return 0u;
    uint8_t p[BL_PAYLOAD_MAX];
    const uint16_t n = h->cfg.peek(&p[2], max);
    if (n == 0u || n > max) return 0u;
    bl_wr16(p, h->sent);
    h->cfg.consume(n);
    h->sent = (uint16_t)(h->sent + n);
    h->data_ms = now;
    return send(h, BL_T_DATA, p, (uint16_t)(2u + n), out, cap);
}

uint16_t bfc_next(bfc_t *h, uint32_t now, uint16_t chunk_max, uint8_t *out, uint16_t cap)
{
    if (cap < BL_WIRE_MAX) return 0u;
    const uint16_t n = send_kill_ack(h, out, cap);
    return n ? n : send_data(h, now, chunk_max, out, cap);
}
