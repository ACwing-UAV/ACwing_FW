/**
 * @file  bridge_wb.c
 * @brief The BLE-bridge end of the serial link (see bridge_wb.h).
 */
#include "bridge_wb.h"
#include "proto_v2.h"
#include <string.h>

#define RMASK (BWB_RING - 1u)
_Static_assert((BWB_RING & RMASK) == 0u && BWB_RING <= 16384u, "BWB_RING: power of 2, within the 16-bit window");
_Static_assert((BWB_BULKQ & (BWB_BULKQ - 1u)) == 0u, "BWB_BULKQ: power of 2");
_Static_assert((BWB_CMDQ & (BWB_CMDQ - 1u)) == 0u, "BWB_CMDQ: power of 2");
#define KILL_VALID 0x10000u

void bwb_init(bwb_t *b)
{
    memset(b, 0, sizeof *b);
    b->cmdq.mask = BWB_CMDQ - 1u;
    b->cmdq.item = sizeof(bwb_cmd_t);
    b->cmdq.buf = b->cmdq_buf;
    b->bulkq.mask = BWB_BULKQ - 1u;
    b->bulkq.item = sizeof(bwb_bulk_t);
    b->bulkq.buf = b->bulkq_buf;
    b->limit_sent = BWB_RING;
    bl_rx_init(&b->rx);
}

/* ------------------------------------------------------------ slots */
static void slot_put(bwb_slot_t *s, const bwb_cmd_t *c)
{
    s->seq++;
    BL_BARRIER();
    s->v = *c;
    BL_BARRIER();
    s->seq++;
}

/* consistent copy and its seq; 0 if never written, or the writer is in the middle (it calls the sender afterwards) */
static uint32_t slot_read(const bwb_slot_t *s, bwb_cmd_t *c)
{
    for (int tries = 0; tries < 4; ++tries) {
        const uint32_t s0 = s->seq;
        if (s0 & 1u) continue;
        BL_BARRIER();
        *c = s->v;
        BL_BARRIER();
        if (s->seq == s0) return s0;
    }
    return 0u;
}

static int slot_take(bwb_slot_t *s, bwb_cmd_t *c)
{
    const uint32_t q = slot_read(s, c);
    if (!q || q == s->taken) return 0;
    s->taken = q;
    return 1;
}

/* KILLs written so far; one being written counts */
static uint32_t kill_count(const bwb_t *b) { return (b->kill.seq + 1u) >> 1; }

/* ------------------------------------------------------------ writer */
static void bulk_write(bwb_t *b, const uint8_t *d, uint16_t len)
{
    bwb_bulk_t w;
    if (len > sizeof w.b) { b->bulk_full++; return; }
    memset(&w, 0, sizeof w);
    w.len = (uint8_t)len;
    memcpy(w.b, d, len);
    if (spsc_push(&b->bulkq, &w) != 0) b->bulk_full++;
}

void bwb_on_write(bwb_t *b, const uint8_t *cmd, uint16_t len, uint32_t t_arrival_ms)
{
    if (!cmd || len == 0u) return;
    if (cmd[0] == PV2_OP_FW_DATA) { bulk_write(b, cmd, len); return; }
    bwb_cmd_t c;
    memset(&c, 0, sizeof c);
    c.t_ms = t_arrival_ms;
    c.kills = kill_count(b);
    c.len = (uint8_t)(len > BL_CMD_MAX ? BL_CMD_MAX : len);
    memcpy(c.b, cmd, c.len);
    if (bl_is_kill(c.b, c.len))              slot_put(&b->kill, &c);
    else if (c.b[0] == PV2_OP_RC)            slot_put(&b->rc, &c);
    else if (c.b[0] == PV2_OP_HEARTBEAT)     slot_put(&b->hb, &c);
    else if (spsc_push(&b->cmdq, &c) != 0)   b->cmd_full++;
}

/* ------------------------------------------------------------ sender */
static uint32_t kill_gen(uint32_t seq) { return KILL_VALID | ((seq >> 1) & 0xFFFFu); }

uint8_t bwb_kill_pending(const bwb_t *b)
{
    const uint32_t q = b->kill.seq;
    return (uint8_t)(q != 0u && kill_gen(q) != b->kill_acked);
}

static uint16_t send(bwb_t *b, uint8_t type, uint32_t age, const void *p, uint16_t len, uint8_t *out, uint16_t cap)
{
    const uint16_t n = bl_encode(type, b->tx_ctr, age, p, len, out, cap);
    if (n) b->tx_ctr++;
    return n;
}

/* the writer can run after the sender has read 'now': that arrival is a little newer, its age is 0 */
static uint32_t age_of(uint32_t now, const bwb_cmd_t *c)
{
    return (c->t_ms - now <= BWB_AHEAD_MAX_MS) ? 0u : now - c->t_ms;
}

static uint16_t send_kill(bwb_t *b, uint32_t now, uint8_t *out, uint16_t cap)
{
    if (!bwb_kill_pending(b)) return 0u;
    bwb_cmd_t c;
    const uint32_t q = slot_read(&b->kill, &c);
    if (!q) return 0u;
    const uint32_t gen = kill_gen(q);
    if (gen == b->kill_sent && (now - b->kill_ms) < BWB_KILL_REPEAT_MS) return 0u;    /* waiting for the ACK */
    uint8_t p[2u + BL_CMD_MAX];
    bl_wr16(p, (uint16_t)gen);
    memcpy(&p[2], c.b, c.len);
    b->kill_sent = gen;                                 /* before the frame can be answered */
    b->kill_ms = now;
    return send(b, BL_T_KILL, age_of(now, &c), p, (uint16_t)(2u + c.len), out, cap);
}

static uint16_t send_app(bwb_t *b, uint32_t now, const bwb_cmd_t *c, uint8_t *out, uint16_t cap)
{
    const uint32_t age = age_of(now, c);
    if (age > bl_age_limit(c->b[0])) { b->stale++; return 0u; }
    return send(b, BL_T_APP, age, c->b, c->len, out, cap);
}

static uint16_t send_slot(bwb_t *b, bwb_slot_t *s, uint32_t now, uint8_t *out, uint16_t cap)
{
    bwb_cmd_t c;
    return slot_take(s, &c) ? send_app(b, now, &c, out, cap) : 0u;
}

static uint16_t send_cmd(bwb_t *b, uint32_t now, uint8_t *out, uint16_t cap)
{
    bwb_cmd_t c;
    while (spsc_pop(&b->cmdq, &c)) {
        if (c.kills != kill_count(b) && bl_age_limit(c.b[0]) == BL_AGE_START_MS) { b->killed++; continue; }
        const uint16_t n = send_app(b, now, &c, out, cap);
        if (n) return n;
    }
    return 0u;
}

static uint16_t send_bulk(bwb_t *b, uint8_t *out, uint16_t cap)
{
    bwb_bulk_t w;
    return spsc_pop(&b->bulkq, &w) ? send(b, BL_T_BULK, 0u, w.b, w.len, out, cap) : 0u;
}

/* the window: rx_end first, then the fill level. A DATA arriving in between makes the limit smaller, never larger */
static void window(const bwb_t *b, uint16_t *rx_end, uint16_t *limit)
{
    *rx_end = b->rx_end;
    BL_BARRIER();
    const uint32_t used = b->head - b->tail;
    *limit = (uint16_t)(*rx_end + BWB_RING - used);
}

static uint16_t send_status(bwb_t *b, uint32_t now, const bl_status_t *st, uint8_t *out, uint16_t cap)
{
    if (!st || (b->status_ever && (now - b->status_ms) < BWB_STATUS_MS)) return 0u;
    uint16_t end, lim;
    uint8_t p[BL_STATUS_LEN];
    window(b, &end, &lim);
    bl_status_put(st, end, lim, p);
    b->status_ever = 1u; b->status_ms = now; b->limit_sent = lim;
    return send(b, BL_T_STATUS, 0u, p, sizeof p, out, cap);
}

static uint16_t send_credit(bwb_t *b, uint8_t *out, uint16_t cap)
{
    uint16_t end, lim;
    window(b, &end, &lim);
    if ((int16_t)(lim - b->limit_sent) < (int16_t)BWB_CREDIT_STEP) return 0u;
    uint8_t p[4];
    bl_wr16(&p[0], end);
    bl_wr16(&p[2], lim);
    b->limit_sent = lim;
    return send(b, BL_T_CREDIT, 0u, p, sizeof p, out, cap);
}

uint16_t bwb_next(bwb_t *b, uint32_t now, const bl_status_t *st, uint8_t *out, uint16_t cap)
{
    if (cap < BL_WIRE_MAX) return 0u;                   /* nothing taken that could not be sent */
    uint16_t n = send_kill(b, now, out, cap);
    if (!n) n = send_slot(b, &b->rc, now, out, cap);
    if (!n) n = send_cmd(b, now, out, cap);
    if (!n) n = send_slot(b, &b->hb, now, out, cap);
    if (!n) n = send_status(b, now, st, out, cap);
    if (!n) n = send_credit(b, out, cap);
    if (!n) n = send_bulk(b, out, cap);
    return n;
}

/* ------------------------------------------------------------ receiver */
static void ring_write(bwb_t *b, const uint8_t *d, uint16_t n)
{
    const uint32_t h = b->head, pos = h & RMASK;
    const uint32_t first = (n < BWB_RING - pos) ? n : (BWB_RING - pos);
    memcpy(&b->ring[pos], d, first);
    memcpy(b->ring, d + first, n - first);
    BL_BARRIER();
    b->head = h + n;
}

static void on_data(bwb_t *b, const bl_frame_t *f)
{
    if (f->len < 3u) { b->data_drop++; return; }
    const uint16_t n = (uint16_t)(f->len - 2u);
    if (n <= BWB_RING - (b->head - b->tail)) ring_write(b, &f->payload[2], n);
    else b->data_drop++;                                /* the sender ignored the window */
    BL_BARRIER();                                       /* head before rx_end: see window() */
    b->rx_end = (uint16_t)(bl_rd16(f->payload) + n);    /* the sender's offset: a lost frame costs no credit */
}

static void on_kill_ack(bwb_t *b, const bl_frame_t *f)
{
    if (f->len != 2u) return;
    const uint32_t gen = KILL_VALID | bl_rd16(f->payload);
    if (gen == b->kill_sent) b->kill_acked = gen;       /* only what this bridge sent since its start */
}

void bwb_rx(bwb_t *b, const uint8_t *data, uint32_t n)
{
    bl_frame_t f;
    for (uint32_t i = 0; i < n; ++i) {
        if (!bl_rx_byte(&b->rx, data[i], &f)) continue;
        if (f.type == BL_T_DATA) on_data(b, &f);
        else if (f.type == BL_T_KILL_ACK) on_kill_ack(b, &f);
    }
}

/* ------------------------------------------------------------ notifier */
uint16_t bwb_data_peek(const bwb_t *b, uint8_t *dst, uint16_t max)
{
    const uint32_t t = b->tail, have = b->head - t;
    BL_BARRIER();
    const uint32_t n = (have < max) ? have : max;
    const uint32_t pos = t & RMASK;
    const uint32_t first = (n < BWB_RING - pos) ? n : (BWB_RING - pos);
    memcpy(dst, &b->ring[pos], first);
    memcpy(dst + first, b->ring, n - first);
    return (uint16_t)n;
}

void bwb_data_consume(bwb_t *b, uint16_t n)
{
    const uint32_t have = b->head - b->tail;
    BL_BARRIER();
    b->tail += (n < have) ? n : have;
}

void bwb_data_discard(bwb_t *b) { b->tail = b->head; }
