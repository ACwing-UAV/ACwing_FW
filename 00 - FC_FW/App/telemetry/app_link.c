/**
 * @file  app_link.c
 * @brief CMD reception: arrival time, RC store, command queue (see app_link.h).
 */
#include "app_link.h"
#include "app_time.h"
#include "bridge_link.h"
#include "proto_v2.h"
#include <string.h>

#if defined(__arm__)
#define APPL_BARRIER() __asm volatile ("dmb" ::: "memory")
#else
#define APPL_BARRIER() __sync_synchronize()
#endif

#define QMASK (APPL_QUEUE_LEN - 1u)
#if (APPL_QUEUE_LEN & QMASK) != 0
#error "APPL_QUEUE_LEN must be a power of 2"
#endif

static appl_cmd_t        s_q[APPL_QUEUE_LEN];
static volatile uint32_t s_head, s_tail, s_qdrop;

static volatile uint32_t s_last_ms;
static volatile uint8_t  s_ever;
static volatile uint8_t  s_down;

static volatile uint32_t s_rc_seq;        /* odd while the writer is in the middle */
static volatile uint32_t s_rc_ms;
static volatile uint8_t  s_rc_ever;
static appl_rc_t         s_rc;

static apt_t             s_time;          /* writer's context only */
static volatile uint32_t s_conn, s_old;
static uint32_t          s_conn_seen;
static volatile uint8_t  s_armed;
static volatile uint32_t s_kills;         /* written by the BLE context only */
static uint32_t          s_kills_taken;   /* by the flight core only */
static void            (*s_bulk)(const uint8_t *cmd, uint16_t len);

void appl_on_bulk(void (*sink)(const uint8_t *cmd, uint16_t len)) { s_bulk = sink; }

void appl_reset(void)
{
    s_head = s_tail = s_qdrop = 0u;
    s_last_ms = 0u; s_ever = 0u; s_down = 0u;
    s_rc_seq = 0u; s_rc_ms = 0u; s_rc_ever = 0u;
    memset(&s_rc, 0, sizeof s_rc);
    apt_reset(&s_time);
    s_conn = s_conn_seen = s_old = 0u; s_armed = 0u;
    s_kills = s_kills_taken = 0u;
}

/* ------------------------------------------------------------ BLE context */
/* delay of the frame: only RC and HEARTBEAT carry a time, in the byte that is the seq of the other commands */
static uint32_t late_ms(const uint8_t *d, uint16_t len, uint32_t now_ms)
{
    const uint32_t conn = s_conn;             /* a connection may bring another phone, or the app started again */
    if (conn != s_conn_seen) { s_conn_seen = conn; apt_reset(&s_time); }
    if (len < 2u || (d[0] != PV2_OP_RC && d[0] != PV2_OP_HEARTBEAT)) return 0u;
    return apt_late(&s_time, d[1], now_ms, (uint8_t)!s_armed);
}

/* the silence is counted from when the frame should have arrived; never from before the last one */
static void stamp(uint32_t now_ms, uint32_t late)
{
    if (!s_ever || now_ms - s_last_ms > late) s_last_ms = now_ms - late;   /* one atomic 32-bit store */
    APPL_BARRIER();
    s_ever = 1u;
    s_down = 0u;
}

void appl_on_cmd_write(const uint8_t *d, uint16_t len, uint32_t now_ms)
{
    if (!d || len == 0u) return;
    if (bl_is_kill(d, len)) s_kills++;         /* the motors first: before any queue */

    const uint32_t late = late_ms(d, len, now_ms);
    if (late > APT_OLD_MS) { s_old++; return; }    /* held somewhere on the way: as if it had not arrived */
    stamp(now_ms, late);

    const uint8_t op = d[0];
    if (op < PV2_OP_HEARTBEAT) return;         /* legacy 0x01/0x02: handled inline */
    if (op == PV2_OP_HEARTBEAT) return;        /* time only */
    if (op == PV2_OP_FW_DATA) { if (s_bulk) s_bulk(d, len); return; }

    if (op == PV2_OP_RC) {
        if (len < 11u) return;                 /* op seq thr yaw pitch roll buttons */
        s_rc_seq++;                            /* odd: write in progress */
        APPL_BARRIER();
        s_rc.thr     = pv2_rd_i16(&d[2]);
        s_rc.yaw     = pv2_rd_i16(&d[4]);
        s_rc.pitch   = pv2_rd_i16(&d[6]);
        s_rc.roll    = pv2_rd_i16(&d[8]);
        s_rc.buttons = d[10];
        s_rc_ms      = now_ms - late;
        APPL_BARRIER();
        s_rc_seq++;                            /* even: consistent */
        s_rc_ever = 1u;
        return;
    }

    /* any other command: copy into the queue, never block */
    const uint32_t head = s_head;
    if (head - s_tail >= APPL_QUEUE_LEN) { s_qdrop++; return; }
    appl_cmd_t *c = &s_q[head & QMASK];
    c->len = (uint8_t)((len > APPL_CMD_MAX) ? APPL_CMD_MAX : len);
    memcpy(c->b, d, c->len);
    APPL_BARRIER();
    s_head = head + 1u;
}

void appl_on_connect(void)    { s_conn++; }
void appl_on_disconnect(void) { s_down = 1u; }

uint8_t appl_kill_take(void)
{
    const uint32_t n = s_kills;
    const uint8_t was = (uint8_t)(n != s_kills_taken);
    s_kills_taken = n;
    return was;
}

/* ------------------------------------------------------------ AppTask */
int appl_pop(appl_cmd_t *out)
{
    const uint32_t tail = s_tail;
    if (s_head == tail) return 0;
    APPL_BARRIER();
    *out = s_q[tail & QMASK];
    APPL_BARRIER();
    s_tail = tail + 1u;
    return 1;
}

uint32_t appl_queue_dropped(void) { return s_qdrop; }

/* ------------------------------------------------------------ readers */
uint8_t  appl_ever(void)      { return s_ever; }
uint32_t appl_last_ms(void)   { return s_last_ms; }
uint8_t  appl_link_down(void) { return s_down; }
uint32_t appl_old(void)       { return s_old; }
void     appl_armed(uint8_t armed) { s_armed = armed; }

uint32_t appl_silence_ms(uint32_t now_ms, uint32_t down_floor_ms)
{
    if (!s_ever) return UINT32_MAX;
    const uint32_t last = s_last_ms;          /* one read: the BLE thread may write it */
    uint32_t s = now_ms - last;
    if (s > 0x80000000u) {                    /* stamp newer than 'now' */
        if (last - now_ms > APPL_AHEAD_MAX_MS) return UINT32_MAX;   /* another clock: fail safe */
        s = 0u;                               /* arrived after the caller read 'now' */
    }
    if (s_down && s < down_floor_ms) s = down_floor_ms;
    return s;
}

int appl_rc_read(appl_rc_t *out, uint32_t *t_ms)
{
    if (!s_rc_ever) return 0;
    for (int tries = 0; tries < 4; ++tries) {
        const uint32_t s0 = s_rc_seq;
        if (s0 & 1u) continue;                 /* writer busy: retry */
        APPL_BARRIER();
        const appl_rc_t v = s_rc;
        const uint32_t  t = s_rc_ms;
        APPL_BARRIER();
        if (s_rc_seq == s0) { *out = v; if (t_ms) *t_ms = t; return 1; }
    }
    return 0;                                  /* keep the caller's previous copy */
}
