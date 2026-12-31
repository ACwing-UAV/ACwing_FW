/**
 * @file  raw_log.c
 */
#include "raw_log.h"
#include "log_file.h"
#include "log_format.h"
#include "mem.h"
#include "params.h"
#include "sd_card.h"
#include "spsc.h"
#include <stddef.h>
#include <string.h>

#define WORD     7u                            /* bytes of a FIFO word */
#define ROOM     (RAW_BLOCK - sizeof(raw_hdr_t))
#define BURST    16u                           /* blocks per step: the other work of the LogTask goes on */
#define RETRY_MS 5000u
#define AT(i)    (&s_ring[((i) % RAW_RING) * RAW_BLOCK])

_Static_assert(sizeof(raw_hdr_t) == 28u && sizeof(raw_chunk_t) == 8u && sizeof(raw_info_t) == 42u && RAW_BLOCK == SD_BLOCK, "format 1");
_Static_assert((RAW_RING & (RAW_RING - 1u)) == 0u, "the counters run over");

static MEM_LARGE uint8_t s_ring[RAW_RING * RAW_BLOCK];
static volatile uint32_t s_head, s_tail;       /* blocks: the producer fills s_head, the consumer writes s_tail */
static volatile uint8_t  s_on;                 /* the producer may write */
static uint32_t          s_used, s_bursts;     /* bytes in the block of the producer; bursts since the start */
static uint8_t           s_seq[2];
static volatile uint32_t s_lost, s_ring_max;

static raw_info_t  s_info;
static uint32_t  (*s_cyc)(void), (*s_ms)(void);
static card_file_t s_file;                     /* blocks = 0: none */
static log_card_t  s_state;
static uint32_t    s_id, s_n;                  /* of the file; blocks ever written in it */
static uint32_t    s_starts, s_tried_ms, s_disarm_ms;
static uint16_t    s_session;
static uint8_t     s_mode, s_tried, s_was_armed, s_post;
static uint8_t     s_blk[RAW_BLOCK];

void raw_log_init(const raw_info_t *info, uint32_t (*now_cyc)(void), uint32_t (*now_ms)(void))
{
    s_info = *info;
    s_cyc = now_cyc;
    s_ms = now_ms;
    s_on = 0u;
    s_head = s_tail = s_used = s_lost = s_ring_max = 0u;
    s_file.blocks = 0u;
    s_state = LOG_CARD_NONE;
    s_session = 0u;
    s_mode = s_tried = s_was_armed = s_post = 0u;
}

/* ------------------------------------------------------------ producer */
static void open_block(void)
{
    const raw_hdr_t h = { .t_ms = s_ms() };
    memcpy(AT(s_head), &h, sizeof h);
    s_used = 0u;
}

static void close_block(void)
{
    uint8_t *const b = AT(s_head);
    raw_hdr_t h;
    memcpy(&h, b, sizeof h);
    h.used = (uint16_t)s_used;
    h.lost = s_lost;
    memcpy(b, &h, sizeof h);
    memset(b + sizeof h + s_used, 0, ROOM - s_used);
    SPSC_BARRIER();
    s_head = s_head + 1u;
}

static void put(uint8_t kind, uint8_t seq, const void *data, uint16_t len, uint32_t cyc)
{
    const raw_chunk_t c = { kind, seq, len, cyc };
    if (s_used + sizeof c + len > ROOM) {
        const uint32_t waiting = s_head + 1u - s_tail;
        if (waiting > s_ring_max) s_ring_max = waiting;
        if (waiting >= RAW_RING) { s_lost = s_lost + 1u; return; }
        close_block();
        open_block();
    }
    uint8_t *const d = AT(s_head) + sizeof(raw_hdr_t) + s_used;
    memcpy(d, &c, sizeof c);
    memcpy(d + sizeof c, data, len);
    s_used += sizeof c + len;
}

static void put_info(void)
{
    const uint32_t cyc = s_cyc();
    s_info.t_ms = s_ms();
    put(RAW_INFO, 0u, &s_info, sizeof s_info, cyc);
}

void raw_log_put(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc)
{
    if (!s_on || imu > 1u) return;
    if (++s_bursts % RAW_INFO_EVERY == 0u) put_info();
    put(imu, s_seq[imu]++, fifo, (uint16_t)(words * WORD), cyc);
}

/* ------------------------------------------------------------ the file */
/* the block in place i (1 = the first after the header) is of this file and whole */
static uint8_t read_block(uint32_t i, raw_hdr_t *h)
{
    if (sd_read(s_file.first + i, s_blk) != 0) return 0u;
    memcpy(h, s_blk, sizeof *h);
    memset(s_blk + offsetof(raw_hdr_t, crc), 0, sizeof h->crc);
    return (uint8_t)(h->magic == RAW_BLOCK_MAGIC && h->id == s_id && h->crc == log_crc16(s_blk, RAW_BLOCK));
}

/* where the ring goes on: the numbers grow by one up to the last block written */
static void find_end(void)
{
    raw_hdr_t h;
    uint32_t in = 1u, out = s_file.blocks;                   /* in: written in this turn, out: not */
    s_n = 0u;
    s_session = 0u;
    if (!read_block(1u, &h)) {                               /* empty, or the supply went during the first block of a turn */
        if (read_block(s_file.blocks - 1u, &h)) { s_n = h.n + 1u; s_session = h.session; }
        return;
    }
    const uint32_t first = h.n;
    s_n = first + 1u;
    s_session = h.session;
    while (out - in > 1u) {
        const uint32_t mid = in + (out - in) / 2u;
        if (read_block(mid, &h) && h.n == first + mid - 1u) { in = mid; s_n = h.n + 1u; s_session = h.session; }
        else out = mid;
    }
}

static int32_t new_file(const card_file_t *f)
{
    const raw_file_t h = { RAW_FILE_MAGIC, s_cyc() ^ sd_id(), RAW_FORMAT };
    memset(s_blk, 0, sizeof s_blk);
    memcpy(s_blk, &h, sizeof h);
    return sd_write(f->first, s_blk);
}

static log_card_t prepare(void)
{
    static const card_spec_t spec = { RAW_FILE_NAME, "ACWINGR.NEW", RAW_FILE_BYTES, RAW_FILE_LEAST, new_file };
    raw_file_t h;
    card_file_t f;
    const log_card_t s = card_file_get(&spec, &f);
    if (s != LOG_CARD_OK) return s;
    if (sd_read(f.first, s_blk) != 0) return LOG_CARD_ERROR;
    memcpy(&h, s_blk, sizeof h);
    if (h.magic != RAW_FILE_MAGIC || h.format != RAW_FORMAT) return LOG_CARD_BAD_FILE;
    s_file = f;
    s_id = h.id;
    find_end();
    return sd_present() ? LOG_CARD_OK : LOG_CARD_ERROR;
}

/* On the ground, after the flight log has started the card. A card that is refused is asked again only after its next start */
static void get_file(uint32_t now)
{
    const uint8_t again = (uint8_t)(s_state == LOG_CARD_ERROR && now - s_tried_ms >= RETRY_MS);
    if (log_file_state() != LOG_CARD_OK || !sd_present() || (s_tried && s_starts == sd_starts() && !again)) return;
    s_tried = 1u;
    s_tried_ms = now;
    s_starts = sd_starts();
    s_file.blocks = 0u;
    s_state = prepare();
    if (s_state != LOG_CARD_OK) s_file.blocks = 0u;
}

/* ------------------------------------------------------------ consumer */
/* the ImuTask has the higher priority: it is never in the middle of a put here */
static void start_rec(void)
{
    s_head = s_tail = s_lost = s_bursts = 0u;
    s_seq[0] = s_seq[1] = 0u;
    s_session++;
    open_block();
    put_info();
    SPSC_BARRIER();
    s_on = 1u;
}

static void stop_rec(void)
{
    s_on = 0u;
    SPSC_BARRIER();
    if (s_used && s_head - s_tail < RAW_RING) close_block();
    s_used = 0u;
}

static void drain(void)
{
    for (uint32_t k = 0; k < BURST && s_tail != s_head; ++k) {
        SPSC_BARRIER();
        uint8_t *const b = AT(s_tail);
        raw_hdr_t h;
        memcpy(&h, b, sizeof h);
        h.magic = RAW_BLOCK_MAGIC;
        h.id = s_id;
        h.n = s_n;
        h.session = s_session;
        memcpy(b, &h, sizeof h);
        h.crc = log_crc16(b, RAW_BLOCK);
        memcpy(b, &h, sizeof h);
        if (sd_write(s_file.first + 1u + s_n % (s_file.blocks - 1u), b) != 0) { s_file.blocks = 0u; return; }
        s_n++;
        SPSC_BARRIER();
        s_tail = s_tail + 1u;
    }
}

void raw_log_step(uint32_t now, uint8_t armed)
{
    if (!armed) {
        s_mode = (uint8_t)PARAM(P_RAW_LOG);
        if (s_was_armed) { s_disarm_ms = now; s_post = 1u; }
        if (now - s_disarm_ms >= RAW_POSTROLL_MS) s_post = 0u;
    }
    s_was_armed = armed;

    if (s_file.blocks && s_starts != sd_starts()) s_file.blocks = 0u;          /* started again: maybe another card */
    if (!s_file.blocks) {
        s_on = 0u;
        s_tail = s_head;
        s_used = 0u;
        if (armed || !s_mode) return;
        get_file(now);
        if (!s_file.blocks) return;
    }
    const uint8_t want = (uint8_t)(s_mode == 2u || (s_mode == 1u && (armed || s_post)));
    if (want && !s_on && s_tail == s_head) start_rec();
    if (!want && s_on) stop_rec();
    drain();
}

void raw_log_state(raw_state_t *o)
{
    *o = (raw_state_t){ s_state, s_on, s_session, s_lost, s_ring_max };
}
