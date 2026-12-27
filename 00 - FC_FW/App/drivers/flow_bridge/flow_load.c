/**
 * @file  flow_load.c
 */
#include "flow_load.h"
#include <string.h>

#define ACK          0x79u
#define BUSY         0x76u
#define BLOCK        128u
#define HEAD         8u                  /* written last: one write of the flash, so it is there or it is not */
#define FRAME_MAX    (BLOCK + 2u)
#define ACK_MS       200u
#define ERASE_MS     3000u
#define SYNC_FRAMES  2u

/* one command: up to three frames, each with its answer, then the data that the chip sends */
typedef enum { OP_SYNC = 0, OP_ID, OP_ERASE, OP_WRITE, OP_READ, OP_GO } op_t;
typedef enum { PH_SEND = 0, PH_ACK, PH_DATA, PH_LAST_ACK } phase_t;

static struct {
    sensor_bus_t bus;
    flow_image_t img;
    flow_load_state_t state;
    uint8_t  asks, tries, foreign;
    op_t     op;
    phase_t  phase;
    uint8_t  frame;                      /* of this command */
    uint32_t at, n;                      /* block being written or read back */
    uint32_t t0;                         /* when the frame was sent */
    uint32_t written;
} s;

/* ------------------------------------------------------------ image */
static uint8_t image_good(const flow_image_t *i)
{
    return (uint8_t)(i && i->data && i->len > FLOW_IMAGE_ID + 8u && i->len <= FLOW_IMAGE_MAX && memcmp(i->data + FLOW_IMAGE_ID, "ACWF", 4) == 0);
}

void flow_load_init(const sensor_bus_t *rom, const flow_image_t *img)
{
    memset(&s, 0, sizeof s);
    if (rom->recv && rom->write && image_good(img)) { s.bus = *rom; s.img = *img; }
}

/* ------------------------------------------------------------ frames */
static uint8_t sum(const uint8_t *b, uint32_t n)
{
    uint8_t x = 0u;
    for (uint32_t i = 0; i < n; ++i) x ^= b[i];
    return x;
}

static uint32_t command(uint8_t *b, uint8_t c) { b[0] = c; b[1] = (uint8_t)~c; return 2u; }

static uint32_t address(uint8_t *b, uint32_t a)
{
    b[0] = (uint8_t)(a >> 24); b[1] = (uint8_t)(a >> 16); b[2] = (uint8_t)(a >> 8); b[3] = (uint8_t)a;
    b[4] = sum(b, 4u);
    return 5u;
}

/* past the end of the image: as erased */
static uint8_t image_byte(uint32_t i) { return i < s.img.len ? s.img.data[i] : 0xFFu; }

static uint32_t block(uint8_t *b)
{
    b[0] = (uint8_t)(s.n - 1u);
    for (uint32_t i = 0; i < s.n; ++i) b[1u + i] = image_byte(s.at + i);
    b[1u + s.n] = sum(b, 1u + s.n);
    return s.n + 2u;
}

static uint32_t page_count(uint8_t *b) { b[0] = 0u; b[1] = FLOW_PAGES - 1u; b[2] = sum(b, 2u); return 3u; }

/* page 0 first: from there on the chip counts as empty */
static uint32_t page_list(uint8_t *b)
{
    for (uint8_t p = 0; p < FLOW_PAGES; ++p) { b[2u * p] = 0u; b[2u * p + 1u] = p; }
    b[2u * FLOW_PAGES] = sum(b, 2u * FLOW_PAGES);
    return 2u * FLOW_PAGES + 1u;
}

/* frame k of the command; 0 = it has no more */
static uint32_t build(uint8_t *b, uint8_t k)
{
    static const uint8_t code[] = { [OP_ID] = 0x02u, [OP_ERASE] = 0x45u, [OP_WRITE] = 0x32u, [OP_READ] = 0x11u, [OP_GO] = 0x21u };
    /* wrong in every state, as a command and as a length: the chip refuses it and listens for a command again */
    if (s.op == OP_SYNC) { b[0] = b[1] = 0xFFu; return k < SYNC_FRAMES ? 2u : 0u; }
    if (k == 0u) return command(b, code[s.op]);
    if (s.op == OP_ID) return 0u;
    if (k == 1u) return s.op == OP_ERASE ? page_count(b) : address(b, FLOW_FLASH_ADDR + (s.op == OP_GO ? 0u : s.at));
    if (k > 2u) return 0u;
    switch (s.op) {
    case OP_ERASE: return page_list(b);
    case OP_WRITE: return block(b);
    case OP_READ:  return command(b, (uint8_t)(s.n - 1u));
    default:       return 0u;
    }
}

/* ------------------------------------------------------------ order of the commands */
static void begin(op_t op) { s.op = op; s.phase = PH_SEND; s.frame = 0u; }

static void failed(void)
{
    if (s.foreign || s.tries >= FLOW_LOAD_TRIES) { s.state = FLOW_LOAD_FAILED; return; }
    s.tries++;
    begin(OP_SYNC);
}

static void next_block(void)
{
    if (s.at == 0u) { begin(OP_GO); return; }                       /* the head was the last one */
    s.written += s.n;
    s.at += s.n;
    s.n = BLOCK;
    if (s.at >= s.img.len) { s.at = 0u; s.n = HEAD; }
    begin(OP_WRITE);
}

static void op_done(void)
{
    switch (s.op) {
    case OP_SYNC:  begin(OP_ID); break;
    case OP_ID:    begin(OP_ERASE); break;
    case OP_ERASE: s.at = HEAD; s.n = BLOCK - HEAD; s.written = 0u; begin(OP_WRITE); break;
    case OP_WRITE: begin(OP_READ); break;
    case OP_READ:  next_block(); break;
    case OP_GO:    s.state = FLOW_LOAD_DONE; break;
    }
}

/* ------------------------------------------------------------ one transaction */
static void send(uint32_t now)
{
    uint8_t b[FRAME_MAX];
    const uint32_t n = build(b, s.frame);
    s.t0 = now;
    if (s.bus.write(s.bus.handle, b[0], b + 1, (uint16_t)(n - 1u)) != 0 && s.op != OP_SYNC) { failed(); return; }
    s.phase = PH_ACK;
}

static uint32_t patience(void) { return s.op == OP_ERASE && s.frame == 2u ? ERASE_MS : ACK_MS; }

static uint8_t has_data(void) { return (uint8_t)(s.op == OP_ID || s.op == OP_READ); }

static void acknowledged(void)
{
    uint8_t b[FRAME_MAX];
    if (s.phase == PH_LAST_ACK) { op_done(); return; }
    s.frame++;
    if (build(b, s.frame) != 0u) s.phase = PH_SEND;
    else if (has_data()) s.phase = PH_DATA;
    else op_done();
}

/* no answer and "busy" are the same: not yet */
static void take_ack(uint32_t now)
{
    uint8_t a = BUSY;
    const uint8_t late = (uint8_t)(now - s.t0 > patience());
    if (s.bus.recv(s.bus.handle, &a, 1u) != 0) a = BUSY;
    if (s.op == OP_SYNC) { if (a != BUSY || late) acknowledged(); return; }     /* any answer will do */
    if (a == ACK) acknowledged();
    else if (a != BUSY || late) failed();
}

static uint8_t id_good(const uint8_t *b) { return (uint8_t)(b[0] == 1u && b[1] == (FLOW_CHIP_ID >> 8) && b[2] == (FLOW_CHIP_ID & 0xFFu)); }

static uint8_t block_good(const uint8_t *b)
{
    for (uint32_t i = 0; i < s.n; ++i) if (b[i] != image_byte(s.at + i)) return 0u;
    return 1u;
}

static void take_data(uint32_t now)
{
    uint8_t b[BLOCK];
    const uint16_t n = (uint16_t)(s.op == OP_ID ? 3u : s.n);
    if (s.bus.recv(s.bus.handle, b, n) != 0) { if (now - s.t0 > ACK_MS) failed(); return; }
    if (s.op == OP_READ) { if (block_good(b)) op_done(); else failed(); return; }
    if (!id_good(b)) { s.foreign = 1u; failed(); return; }
    s.phase = PH_LAST_ACK;
}

void flow_load_step(uint32_t now)
{
    if (s.state != FLOW_LOAD_RUNNING) return;
    if (s.phase == PH_SEND) send(now);
    else if (s.phase == PH_DATA) take_data(now);
    else take_ack(now);
}

/* ------------------------------------------------------------ from outside */
uint8_t flow_load_wants(const flow_t *f)
{
    if (!s.img.data || s.asks >= FLOW_LOAD_ASKS || s.state == FLOW_LOAD_FAILED) return 0u;
    if (!f->fw[0] && !f->fw[1] && !f->fw[2]) return 0u;              /* 1.0: it does not know the command */
    return (uint8_t)(memcmp(f->fw, s.img.data + FLOW_IMAGE_ID + 4u, 3u) != 0);
}

void flow_load_ask(flow_t *f)
{
    s.asks++;
    if (flow_enter_rom(f) == 0) s.state = FLOW_LOAD_ASKED;
}

uint8_t flow_load_start(void)
{
    if (!s.img.data || s.state == FLOW_LOAD_FAILED || s.state == FLOW_LOAD_RUNNING) return 0u;
    if (s.tries >= FLOW_LOAD_TRIES) { s.state = FLOW_LOAD_FAILED; return 0u; }
    s.tries++;
    s.state = FLOW_LOAD_RUNNING;
    s.written = 0u;
    begin(OP_SYNC);
    return 1u;
}

uint8_t flow_load_busy(void)            { return (uint8_t)(s.state == FLOW_LOAD_RUNNING); }
flow_load_state_t flow_load_state(void) { return s.state; }
uint8_t flow_load_percent(void)         { return s.img.len ? (uint8_t)(s.written >= s.img.len ? 100u : 100u * s.written / s.img.len) : 0u; }
