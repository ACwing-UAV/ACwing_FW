/**
 * @file  bridge_load.c
 */
#include "bridge_load.h"
#include <string.h>

#define ACK        0x79u
#define PULSE_MS   10u
#define ROM_MS     100u             /* from the reset to the first byte */
#define GO_MS      100u             /* the new firmware clears the flag "flash empty" (05 - BRIDGE_FW, rom_boot.c) */
#define ANSWER_MS  500u
#define ERASE_MS   5000u
#define ERASE_MAX  8u               /* pages of one command */

typedef enum { ST_IDLE = 0, ST_RESET, ST_ROM, ST_OP, ST_GO, ST_LEAVE } step_t;
/* one command: up to three frames, each with its answer; the data come with the last answer */
typedef enum { OP_SYNC = 0, OP_ID, OP_CHECK, OP_ERASE, OP_WRITE, OP_READ, OP_GO } op_t;

static struct {
    brl_port_t  port;
    const brl_image_t *img;
    volatile brl_state_t state;
    step_t   step;
    op_t     op;
    uint8_t  frame;
    volatile uint8_t sending;
    uint32_t t0;
    uint32_t at;                    /* block, or first page of an erase */
    uint32_t done;
    brl_state_t end;
    volatile uint32_t got;          /* written by the interrupt */
    uint8_t  tx[BRL_FRAME_MAX];
    uint8_t  rx[BRL_BLOCK + 1u];
} s;

void brl_init(const brl_port_t *port, const brl_image_t *img)
{
    memset(&s, 0, sizeof s);
    s.port = *port;
    if (img && img->data && img->len > BRL_BLOCK && img->len <= BRL_IMAGE_MAX) s.img = img;
}

/* ------------------------------------------------------------ frames */
static uint8_t sum(const uint8_t *b, uint32_t n)
{
    uint8_t x = 0u;
    for (uint32_t i = 0; i < n; ++i) x ^= b[i];
    return x;
}

static uint16_t command(uint8_t c) { s.tx[0] = c; s.tx[1] = (uint8_t)~c; return 2u; }

static uint16_t address(uint32_t a)
{
    s.tx[0] = (uint8_t)(a >> 24); s.tx[1] = (uint8_t)(a >> 16); s.tx[2] = (uint8_t)(a >> 8); s.tx[3] = (uint8_t)a;
    s.tx[4] = sum(s.tx, 4u);
    return 5u;
}

static uint32_t pages(void) { return (s.img->len + BRL_PAGE - 1u) / BRL_PAGE; }
static uint32_t pages_now(void) { const uint32_t n = pages() - s.at; return n > ERASE_MAX ? ERASE_MAX : n; }

static uint16_t page_list(void)
{
    const uint32_t n = pages_now();
    s.tx[0] = 0u; s.tx[1] = (uint8_t)(n - 1u);
    for (uint32_t i = 0; i < n; ++i) { s.tx[2u + 2u * i] = (uint8_t)((s.at + i) >> 8); s.tx[3u + 2u * i] = (uint8_t)(s.at + i); }
    s.tx[2u + 2u * n] = sum(s.tx, 2u + 2u * n);
    return (uint16_t)(3u + 2u * n);
}

/* past the end of the image: as erased */
static uint8_t image_byte(uint32_t i) { return i < s.img->len ? s.img->data[i] : 0xFFu; }

static uint16_t block(void)
{
    s.tx[0] = (uint8_t)(BRL_BLOCK - 1u);
    for (uint32_t i = 0; i < BRL_BLOCK; ++i) s.tx[1u + i] = image_byte(s.at + i);
    s.tx[1u + BRL_BLOCK] = sum(s.tx, 1u + BRL_BLOCK);
    return BRL_BLOCK + 2u;
}

/* frame k of the command; 0 = it has no more */
static uint16_t build(uint8_t k)
{
    static const uint8_t code[] = { [OP_ID] = 0x02u, [OP_CHECK] = 0x11u, [OP_ERASE] = 0x44u, [OP_WRITE] = 0x31u, [OP_READ] = 0x11u, [OP_GO] = 0x21u };
    if (s.op == OP_SYNC) { s.tx[0] = 0x7Fu; return k ? 0u : 1u; }       /* it measures the baud rate on this byte */
    if (k == 0u) return command(code[s.op]);
    if (s.op == OP_ID) return 0u;
    if (s.op == OP_ERASE) return k == 1u ? page_list() : 0u;
    if (k == 1u) return address(BRL_FLASH_ADDR + (s.op == OP_GO ? 0u : s.at));
    if (k > 2u || s.op == OP_GO) return 0u;
    return s.op == OP_WRITE ? block() : command((uint8_t)(BRL_BLOCK - 1u));
}

/* bytes of the answer to the frame just sent, with its ACK */
static uint32_t expected(void)
{
    if (s.op == OP_ID) return 5u;                                       /* ACK, 1, two bytes, ACK */
    if ((s.op == OP_READ || s.op == OP_CHECK) && s.frame == 2u) return 1u + BRL_BLOCK;
    return 1u;
}

/* ------------------------------------------------------------ order of the commands */
static void send(uint32_t now)
{
    const uint16_t n = build(s.frame);
    s.got = 0u;
    s.sending = 1u;
    s.t0 = now;
    s.port.start(s.tx, n);
}

static void begin(op_t op, uint32_t now) { s.op = op; s.frame = 0u; send(now); }

/* out of the bootloader: boot pin low and one more reset */
static void leave(brl_state_t end, uint32_t now)
{
    s.port.stop();
    s.sending = 0u;
    s.port.rom(0u);
    s.port.reset(1u);
    s.end = end;
    s.step = ST_LEAVE;
    s.t0 = now;
}

static uint8_t block_good(void)
{
    for (uint32_t i = 0; i < BRL_BLOCK; ++i) if (s.rx[1u + i] != image_byte(s.at + i)) return 0u;
    return 1u;
}

static uint8_t id_good(void) { return (uint8_t)(s.rx[1] == 1u && s.rx[2] == (BRL_CHIP_ID >> 8) && s.rx[3] == (BRL_CHIP_ID & 0xFFu) && s.rx[4] == ACK); }

static void next_block(uint32_t now)
{
    s.done += BRL_BLOCK;
    if (s.at == 0u) { begin(OP_GO, now); return; }                      /* the first block was the last one */
    s.at += BRL_BLOCK;
    if (s.at >= s.img->len) s.at = 0u;
    begin(OP_WRITE, now);
}

static void op_done(uint32_t now)
{
    switch (s.op) {
    case OP_SYNC:  begin(OP_ID, now); break;
    case OP_ID:    if (!id_good()) { leave(BRL_FAILED, now); break; } s.at = 0u; begin(OP_CHECK, now); break;
    case OP_CHECK:
        if (!block_good()) { s.at = 0u; begin(OP_ERASE, now); break; }
        s.at += BRL_BLOCK;
        if (s.at < s.img->len) begin(OP_CHECK, now); else leave(BRL_SAME, now);
        break;
    case OP_ERASE: s.at += pages_now(); if (s.at < pages()) { begin(OP_ERASE, now); break; } s.at = BRL_BLOCK; begin(OP_WRITE, now); break;
    case OP_WRITE: begin(OP_READ, now); break;
    case OP_READ:  if (block_good()) next_block(now); else leave(BRL_FAILED, now); break;
    case OP_GO:    s.step = ST_GO; s.t0 = now; break;
    }
}

static void answer(uint32_t now)
{
    const uint32_t limit = s.op == OP_ERASE && s.frame == 1u ? ERASE_MS : ANSWER_MS;
    if (s.sending || s.got == 0u) { if (now - s.t0 > limit) leave(BRL_FAILED, now); return; }
    if (s.rx[0] != ACK) { leave(BRL_FAILED, now); return; }
    if (s.got < expected()) { if (now - s.t0 > limit) leave(BRL_FAILED, now); return; }
    s.frame++;
    if (build(s.frame) != 0u) send(now);
    else op_done(now);
}

void brl_step(uint32_t now)
{
    const uint32_t t = now - s.t0;
    if (s.state != BRL_RUNNING) return;
    switch (s.step) {
    case ST_RESET: if (t >= PULSE_MS) { s.port.reset(0u); s.step = ST_ROM; s.t0 = now; } break;
    case ST_ROM:   if (t >= ROM_MS) { s.step = ST_OP; begin(OP_SYNC, now); } break;
    case ST_OP:    answer(now); break;
    case ST_GO:    if (t >= GO_MS) leave(BRL_DONE, now); break;
    case ST_LEAVE: if (t >= PULSE_MS) { s.port.reset(0u); s.step = ST_IDLE; s.state = s.end; } break;
    default: break;
    }
}

/* ------------------------------------------------------------ interrupts and callers */
void brl_rx(const uint8_t *d, uint32_t n)
{
    uint32_t g = s.got;
    for (uint32_t i = 0; i < n && g < sizeof s.rx; ++i) s.rx[g++] = d[i];
    s.got = g;
}

void brl_tx_done(void) { s.sending = 0u; }

uint8_t brl_start(uint32_t now)
{
    if (!s.img || !s.port.rom || s.state == BRL_RUNNING) return 0u;
    s.port.stop();
    s.port.rom(1u);
    s.port.reset(1u);
    s.step = ST_RESET;
    s.t0 = now;
    s.done = 0u;
    s.state = BRL_RUNNING;
    return 1u;
}

uint8_t     brl_busy(void)    { return (uint8_t)(s.state == BRL_RUNNING); }
brl_state_t brl_state(void)   { return s.state; }
uint8_t     brl_percent(void) { return s.img && s.done < s.img->len ? (uint8_t)(100u * s.done / s.img->len) : 100u; }
