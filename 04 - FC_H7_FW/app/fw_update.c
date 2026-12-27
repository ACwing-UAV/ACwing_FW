/**
 * @file  fw_update.c
 * @brief Reception of a firmware (see fw_update.h).
 */
#include "fw_update.h"
#include "fc_core.h"
#include "spsc.h"
#include <string.h>

#define NO_LINK   0xFFu
#define CMD_HEAD  6u                /* op, seq, offset */
#define TRAILER   (MAP_SLOT1_BYTES - FLASH_SECTOR_BYTES)
_Static_assert((FWU_RING & (FWU_RING - 1u)) == 0u && FWU_RING % FLASH_WORD_BYTES == 0u, "FWU_RING: power of 2");
_Static_assert(MAP_IMAGE_MAX <= TRAILER, "the request of the bootloader has a sector of its own");

static fwu_port_t s_p;
static volatile uint8_t  s_phase, s_error;
static volatile uint8_t  s_stop;    /* the AppTask asks: 1 + error */
static volatile uint8_t  s_gate;    /* link whose data are taken */
static volatile uint32_t s_head;    /* bytes accepted: the offset expected next */
static volatile uint32_t s_tail;    /* bytes written */
static volatile uint8_t  s_erased;  /* sectors */
/* AppTask; the others only read them while an update runs */
static uint32_t s_size;
static uint8_t  s_id[8], s_link, s_hold;
static uint32_t s_seen, s_seen_ms, s_sent_ms, s_sent_next, s_phase_ms;
static uint16_t s_sent_room;
static uint8_t  s_sent_phase;

void fwu_init(const fwu_port_t *port)
{
    s_p = *port;
    s_phase = s_sent_phase = PV2_FW_IDLE;
    s_error = PV2_FWE_NONE;
    s_stop = s_erased = s_hold = 0u;
    s_gate = s_link = NO_LINK;
    s_head = s_tail = s_size = 0u;
    memset(s_id, 0, sizeof s_id);
}

static uint8_t running(uint8_t phase)
{
    return (uint8_t)(phase == PV2_FW_ERASING || phase == PV2_FW_RECEIVING || phase == PV2_FW_CHECKING || phase == PV2_FW_RESTARTING);
}

/* ------------------------------------------------------------ the data: UART interrupt or log task */
static void data(uint8_t link, const uint8_t *c, uint16_t len)
{
    if (s_gate != link || len <= CMD_HEAD) return;
    uint32_t off;
    memcpy(&off, &c[2], sizeof off);
    const uint32_t n = len - CMD_HEAD, h = s_head;
    if (off != h || n > s_size - h || n > FWU_RING - (h - s_tail)) return;
    const uint32_t at = h % FWU_RING, first = n < FWU_RING - at ? n : FWU_RING - at;
    memcpy(&s_p.ring[at], &c[CMD_HEAD], first);
    memcpy(s_p.ring, &c[CMD_HEAD + first], n - first);
    SPSC_BARRIER();
    s_head = h + n;
}
void fwu_data_ble(const uint8_t *c, uint16_t len) { data(FWU_BLE, c, len); }
void fwu_data_usb(const uint8_t *c, uint16_t len) { data(FWU_USB, c, len); }

/* ------------------------------------------------------------ the task that writes */
static void enter(uint8_t phase, uint8_t error)
{
    if (phase != PV2_FW_RECEIVING) s_gate = NO_LINK;
    s_error = error;
    SPSC_BARRIER();
    s_phase = phase;
}

static uint8_t image_sectors(void) { return (uint8_t)((s_size + FLASH_SECTOR_BYTES - 1u) / FLASH_SECTOR_BYTES); }

/* the sector with the request first, then the one with the header: what was there cannot start any more */
static void erase_next(void)
{
    const uint8_t k = s_erased;
    if (s_p.erase(k ? (k - 1u) * FLASH_SECTOR_BYTES : TRAILER) != 0) { enter(PV2_FW_FAILED, PV2_FWE_FLASH); return; }
    s_erased = (uint8_t)(k + 1u);
    if (s_erased <= image_sectors()) return;
    enter(PV2_FW_RECEIVING, PV2_FWE_NONE);
    s_gate = s_link;
}

/* a whole flash word, or the last one filled with ones */
static uint8_t write_next(void)
{
    const uint32_t t = s_tail, have = s_head - t;
    SPSC_BARRIER();
    if (t >= s_size) { enter(PV2_FW_CHECKING, PV2_FWE_NONE); return 1u; }
    if (have < FLASH_WORD_BYTES && t + have < s_size) return 0u;
    const uint32_t n = have < FLASH_WORD_BYTES ? have : FLASH_WORD_BYTES;
    uint32_t w[FLASH_WORD_BYTES / 4u];
    memset(w, 0xFF, sizeof w);
    memcpy(w, &s_p.ring[t % FWU_RING], n);
    if (s_p.program(t, w) != 0) { enter(PV2_FW_FAILED, PV2_FWE_FLASH); return 1u; }
    SPSC_BARRIER();
    s_tail = t + n;
    return 1u;
}

uint8_t fwu_work(void)
{
    const uint8_t phase = s_phase, stop = s_stop;
    if (!running(phase)) return 0u;
    if (stop) {
        enter(stop > 1u ? PV2_FW_FAILED : PV2_FW_IDLE, (uint8_t)(stop - 1u));
        s_stop = 0u;
        return 1u;
    }
    switch (phase) {
    case PV2_FW_ERASING:   erase_next(); return 1u;
    case PV2_FW_RECEIVING: return write_next();
    case PV2_FW_CHECKING:
        if (s_p.check() == 0) enter(PV2_FW_READY, PV2_FWE_NONE);
        else enter(PV2_FW_FAILED, PV2_FWE_IMAGE);
        return 1u;
    default:                        /* RESTARTING: once */
        if (s_error != PV2_FWE_NONE || s_erased == 0u) return 0u;
        if (s_p.request() != 0) enter(PV2_FW_FAILED, PV2_FWE_FLASH);
        else s_erased = 0u;         /* done: the AppTask may restart */
        return 1u;
    }
}

/* ------------------------------------------------------------ AppTask */
static uint8_t refuse(uint8_t why, uint8_t *reason) { *reason = why; return PV2_ACK_REJECTED; }

/* the core refuses to arm from here on; -1 = armed or a motor turns */
static int hold(void)
{
    if (!s_p.still() || fc_flash_begin() != 0) return -1;
    if (!s_p.still()) { fc_flash_end(); return -1; }
    s_hold = 1u;
    return 0;
}

static uint8_t begin(uint8_t link, const uint8_t *p, uint8_t len, uint32_t now, uint8_t *why)
{
    if (len < 12u) return PV2_ACK_INVALID;
    uint32_t size;
    memcpy(&size, p, sizeof size);
    const uint8_t phase = s_phase, same = (uint8_t)(size == s_size && memcmp(&p[4], s_id, sizeof s_id) == 0);
    if (phase == PV2_FW_READY && same) return PV2_ACK_OK;
    if (running(phase)) {
        if (link != s_link) return refuse(PV2_R_OTHER_LINK, why);
        return (same && !s_stop && phase != PV2_FW_RESTARTING) ? PV2_ACK_OK : PV2_ACK_BUSY;
    }
    if (size <= MAP_IMAGE_HEADER || size > MAP_IMAGE_MAX) { *why = PV2_R_OUT_OF_RANGE; return PV2_ACK_INVALID; }
    if (!s_p.confirmed()) return refuse(PV2_R_FW_UNCONFIRMED, why);
    if (hold() != 0) return refuse(PV2_R_ARMED, why);
    s_size = size;
    memcpy(s_id, &p[4], sizeof s_id);
    s_link = link;
    s_head = s_tail = s_seen = 0u;
    s_erased = 0u;
    s_seen_ms = now;
    enter(PV2_FW_ERASING, PV2_FWE_NONE);
    return PV2_ACK_OK;
}

static uint8_t apply(uint8_t link, uint32_t now, uint8_t *why)
{
    if (s_phase != PV2_FW_READY) return PV2_ACK_REJECTED;
    if (hold() != 0) return refuse(PV2_R_ARMED, why);
    s_link = link;
    s_phase_ms = now;
    s_erased = 1u;                  /* the task has something to do */
    enter(PV2_FW_RESTARTING, PV2_FWE_NONE);
    return PV2_ACK_OK;
}

static uint8_t give_up(void)
{
    if (s_phase == PV2_FW_RESTARTING) return PV2_ACK_REJECTED;
    if (running(s_phase)) s_stop = 1u;
    else enter(PV2_FW_IDLE, PV2_FWE_NONE);
    return PV2_ACK_OK;
}

static uint8_t cmd(uint8_t link, uint8_t op, const uint8_t *p, uint8_t len, uint32_t now, uint8_t *why)
{
    switch (op) {
    case PV2_OP_FW_BEGIN: return begin(link, p, len, now, why);
    case PV2_OP_FW_APPLY: return apply(link, now, why);
    case PV2_OP_FW_ABORT: return give_up();
    default:              return PV2_ACK_UNSUPPORTED;
    }
}

static uint8_t busy(void) { return s_hold; }

static uint16_t room(void)
{
    if (s_phase != PV2_FW_RECEIVING) return 0u;
    const uint32_t left = s_size - s_head, free = FWU_RING - (s_head - s_tail);
    const uint32_t r = left < free ? left : free;
    return (uint16_t)(r < FWU_ROOM_MAX ? r : FWU_ROOM_MAX);
}

static void info(uint8_t link, pv2_fw_t *m)
{
    memset(m, 0, sizeof *m);
    m->phase = s_phase;
    m->error = s_error;
    m->flags = s_p.confirmed() ? PV2_FWF_CONFIRMED : 0u;
    m->progress = (uint8_t)(m->phase == PV2_FW_ERASING ? 100u * s_erased / (image_sectors() + 1u) : 100u);
    m->chunk = (uint8_t)(s_p.cmd_max(link) - CMD_HEAD);
    m->room = room();
    m->next = s_head;
    m->size = s_size;
    m->max = MAP_IMAGE_MAX;
    m->board = s_p.board;
    memcpy(m->id, s_id, sizeof m->id);
    memcpy(m->run, s_p.run, sizeof m->run);
}

static void watch(uint8_t phase, uint32_t now)
{
    if (s_hold && !running(phase)) { s_hold = 0u; fc_flash_end(); }
    if (phase == PV2_FW_RESTARTING && now - s_phase_ms >= FWU_RESTART_MS && s_erased == 0u) s_p.restart();
    if (phase != PV2_FW_RECEIVING || s_head != s_seen) { s_seen = s_head; s_seen_ms = now; }
    else if (now - s_seen_ms >= FWU_TIMEOUT_MS && !s_stop) s_stop = 1u + PV2_FWE_TIMEOUT;
}

/* the sender waits for: another phase, room again, its data confirmed */
static uint8_t news(uint8_t phase, uint32_t now)
{
    if (phase != s_sent_phase) return 1u;
    if (!running(phase)) return 0u;
    return (uint8_t)(now - s_sent_ms >= FWU_FRAME_MS || s_head - s_sent_next >= FWU_ACK_BYTES ||
                     (s_sent_room < FWU_ACK_BYTES && room() >= 2u * FWU_ACK_BYTES));
}

static uint8_t step(uint32_t now, uint8_t *link, pv2_fw_t *m)
{
    const uint8_t phase = s_phase;
    watch(phase, now);
    if (s_link == NO_LINK || !news(phase, now)) return 0u;
    *link = s_link;
    info(s_link, m);
    s_sent_phase = phase;
    s_sent_ms = now;
    s_sent_next = m->next;
    s_sent_room = m->room;
    return 1u;
}

const app_fw_t g_fwu = { cmd, busy, step, info };
