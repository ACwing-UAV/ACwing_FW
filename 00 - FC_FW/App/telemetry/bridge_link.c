/**
 * @file  bridge_link.c
 * @brief Frames of the flight MCU <-> BLE bridge link (see bridge_link.h).
 */
#include "bridge_link.h"
#include "telemetry.h"
#include "proto_v2.h"
#include <string.h>

_Static_assert(BL_RAW_MAX < 254u, "one COBS code byte per frame");

/* ------------------------------------------------------------ COBS */
/* n < 254: always n + 1 bytes, none of them zero */
static uint16_t cobs_encode(const uint8_t *in, uint16_t n, uint8_t *out)
{
    uint16_t code = 0u, w = 1u;                    /* out[code] = distance to the next zero */
    for (uint16_t i = 0; i < n; ++i) {
        if (in[i]) { out[w++] = in[i]; continue; }
        out[code] = (uint8_t)(w - code);
        code = w++;
    }
    out[code] = (uint8_t)(w - code);
    return w;
}

/* in place (the output never overtakes the input); returns the length, 0 on a code that points outside */
static uint16_t cobs_decode(uint8_t *b, uint16_t n)
{
    uint16_t r = 0u, w = 0u;
    while (r < n) {
        const uint8_t code = b[r++];
        const uint16_t run = (uint16_t)(code - 1u);
        if (code == 0u || run > n - r) return 0u;
        for (uint16_t k = 0; k < run; ++k) b[w++] = b[r++];
        if (r < n && code != 0xFFu) b[w++] = 0u;
    }
    return w;
}

/* ------------------------------------------------------------ sender */
uint16_t bl_encode(uint8_t type, uint8_t ctr, uint32_t age_ms, const void *payload, uint16_t len,
                   uint8_t *out, uint16_t cap)
{
    if (len > BL_PAYLOAD_MAX || cap < len + BL_RAW_OVERHEAD + 3u || (len && !payload)) return 0u;
    uint8_t raw[BL_RAW_MAX];
    raw[0] = type;
    raw[1] = ctr;
    bl_wr16(&raw[2], (uint16_t)(age_ms > 0xFFFFu ? 0xFFFFu : age_ms));
    if (len) memcpy(&raw[4], payload, len);
    bl_wr16(&raw[4u + len], tlm_crc16(raw, 4u + (size_t)len));
    out[0] = 0u;
    const uint16_t n = cobs_encode(raw, (uint16_t)(len + BL_RAW_OVERHEAD), &out[1]);
    out[1u + n] = 0u;
    return (uint16_t)(n + 2u);
}

/* ------------------------------------------------------------ receiver */
void bl_rx_init(bl_rx_t *r) { memset(r, 0, sizeof *r); }

static void count_gap(bl_rx_t *r, uint8_t ctr)
{
    if (r->have_ctr) r->lost += (uint8_t)(ctr - r->last_ctr - 1u);
    r->have_ctr = 1u;
    r->last_ctr = ctr;
}

static int frame_end(bl_rx_t *r, bl_frame_t *f)
{
    const uint16_t enc = r->n;
    const uint8_t  over = r->over;
    r->n = 0u; r->over = 0u;
    if (!enc && !over) return 0;                   /* 00 00: nothing between two limits */
    const uint16_t n = over ? 0u : cobs_decode(r->buf, enc);
    if (n < BL_RAW_OVERHEAD || n > BL_RAW_MAX ||
        tlm_crc16(r->buf, n - 2u) != bl_rd16(&r->buf[n - 2u])) { r->bad++; return 0; }
    r->frames++;
    count_gap(r, r->buf[1]);
    f->type = r->buf[0];
    f->ctr = r->buf[1];
    f->age_ms = bl_rd16(&r->buf[2]);
    f->payload = &r->buf[4];
    f->len = (uint8_t)(n - BL_RAW_OVERHEAD);
    return 1;
}

int bl_rx_byte(bl_rx_t *r, uint8_t byte, bl_frame_t *f)
{
    if (byte == 0u) return frame_end(r, f);
    if (r->n >= sizeof r->buf) r->over = 1u;
    else r->buf[r->n++] = byte;
    return 0;
}

/* ------------------------------------------------------------ commands */
uint32_t bl_age_limit(uint8_t op)
{
    switch (op) {
    case PV2_OP_RC: case PV2_OP_HEARTBEAT: case PV2_OP_VELOCITY:
        return BL_AGE_RC_MS;
    case PV2_OP_ARM: case PV2_OP_TAKEOFF: case PV2_OP_LAUNCH: case PV2_OP_FLIP: case PV2_OP_MOTOR_TEST: case PV2_OP_STAND:
    case PV2_OP_GUIDED: case PV2_OP_MOVE:
        return BL_AGE_START_MS;
    default:
        return BL_AGE_NO_LIMIT;
    }
}

uint8_t bl_is_kill(const uint8_t *c, uint16_t len)
{
    return (uint8_t)(c && len >= 6u && c[0] == PV2_OP_KILL && memcmp(&c[2], "KILL", 4u) == 0);
}

/* ------------------------------------------------------------ STATUS */
void bl_status_put(const bl_status_t *s, uint16_t rx_end, uint16_t limit, uint8_t o[BL_STATUS_LEN])
{
    o[0] = s->ble_state;
    o[1] = s->reset_cause;
    bl_wr16(&o[2], s->mtu);
    o[4] = (uint8_t)s->rssi;
    memcpy(&o[5], s->fw, 3u);
    bl_wr16(&o[8], rx_end);
    bl_wr16(&o[10], limit);
}

int bl_status_get(const uint8_t *p, uint16_t len, bl_status_t *s, uint16_t *rx_end, uint16_t *limit)
{
    if (len != BL_STATUS_LEN) return 0;
    s->ble_state = p[0];
    s->reset_cause = p[1];
    s->mtu = bl_rd16(&p[2]);
    s->rssi = (int8_t)p[4];
    memcpy(s->fw, &p[5], 3u);
    *rx_end = bl_rd16(&p[8]);
    *limit = bl_rd16(&p[10]);
    return 1;
}
