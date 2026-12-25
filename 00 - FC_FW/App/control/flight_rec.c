/**
 * @file  flight_rec.c
 */
#include "flight_rec.h"
#include <string.h>

void fr_arm(fr_t *r) { memset(r, 0, sizeof *r); }

void fr_silence(fr_t *r, uint8_t counts, uint32_t silence_ms)
{
    if (!counts) { r->in_gap = 0u; return; }
    if (silence_ms > r->longest_ms) r->longest_ms = (uint16_t)(silence_ms > 0xFFFFu ? 0xFFFFu : silence_ms);
    const uint8_t gap = (uint8_t)(silence_ms > FR_GAP_MS);
    if (gap && !r->in_gap && r->gaps < 0xFFu) r->gaps++;
    r->in_gap = gap;
}

void fr_cause(fr_t *r, uint8_t cause) { r->cause = cause; }

void fr_landing(fr_t *r, uint8_t landing)
{
    if (landing && !r->landing) r->reason = r->cause;
    r->landing = landing;
    r->cause = FR_NONE;
}

void fr_put_down(fr_t *r) { r->reason = FR_PILOT; }

int32_t fr_pack(const fr_t *r, uint32_t bridge_resets)
{
    const uint32_t b = (bridge_resets > 7u) ? 7u : bridge_resets;
    return (int32_t)((uint32_t)r->longest_ms | ((uint32_t)r->gaps << 16) | ((uint32_t)(r->reason & 0x0Fu) << 24) | (b << 28));
}
