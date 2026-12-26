/**
 * @file  rc_gone.c
 * @brief No sticks with the link up (see rc_gone.h).
 */
#include "rc_gone.h"
#include "hover_timeout.h"
#include "proto_v2.h"

void rcg_reset(rcg_t *g) { g->ms = 0u; g->holding = 0u; }

static uint8_t back(rcg_t *g, uint8_t autom)
{
    const uint8_t mine = (uint8_t)(g->holding && autom == PV2_AUTO_HOLD);
    rcg_reset(g);
    return mine ? RCG_BACK : RCG_NONE;
}

uint8_t rcg_step(rcg_t *g, const rcg_in_t *in)
{
    if (!in->watched) { rcg_reset(g); return RCG_NONE; }
    if (!in->stale) return back(g, in->autom);
    if (!in->link) return RCG_NONE;
    if (g->holding && in->autom != PV2_AUTO_HOLD) rcg_reset(g);          /* replaced: the time starts again */
    if (!g->holding && in->autom != PV2_AUTO_NONE) { g->ms = 0u; return RCG_NONE; }
    g->ms += in->dt_ms;
    if (g->holding) {
        if (!ht_over(g->ms, in->hover_s)) return RCG_NONE;
        rcg_reset(g);
        return RCG_LAND;
    }
    if (g->ms <= RCG_HOLD_MS) return RCG_NONE;
    g->holding = 1u;
    return RCG_HOLD;
}
