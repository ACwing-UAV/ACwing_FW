/**
 * @file  link_tx.c
 */
#include "link_tx.h"
#include <string.h>

void ltx_init(ltx_t *x, const ltx_port_t *port)
{
    memset(x, 0, sizeof *x);
    x->port = *port;
}

void ltx_done(ltx_t *x) { x->busy = 0u; }

void ltx_step(ltx_t *x, bwb_t *b, uint32_t now, const bl_status_t *st)
{
    if (x->busy) {
        if ((now - x->t0_ms) < LTX_STUCK_MS) return;
        x->port.stop();
        x->stuck++;
        x->cut = 1u;
        x->busy = 0u;
    }
    const uint16_t n = bwb_next(b, now, st, &x->buf[1], BL_WIRE_MAX);
    if (!n) return;
    x->t0_ms = now;
    x->busy = 1u;                           /* before start(): the frame may end at once */
    x->sent++;
    if (x->cut) {
        x->cut = 0u;
        x->buf[0] = LTX_SPOIL;
        x->port.start(x->buf, (uint16_t)(n + 1u));
    } else {
        x->port.start(&x->buf[1], n);
    }
}
