/**
 * @file  bridge_tx.c
 */
#include "bridge_tx.h"
#include <string.h>

void ltx_init(ltx_t *x, const ltx_port_t *port)
{
    memset(x, 0, sizeof *x);
    x->port = *port;
}

void ltx_done(ltx_t *x) { x->busy = 0u; }

void ltx_step(ltx_t *x, uint32_t now)
{
    if (x->busy) {
        if ((now - x->t0_ms) < LTX_STUCK_MS) return;
        x->stuck++;
        x->port.stop();
        x->cut = 1u;
        x->busy = 0u;
    }
    const uint16_t n = x->port.next(now, &x->buf[1], BL_WIRE_MAX);
    if (!n) return;
    const uint16_t skip = x->cut ? 0u : 1u;
    x->buf[0] = LTX_SPOIL;
    x->cut = 0u;
    x->t0_ms = now;
    x->busy = 1u;                           /* before start(): the frame may end at once */
    x->sent++;
    x->port.start(&x->buf[skip], (uint16_t)(n + 1u - skip));
}
