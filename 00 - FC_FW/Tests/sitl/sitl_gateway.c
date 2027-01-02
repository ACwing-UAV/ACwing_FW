/**
 * @file  sitl_gateway.c
 * @brief What the phone will do for a program on a PC (ADR 0034): it passes on the orders, and only while the pilot allows them.
 *
 * A program writes CMD frames on the virtual port, as on the USB port of the drone. MOVE, VELOCITY, LAND and HOLD go to the firmware as
 * commands of the phone, in the guided mode alone; everything else is refused here. The answer goes back with the number that the
 * program gave. The arming and the guided mode itself belong to the pilot.
 */
#include "sitl.h"
#include "fc_core.h"
#include "proto_v2.h"
#include "telemetry.h"
#include <string.h>

static uint8_t  s_in[6u + PV2_CMD_MAX_LEN];
static size_t   s_n;
static struct { uint8_t op, phone_seq, seq, open; } s_asked;      /* one at a time, as the programs do */

static void answer(uint8_t op, uint8_t seq, uint8_t result, uint8_t reason)
{
    uint8_t f[16];
    sitl_frame(f, pv2_ack(op, seq, result, reason, f, sizeof f));
}

/* a LAND or a HOLD sent again, because the answer was lost, finds its own action */
static uint8_t allowed(uint8_t op)
{
    fc_state_t f;
    memset(&f, 0, sizeof f);
    fc_snapshot(&f);
    if (op == PV2_OP_LAND && f.autom == PV2_AUTO_LAND) return 1u;
    if (op == PV2_OP_HOLD && f.autom == PV2_AUTO_HOLD) return 1u;
    return (uint8_t)(f.autom == PV2_AUTO_GUIDED);
}

static void order(const uint8_t *p, uint8_t n)
{
    const uint8_t op = p[0], seq = p[1];
    if (op != PV2_OP_MOVE && op != PV2_OP_VELOCITY && op != PV2_OP_LAND && op != PV2_OP_HOLD) { answer(op, seq, PV2_ACK_REJECTED, PV2_R_OTHER_LINK); return; }
    if (!allowed(op)) { answer(op, seq, PV2_ACK_REJECTED, PV2_R_NONE); return; }
    s_asked.op = op; s_asked.seq = seq; s_asked.open = 1u;
    s_asked.phone_seq = phone_send(op, p + 2, (uint8_t)(n - 2u));
}

void gateway_ack(const pv2_ack_t *a)
{
    if (!s_asked.open || a->op != s_asked.op || a->seq != s_asked.phone_seq) return;
    s_asked.open = 0u;
    answer(a->op, s_asked.seq, a->result, a->reason);
}

static void drop(size_t n) { s_n -= n; memmove(s_in, s_in + n, s_n); }

void gateway_bytes(const uint8_t *b, size_t n)
{
    while (n--) {
        s_in[s_n++] = *b++;
        for (;;) {
            if (s_n && (s_in[0] != 0xA5u || (s_n > 1u && s_in[1] != 0x5Au))) { drop(1u); continue; }
            if (s_n > 3u && s_in[3] > PV2_CMD_MAX_LEN) { drop(1u); continue; }          /* noise: no command is so long */
            if (s_n < 4u || s_n < 6u + (size_t)s_in[3]) break;
            const size_t len = s_in[3];
            if (tlm_crc16(s_in + 2, 2u + len) != pv2_rd_u16(s_in + 4u + len)) { drop(1u); continue; }
            if (s_in[2] == PV2_FT_CMD && len >= 2u) order(s_in + 4, (uint8_t)len);
            drop(6u + len);
        }
    }
}
