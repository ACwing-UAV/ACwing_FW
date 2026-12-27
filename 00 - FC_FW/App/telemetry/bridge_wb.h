/**
 * @file  bridge_wb.h
 * @brief The BLE-bridge end of the serial link (ADR 0016): app writes up to the flight MCU, telemetry down.
 *
 * Uplink, in this order of priority:
 *   KILL        one slot. Sent at once, then every BWB_KILL_REPEAT_MS until the flight MCU acknowledges it. Never
 *               dropped for its age, never behind another frame except the one already on the wire (<= 29 B)
 *   RC          one slot: a new frame replaces the old one; older than 100 ms when its turn comes = dropped
 *   commands    queue of BWB_CMDQ, the start commands expire (bl_age_limit). A KILL overtakes the queue: the start
 *               commands (ARM, TAKEOFF ...) written before it are dropped, or they would arrive after it
 *   HEARTBEAT   of the app: one slot, as RC
 *   STATUS      the bridge's own, 10 Hz, only while the caller says the bridge is healthy (bridge_sup.h)
 *   CREDIT      when the downlink window has opened by BWB_CREDIT_STEP
 *   FW_DATA     queue of BWB_BULKQ long writes, for a firmware update; full = dropped, the app sends them again
 * The bridge never creates or repeats RC or HEARTBEAT (F3).
 *
 * The arrival time must be taken as early as possible: in the interrupt that signals the event of the radio core.
 * Taken later (in the BLE thread), a blocked thread makes old frames look fresh.
 *
 * Contexts (one each, any priorities):
 *   writer   bwb_on_write                        the BLE event thread
 *   sender   bwb_next                            the owner of the UART transmission (interrupt or thread)
 *   receiver bwb_rx                              the UART reception (interrupt)
 *   notifier bwb_data_peek / consume / discard   the BLE TX thread
 */
#ifndef BRIDGE_WB_H
#define BRIDGE_WB_H

#include "bridge_link.h"
#include "spsc.h"

#define BWB_CMDQ            8u       /**< power of 2 */
#define BWB_BULKQ           4u       /**< power of 2 */
#define BWB_RING            1024u    /**< downlink bytes waiting for the radio, power of 2 (<= 16384) */
#define BWB_KILL_REPEAT_MS  5u
#define BWB_STATUS_MS       100u
#define BWB_CREDIT_STEP     256u
#define BWB_AHEAD_MAX_MS    20u      /**< an arrival this much newer than the sender's 'now' is just fresh; more = another clock */

typedef struct {
    uint32_t t_ms;                   /**< arrival, bridge clock */
    uint32_t kills;                  /**< KILLs written before this command */
    uint8_t  len;
    uint8_t  b[BL_CMD_MAX];
} bwb_cmd_t;

typedef struct { uint8_t len; uint8_t b[BL_CHUNK_MAX]; } bwb_bulk_t;

/** latest-value slot: the writer never waits, the reader takes each value once */
typedef struct {
    volatile uint32_t seq;           /**< odd: write in progress; 0: never written */
    uint32_t          taken;         /**< reader only: seq of the last value taken */
    bwb_cmd_t         v;
} bwb_slot_t;

typedef struct {
    /* writer -> sender */
    bwb_slot_t kill, rc, hb;
    spsc_t     cmdq;
    uint8_t    cmdq_buf[BWB_CMDQ * sizeof(bwb_cmd_t)];
    spsc_t     bulkq;
    uint8_t    bulkq_buf[BWB_BULKQ * sizeof(bwb_bulk_t)];
    /* sender */
    uint8_t    tx_ctr;
    uint32_t   kill_ms, status_ms;
    uint8_t    status_ever;
    uint16_t   limit_sent;
    volatile uint32_t kill_sent;     /**< bit 16: a KILL has been sent; bits 0..15 its gen */
    /* receiver -> sender */
    volatile uint32_t kill_acked;    /**< same coding */
    /* receiver -> notifier */
    bl_rx_t    rx;
    uint8_t    ring[BWB_RING];
    volatile uint32_t head, tail;
    volatile uint16_t rx_end;        /**< stream offset after the last DATA */
    /* diagnostics */
    uint32_t   cmd_full;             /**< commands refused: queue full (writer)    */
    uint32_t   bulk_full;            /**< FW_DATA dropped: queue full or too long (writer) */
    uint32_t   stale;                /**< frames dropped for their age (sender)    */
    uint32_t   killed;               /**< start commands dropped by a KILL (sender) */
    uint32_t   data_drop;            /**< DATA without room or malformed (receiver) */
} bwb_t;

void     bwb_init(bwb_t *b);
/** A CMD write of the app, any length and content. */
void     bwb_on_write(bwb_t *b, const uint8_t *cmd, uint16_t len, uint32_t t_arrival_ms);
/** Next frame for the wire (cap >= BL_WIRE_MAX), 0 = nothing now. Call after bwb_on_write, when a transmission ends,
 * and every ms or so. st = NULL while the bridge is not healthy: no STATUS, and the flight MCU resets the bridge. */
uint16_t bwb_next(bwb_t *b, uint32_t now_ms, const bl_status_t *st, uint8_t *out, uint16_t cap);
void     bwb_rx(bwb_t *b, const uint8_t *data, uint32_t n);
uint8_t  bwb_kill_pending(const bwb_t *b);

/** Bytes for the next notification, without removing them; consume(n) with n <= the bytes seen. */
uint16_t bwb_data_peek(const bwb_t *b, uint8_t *dst, uint16_t max);
void     bwb_data_consume(bwb_t *b, uint16_t n);
void     bwb_data_discard(bwb_t *b);        /**< no subscriber: drop everything */

#endif /* BRIDGE_WB_H */
