/**
 * @file  bridge_fc.h
 * @brief The flight-MCU end of the serial link (ADR 0016): app commands in, telemetry out.
 *
 * Reception runs in the UART interrupt (character match on 00, so a frame is handled as soon as it is complete):
 *   KILL     sets a latch: the motor output reads bfc_kill_pending() before every frame to the ESCs, without waiting
 *            for a task. The flight core takes the latch, disarms and stays disarmed. The command also goes to the
 *            sink, for its ACK and EVENT;
 *   others   go to the sink with the time the phone's frame arrived at the bridge, on the clock of this MCU: arrival
 *            here minus the age in the frame. That time is what restarts the silence timers of F1. The sink has the
 *            signature of appl_on_cmd_write(). It never goes back: a late command cannot age a newer RC;
 *   too old  (bl_age_limit) are dropped and do NOT restart F1;
 *   STATUS   and CREDIT never restart F1.
 *
 * Transmission: KILL_ACK first and outside the window; then telemetry, only as much as the bridge has room for, so
 * that old frames do not pile up in it and the priorities of tlm_ble.c decide what goes out.
 *
 * Contexts: bfc_rx in the UART interrupt; bfc_next in one place (TX interrupt or thread); the kill latch is taken by
 * the flight core only.
 */
#ifndef BRIDGE_FC_H
#define BRIDGE_FC_H

#include "bridge_link.h"

#define BFC_RESYNC_MS   100u    /**< no DATA sent for this long and the offsets differ: frames were lost */
#define BFC_WINDOW_MAX  16384u  /**< a larger window is not believed */

typedef void     (*bfc_cmd_fn)(const uint8_t *cmd, uint16_t len, uint32_t t_ms);   /**< = appl_on_cmd_write */
typedef uint16_t (*bfc_peek_fn)(uint8_t *dst, uint16_t max);                       /**< = tlm_ble_peek      */
typedef void     (*bfc_consume_fn)(uint16_t n);                                    /**< = tlm_ble_consume   */

typedef struct {
    bfc_cmd_fn     on_cmd;
    bfc_peek_fn    peek;
    bfc_consume_fn consume;
} bfc_cfg_t;

typedef struct {
    bfc_cfg_t cfg;
    /* receiver */
    bl_rx_t   rx;
    uint32_t  app_ms;            /**< newest phone time given to the sink */
    uint8_t   app_ever;
    uint32_t  stale;             /**< app frames dropped for their age    */
    uint32_t  bad_len;           /**< good CRC, impossible content        */
    uint32_t  kills;             /**< KILL frames received, repetitions too */
    uint32_t  kill_ms;           /**< the last one */
    /* receiver -> others */
    volatile uint32_t kill_set;
    volatile uint32_t ack_seq;   /**< +1 per KILL received */
    volatile uint16_t ack_gen;
    volatile uint32_t win;       /**< rx_end << 16 | limit: one atomic word */
    volatile uint32_t win_ms;
    volatile uint8_t  win_ever;
    volatile uint32_t status_seq;    /**< +1 per STATUS: the heartbeat for bridge_sup */
    volatile uint32_t st_lock;       /**< seqlock of st */
    bl_status_t st;
    /* flight core */
    uint32_t  kill_taken;
    /* sender */
    uint8_t   tx_ctr;
    uint32_t  ack_done;
    uint16_t  sent;              /**< stream offset after the last DATA */
    uint32_t  data_ms;
} bfc_t;

void     bfc_init(bfc_t *h, const bfc_cfg_t *cfg);
void     bfc_rx(bfc_t *h, const uint8_t *data, uint32_t n, uint32_t now_ms);

/** The bridge repeats a KILL every 5 ms until its ACK. The same generation again within this time, once taken, is such
 * a repetition: acknowledged, but no new latch (it could stop motors armed again meanwhile). After a longer silence it
 * counts as new: a bridge that restarted counts its generations from the start again. */
#define BFC_KILL_SAME_MS 100u

/** 1 from the reception of a KILL until the flight core has taken it. Read before every motor output. */
uint8_t  bfc_kill_pending(const bfc_t *h);
/** Flight core, once disarmed: releases the latches seen until this call. Returns 1 if there was a KILL. */
uint8_t  bfc_kill_take(bfc_t *h);

/** Next frame for the wire (cap >= BL_WIRE_MAX), 0 = nothing now. chunk_max: bytes of one notification (MTU - 3). */
uint16_t bfc_next(bfc_t *h, uint32_t now_ms, uint16_t chunk_max, uint8_t *out, uint16_t cap);
/** Bytes the bridge can take now */
uint16_t bfc_credit(const bfc_t *h);
/** Last STATUS; 0 if none yet (or being written: ask again) */
int      bfc_status(const bfc_t *h, bl_status_t *s);

#endif /* BRIDGE_FC_H */
