/**
 * @file  link_tx.h
 * @brief One frame at a time on the wire to the flight MCU, and none held there for long.
 *
 * With hardware flow control a flight MCU that does not read stops the transmission in the middle of a frame. The age in
 * the frame was written before: released a second later, an old RC would look fresh. So a frame not gone within LTX_STUCK_MS
 * (the longest takes 0.15 ms) is cut. A byte LTX_SPOIL goes before the next one: without it, a frame cut just before its
 * last 00 would be whole, and the 00 of the next one would close it: accepted, and late. The KILL is sent again anyway.
 *
 * ltx_step in one context (the sender thread), ltx_done in the interrupt. No HAL, no RTOS.
 */
#ifndef LINK_TX_H
#define LINK_TX_H

#include "bridge_wb.h"

#define LTX_STUCK_MS 5u
#define LTX_SPOIL    0xFFu    /**< in COBS: "254 bytes follow", never true at the end of a frame */

typedef struct {
    void (*start)(const uint8_t *data, uint16_t n);     /**< data stays valid until ltx_done or stop() */
    void (*stop)(void);                                 /**< after it no ltx_done for that frame       */
} ltx_port_t;

typedef struct {
    ltx_port_t port;
    volatile uint8_t busy;
    uint8_t  cut;                /**< the last frame was cut */
    uint32_t t0_ms;
    uint32_t sent, stuck;
    uint8_t  buf[1u + BL_WIRE_MAX];  /**< LTX_SPOIL, frame */
} ltx_t;

void ltx_init(ltx_t *x, const ltx_port_t *port);
/** Every ms, at the end of a frame and after an app write. st: bwb_next() */
void ltx_step(ltx_t *x, bwb_t *b, uint32_t now_ms, const bl_status_t *st);
void ltx_done(ltx_t *x);

#endif /* LINK_TX_H */
