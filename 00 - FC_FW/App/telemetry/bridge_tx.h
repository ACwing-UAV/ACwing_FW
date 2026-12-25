/**
 * @file  bridge_tx.h
 * @brief One frame at a time on the serial link, and none held on the wire for long. Used by both ends (ADR 0016).
 *
 * With hardware flow control a receiver that does not read stops the transmission in the middle of a frame. The age in
 * the frame was written before: released a second later, an old RC would look fresh. So a frame not gone within LTX_STUCK_MS
 * (the longest takes 1.3 ms) is cut. A byte LTX_SPOIL goes before the next one: without it, a frame cut just before its
 * last 00 would be whole, and the 00 of the next one would close it: accepted, and late.
 *
 * ltx_step in one context (the sender thread), ltx_done in the interrupt. No HAL, no RTOS.
 */
#ifndef BRIDGE_TX_H
#define BRIDGE_TX_H

#include "bridge_link.h"

#define LTX_STUCK_MS 5u
#define LTX_SPOIL    0xFFu    /**< in COBS: "254 bytes follow", never true at the end of a frame */

typedef struct {
    /** next frame to send, 0 = none; cap = BL_WIRE_MAX */
    uint16_t (*next)(uint32_t now_ms, uint8_t *out, uint16_t cap);
    void (*start)(const uint8_t *data, uint16_t n);     /**< data stays valid until ltx_done or stop() */
    /** After it no ltx_done for that frame, and no byte of it may still leave: not even the one that the UART has
     *  already taken and holds because of CTS. It can be the last 00. */
    void (*stop)(void);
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
/** Every ms, at the end of a frame and when there is something new to send */
void ltx_step(ltx_t *x, uint32_t now_ms);
/** The last bit has left the pin (transmission complete of the UART, not the end of the DMA) */
void ltx_done(ltx_t *x);

#endif /* BRIDGE_TX_H */
