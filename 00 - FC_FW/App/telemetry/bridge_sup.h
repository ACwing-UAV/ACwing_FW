/**
 * @file  bridge_sup.h
 * @brief Supervision of the BLE bridge (HANDOVER_INDOOR F4, ADR 0016). Two independent parts:
 *
 *   bsup_*   flight MCU: STATUS missing for 0.5 s -> reset pulse on WB_NRST, at most once every 3 s, also at the
 *            start of the flight MCU (the boot pin of the bridge floats until this MCU drives it). It never touches
 *            the flight: the landing is decided by the silence of the phone (F1);
 *   blive_*  bridge: healthy = the BLE thread has run and the radio core has answered a command within the last
 *            0.3 s. Only then STATUS is sent. A STATUS sent by a timer alone would hide a blocked BLE thread.
 *
 * No HAL, no RTOS: the caller drives the pins. Host-testable.
 */
#ifndef BRIDGE_SUP_H
#define BRIDGE_SUP_H

#include <stdint.h>

/* ---- flight MCU ---- */
#define BSUP_LOST_MS    500u
#define BSUP_PERIOD_MS  3000u   /**< minimum time between two resets */
#define BSUP_PULSE_MS   10u

typedef struct {
    uint32_t pulse_ms;          /**< start of the last reset pulse        */
    uint32_t seen_ms;           /**< last new STATUS                      */
    uint32_t seen_seq;
    uint8_t  in_reset, seen;    /**< seen: a STATUS since the last pulse  */
    uint16_t resets;            /**< in this power cycle, start excluded  */
} bsup_t;

/** Starts with a reset pulse: call before the pin is configured, then bsup_step. */
void    bsup_init(bsup_t *s, uint32_t now_ms);
/** Every few ms, in one task. status_seq: bfc_t.status_seq. Returns 1 while WB_NRST must be low (WB_BOOT0 low too). */
uint8_t bsup_step(bsup_t *s, uint32_t status_seq, uint32_t now_ms);
/** Arming needs this (F4) */
uint8_t bsup_healthy(const bsup_t *s, uint32_t now_ms);

/* ---- bridge ---- */
#define BLIVE_MS        300u

typedef struct {
    volatile uint32_t ble_ms, cpu2_ms;
    volatile uint8_t  ble_ever, cpu2_ever;
} blive_t;

void    blive_init(blive_t *l);
void    blive_ble(blive_t *l, uint32_t now_ms);     /**< from the BLE event thread, by a request it had to serve */
void    blive_cpu2(blive_t *l, uint32_t now_ms);    /**< a command to the radio core has completed              */
uint8_t blive_ok(const blive_t *l, uint32_t now_ms);

#endif /* BRIDGE_SUP_H */
