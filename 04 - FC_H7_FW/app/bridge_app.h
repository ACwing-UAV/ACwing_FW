/**
 * @file  bridge_app.h
 * @brief The flight end of the link to the BLE bridge, joined to the shared code: app_link.h (commands), tlm_ble.h
 *        (telemetry), and the supervision of the bridge (F3, F4 of HANDOVER_INDOOR).
 *
 * To the rest of the firmware the bridge looks like the BLE stack of the STM32WB55: same state, MTU and queues. No STATUS
 * from the bridge for 0.5 s: state OFF, no arming, a reset at most every 3 s. That does not tell app_link that the phone
 * is gone: the landing depends on the silence of the phone only (F1).
 *
 * The bridge has another version than the image inside this firmware, or does not answer after BA_DEAD_RESETS resets: with the
 * motors off it is loaded (bridge_load.h). Meanwhile it counts as not healthy: no arming.
 *
 * Contexts: ba_rx and ba_tx_done in the interrupts of the UART; ba_step in the link task; the others from any task, but
 * ba_kill_take only from the flight core. No HAL, no RTOS.
 */
#ifndef BRIDGE_APP_H
#define BRIDGE_APP_H

#include "bridge_link.h"
#include "bridge_load.h"

typedef struct {
    void (*start)(const uint8_t *data, uint16_t n);
    void (*stop)(void);
    void (*reset)(uint8_t low);     /**< reset pin of the bridge */
    void (*rom)(uint8_t on);        /**< see brl_port_t. NULL: this board cannot load the bridge */
    uint8_t (*still)(void);         /**< motors off */
    const brl_image_t *image;
} ba_port_t;

#define BA_DEAD_RESETS 3u           /**< about 12 s */
#define BA_LOADS       2u           /**< until the next start */

/** counters for the console and the debugger */
typedef struct {
    uint8_t     healthy;
    uint16_t    resets;
    bl_status_t st;                 /**< last STATUS */
    uint32_t    frames, bad, lost;  /**< received */
    uint32_t    stale;              /**< app frames dropped for their age */
    uint32_t    kills;
    uint32_t    sent, stuck;        /**< frames sent; of them, cut because the bridge did not read */
} ba_info_t;

/** Starts with a reset of the bridge */
void    ba_init(const ba_port_t *port, uint32_t now_ms);
void    ba_step(uint32_t now_ms);                               /**< every ms */
void    ba_rx(const uint8_t *data, uint32_t n, uint32_t now_ms);
void    ba_tx_done(void);
/** Condition for arming (F4). For board_refusal of fc_config_t: refuse with PV2_R_NO_BRIDGE while it is 0 */
uint8_t ba_healthy(void);
/** Every motor output must ask before it sends: 1 = a KILL has arrived, the outputs must be off (ADR 0016) */
uint8_t ba_kill_pending(void);
uint8_t ba_kill_take(void);
void    ba_info(ba_info_t *i);

#endif /* BRIDGE_APP_H */
