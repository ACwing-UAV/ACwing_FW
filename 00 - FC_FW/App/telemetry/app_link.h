/**
 * @file  app_link.h
 * @brief Receive side of the ACwing Pilot link (HANDOVER_FW.md §2 and §6).
 *
 * The BLE CMD write callback (HCI user-event thread of the stack) calls
 * appl_on_cmd_write() and NOTHING else happens in that context:
 *   - the arrival time is stored from a monotonic hardware tick (one aligned
 *     32-bit store: atomic on Cortex-M, no lock);
 *   - RC (0x11) values are stored behind a sequence counter (seqlock):
 *     the reader in the flight core never waits, it retries or keeps the
 *     previous values;
 *   - HEARTBEAT (0x10) only refreshes the time;
 *   - both carry the time of the app (app_time.h): the arrival time is moved
 *     back by the delay of the frame, and a frame more than 250 ms late is
 *     dropped, so frames held on the way do not hide a lost link;
 *   - every other v2 opcode (>= 0x10) is copied (<= 20 bytes) into a
 *     single-producer single-consumer queue drained by the AppTask.
 * Legacy 0x01/0x02 are still handled inline by tlm_ble_on_command().
 *
 * Only CMD frames refresh the app-link time: connection events, CCCD writes,
 * notifications sent or link-layer keep-alives do not (they never call this).
 * A GAP disconnection only marks the link down, which can make the failsafe
 * start earlier, never later (appl_silence_ms()).
 *
 * Host-testable: no HAL, no RTOS.
 */
#ifndef APP_LINK_H
#define APP_LINK_H

#include <stdint.h>

#define APPL_CMD_MAX      20u
#define APPL_QUEUE_LEN    16u      /**< power of 2, >= 8 required by the handover */
typedef struct {
    uint8_t len;
    uint8_t b[APPL_CMD_MAX];
} appl_cmd_t;

typedef struct {
    int16_t thr, yaw, pitch, roll;   /**< -1000..1000: thr -1000 = stick bottom */
    uint8_t buttons;
} appl_rc_t;

void     appl_reset(void);

/** A stamp may be this much newer than the reader's 'now' (read just before the
 * frame arrived). More means two clocks. */
#define APPL_AHEAD_MAX_MS 20u

/* ---- BLE context (one producer) ----
 * now_ms: the flight core's clock (osKernelGetTickCount on the target). */
void     appl_on_cmd_write(const uint8_t *data, uint16_t len, uint32_t now_ms);
/** FW_DATA (firmware update) does not fit the queue: it goes here, in the BLE context. NULL = dropped */
void     appl_on_bulk(void (*sink)(const uint8_t *cmd, uint16_t len));
void     appl_on_connect(void);                /**< any context: the time of the app starts again */
void     appl_on_disconnect(void);

/** 1 once for the KILLs written since the last call: for fc_config_t.kill_take on a board where this BLE context runs on
 * the flight MCU. The KILL also stays in the queue, for its ACK. Flight core only. */
uint8_t  appl_kill_take(void);

/* ---- AppTask (one consumer) ---- */
int      appl_pop(appl_cmd_t *out);            /**< 1 if a command was taken */
uint32_t appl_queue_dropped(void);

/* ---- flight core (any reader, never blocks) ---- */
uint8_t  appl_ever(void);                      /**< 1 once any CMD frame arrived */
uint32_t appl_last_ms(void);                   /**< time of the last CMD frame, less its delay */
uint8_t  appl_link_down(void);                 /**< GAP disconnected since then  */
/** Silence seen by the failsafe: now - last CMD frame, at least 'down_floor_ms'
 * while the link is reported down; UINT32_MAX if nothing ever arrived, or if the
 * stamp is more than APPL_AHEAD_MAX_MS newer than now_ms: then the two times come
 * from different clocks, and a silence of 0 would hide a lost link. */
uint32_t appl_silence_ms(uint32_t now_ms, uint32_t down_floor_ms);
/** Called at every step with the state of the arming: in flight a jump of the app's clock is never forgiven. */
void     appl_armed(uint8_t armed);
uint32_t appl_old(void);                       /**< frames dropped because too late */
/** Latest RC values and their arrival time, less the delay. Returns 1 with a consistent copy,
 * 0 if no RC ever arrived (out untouched). */
int      appl_rc_read(appl_rc_t *out, uint32_t *t_ms);

#endif /* APP_LINK_H */
