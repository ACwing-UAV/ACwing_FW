/**
 * @file  bridge_link.h
 * @brief Serial link between the flight MCU (STM32H743) and the BLE bridge (STM32WB5MMG): frames (ADR 0016).
 *
 * On the wire (little-endian):   00 | COBS( type u8 | counter u8 | age_ms u16 | payload | CRC-16 ) | 00
 *   - COBS leaves no zero inside a frame, so 00 always is a frame limit: a corrupted length or a frame cut in the
 *     middle can never swallow the next one (a KILL). The leading 00 closes a frame cut by a reset of the sender;
 *   - counter: +1 per frame and direction. A gap is counted, never waited for;
 *   - age_ms: how long the content waited in the SENDER, measured with the sender's clock only. No clock
 *     synchronisation: the receiver subtracts it from its own arrival time;
 *   - CRC: tlm_crc16() (CRC-16/CCITT-FALSE) over type .. payload.
 *
 * This file is the frame format only. The two ends are bridge_wb.h (bridge) and bridge_fc.h (flight MCU); the
 * supervision is bridge_sup.h. No HAL, no RTOS, no allocation, no static data: every function works on the caller's
 * object. Host-testable.
 */
#ifndef BRIDGE_LINK_H
#define BRIDGE_LINK_H

#include <stdint.h>

#if defined(__arm__)
#define BL_BARRIER() __asm volatile ("dmb" ::: "memory")
#else
#define BL_BARRIER() __sync_synchronize()
#endif

/* ---- sizes ---- */
#define BL_CMD_MAX      20u                              /**< an app CMD write (HANDOVER_FW §2)              */
#define BL_CHUNK_MAX    244u                             /**< one notification: ATT_MTU 247 - 3              */
#define BL_PAYLOAD_MAX  (2u + BL_CHUNK_MAX)              /**< DATA: stream offset + chunk                    */
#define BL_RAW_OVERHEAD 6u                               /**< type, counter, age, CRC                        */
#define BL_RAW_MAX      (BL_PAYLOAD_MAX + BL_RAW_OVERHEAD)
#define BL_WIRE_MAX     (BL_RAW_MAX + 3u)                /**< + COBS code byte + the two 00 (raw < 254)      */

/* ---- frame types ---- */
/* bridge -> flight MCU */
#define BL_T_KILL       0x01u   /**< gen u16, CMD bytes of the KILL; repeated until BL_T_KILL_ACK            */
#define BL_T_APP        0x02u   /**< CMD bytes of any other app write (RC and HEARTBEAT too)                 */
#define BL_T_STATUS     0x03u   /**< bl_status_t, 10 Hz: the bridge's own heartbeat. NOT a sign of the phone */
#define BL_T_CREDIT     0x04u   /**< rx_end u16, limit u16: downlink window                                  */
#define BL_T_BULK       0x05u   /**< an FW_DATA write, up to BL_CHUNK_MAX bytes: the last in the order       */
/* flight MCU -> bridge */
#define BL_T_DATA       0x10u   /**< stream offset u16, bytes of one notification                            */
#define BL_T_KILL_ACK   0x11u   /**< gen u16                                                                 */

/* ---- ages (ms) above which a command is dropped, at both ends ---- */
#define BL_AGE_RC_MS     100u   /**< RC, HEARTBEAT (HANDOVER_INDOOR F3)                                      */
#define BL_AGE_START_MS  500u   /**< ARM, TAKEOFF, LAUNCH, FLIP, MOTOR_TEST: the app repeats after 600 ms    */
#define BL_AGE_NO_LIMIT  0xFFFFFFFFu

typedef struct {
    uint8_t        type, ctr;
    uint16_t       age_ms;
    const uint8_t *payload;      /**< inside the receiver's buffer: valid until the next bl_rx_byte() */
    uint8_t        len;
} bl_frame_t;

/** receiver of one direction */
typedef struct {
    uint8_t  buf[BL_WIRE_MAX];
    uint16_t n;
    uint8_t  over;               /**< the frame in progress is too long: skipped up to its end */
    uint8_t  have_ctr, last_ctr;
    uint32_t frames;             /**< good frames                                      */
    uint32_t bad;                /**< too long, too short, COBS or CRC error           */
    uint32_t lost;               /**< missing counters (a reset of the sender shows here too) */
} bl_rx_t;

/** state of the bridge, in every BL_T_STATUS */
typedef struct {
    uint8_t  ble_state;          /**< tlm_ble_state_t                                  */
    uint8_t  reset_cause;
    uint16_t mtu;
    int8_t   rssi;
    uint8_t  fw[3];
} bl_status_t;
#define BL_STATUS_LEN   12u      /**< bl_status_t (8 B) + rx_end + limit               */

/** Builds a complete frame for the wire. Returns its length, 0 if it does not fit (len, cap). */
uint16_t bl_encode(uint8_t type, uint8_t ctr, uint32_t age_ms, const void *payload, uint16_t len,
                   uint8_t *out, uint16_t cap);

void     bl_rx_init(bl_rx_t *r);
/** One received byte. Returns 1 when a good frame is complete (in *f). Any byte sequence is safe. */
int      bl_rx_byte(bl_rx_t *r, uint8_t byte, bl_frame_t *f);

/** Oldest age (ms) at which this opcode may still be executed (BL_AGE_NO_LIMIT: always, e.g. KILL, LAND). */
uint32_t bl_age_limit(uint8_t op);
/** 1 if these CMD bytes are a valid KILL (opcode, seq, "KILL") */
uint8_t  bl_is_kill(const uint8_t *cmd, uint16_t len);

void     bl_status_put(const bl_status_t *s, uint16_t rx_end, uint16_t limit, uint8_t out[BL_STATUS_LEN]);
/** 0 if the payload has not the length of a STATUS */
int      bl_status_get(const uint8_t *p, uint16_t len, bl_status_t *s, uint16_t *rx_end, uint16_t *limit);

static inline uint16_t bl_rd16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline void     bl_wr16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }

#endif /* BRIDGE_LINK_H */
