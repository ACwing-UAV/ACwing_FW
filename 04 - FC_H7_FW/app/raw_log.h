/**
 * @file  raw_log.h
 * @brief Raw record of both IMUs on the microSD card, to see the vibration: the flight log has 50 Hz, the motors turn at about
 *        190 Hz in hover. Every burst read from a FIFO is kept as it came.
 *
 * Its own file, ACWING.RAW: 128 MB made once in one piece (card_file.h), then used as a ring, the oldest blocks are written
 * over. Parameter rawLog, off from the factory: 1 armed, 2 always; read only while disarmed. On a PC: `acwing-tools raw`.
 *
 * The ImuTask (producer) fills blocks of 512 bytes in RAM and never waits: without a free block the burst is dropped and
 * counted. The LogTask (consumer) writes them. The ring in RAM holds about 0.9 s at 1920 Hz; a card may stop for 250 ms.
 *
 * File: block 0 is raw_file_t; every other one raw_hdr_t, then chunks: raw_chunk_t and its data. A chunk never crosses a block.
 * Little-endian. `n` grows by one for each block ever written in this file, so the place of a block is 1 + n % (blocks - 1).
 */
#ifndef RAW_LOG_H
#define RAW_LOG_H

#include <stdint.h>
#include "card_file.h"

#define RAW_FILE_NAME  "ACWING.RAW"
#ifndef RAW_FILE_BYTES
#define RAW_FILE_BYTES (128u * 1024u * 1024u)      /**< about 30 minutes at 1920 Hz, 50 at 960 */
#endif
#define RAW_FILE_LEAST (1024u * 1024u)
#define RAW_BLOCK      512u
#define RAW_RING       128u                        /**< blocks in RAM, a power of two */
#define RAW_POSTROLL_MS 1000u                      /**< as the flight log */
#define RAW_FORMAT     1u
#define RAW_INFO_EVERY 8192u                       /**< about 4 s */

#define RAW_FILE_MAGIC  0x46525741u                /**< "AWRF" */
#define RAW_BLOCK_MAGIC 0x42525741u                /**< "AWRB" */

typedef struct __attribute__((packed)) {
    uint32_t magic, id;                            /**< id: chosen when the file is made: blocks of an older one are told apart */
    uint8_t  format;
} raw_file_t;

typedef struct __attribute__((packed)) {
    uint32_t magic, id;
    uint32_t n;
    uint32_t t_ms;                                 /**< uptime at the first chunk, clock of the flight log */
    uint32_t lost;                                 /**< bursts dropped since the start of this recording */
    uint16_t session;                              /**< one for each recording */
    uint16_t used;                                 /**< bytes of chunks */
    uint16_t crc;                                  /**< log_crc16 of the block with crc = 0 */
    uint16_t rsv;
} raw_hdr_t;

#define RAW_IMU1 0u                                /**< data: words of the FIFO, 7 bytes each (tag, x, y, z) */
#define RAW_IMU2 1u
#define RAW_INFO 0x10u                             /**< data: raw_info_t, at the start and every RAW_INFO_EVERY bursts: the start can be written over */
typedef struct __attribute__((packed)) {
    uint8_t  kind;
    uint8_t  seq;                                  /**< of this kind, dropped ones included */
    uint16_t len;                                  /**< bytes of data */
    uint32_t cyc;                                  /**< CPU cycles just before the read; raw_info_t.cycles_hz */
} raw_chunk_t;

typedef struct __attribute__((packed)) {
    uint8_t  fw[3];
    char     hw_rev;
    uint32_t cycles_hz;
    uint32_t t_ms;                                 /**< uptime at raw_chunk_t.cyc of this chunk */
    uint16_t odr_hz;                               /**< nominal: the real one comes from the times */
    uint16_t gyro_udps[2];                         /**< 10 udps per count */
    uint16_t acc_ug[2];                            /**< ug per count */
    uint8_t  gy_lpf1, xl_lpf2;                     /**< codes of the filters of the sensor */
    int8_t   map[2][9];                            /**< axes of each sensor -> body, by rows */
} raw_info_t;

typedef struct {
    log_card_t file;                               /**< LOG_CARD_NONE until it is needed */
    uint8_t    recording;
    uint16_t   session;
    uint32_t   lost;                               /**< in this recording */
    uint32_t   ring_max;                           /**< blocks waiting, the most so far */
} raw_state_t;

/** before the tasks; info->t_ms is not used. now_cyc: the counter of raw_chunk_t.cyc */
void raw_log_init(const raw_info_t *info, uint32_t (*now_cyc)(void), uint32_t (*now_ms)(void));
/** ImuTask only: never waits, and nothing happens while no recording is open */
void raw_log_put(uint8_t imu, const uint8_t *fifo, uint16_t words, uint32_t cyc);
/** LogTask only, every step: opens, writes, closes */
void raw_log_step(uint32_t now_ms, uint8_t armed);
void raw_log_state(raw_state_t *out);              /**< any task, for the console */

#endif /* RAW_LOG_H */
