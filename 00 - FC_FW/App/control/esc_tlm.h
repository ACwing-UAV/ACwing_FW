/**
 * @file  esc_tlm.h
 * @brief Telemetry of a 4-in-1 ESC on its separate wire ("KISS" serial format, sent by AM32 and BLHeli_32): 115200 baud,
 *        8N1, ten bytes for each request.
 *
 * The four ESCs share one wire, so only one may talk at a time. The question is the telemetry bit of the DShot frame of
 * that motor (dso_request()); the answer does not say who sends it. So:
 *   - one motor at a time, one every ETL_SLOT_MS;
 *   - no answer within ETL_WAIT_MS, or a wrong one: a slot of silence before the next question, so that a late answer is
 *     never taken for the one of another motor. Bytes that nobody asked for are thrown away;
 *   - an old value is no value: etl_read() gives 0 after ETL_OLD_MS.
 *
 * | Byte | Value |
 * |---|---|
 * | 0 | temperature of the ESC, degC, signed |
 * | 1-2 | voltage, 0.01 V, high byte first |
 * | 3-4 | current, 0.01 A |
 * | 5-6 | charge used, mAh |
 * | 7-8 | electrical speed, 100 rpm |
 * | 9 | CRC-8, polynomial 0x07 |
 *
 * In the ESC the option that sends telemetry by itself, without a question, must be OFF: four of them on one wire collide.
 *
 * One object for each wire, one task writes it; another one may read (etl_read()). No HAL, no RTOS.
 */
#ifndef ESC_TLM_H
#define ESC_TLM_H

#include <stdint.h>

#define ETL_BAUD      115200u
#define ETL_BYTES     10u
#define ETL_MOTORS    4u        /**< on one wire                                                          */
#define ETL_SLOT_MS   5u        /**< between two questions: the ten bytes take 0.9 ms. 40 Hz per motor, by the turns of the loop */
#define ETL_WAIT_MS   10u       /**< longest wait for an answer                                           */
#define ETL_OLD_MS    200u

typedef struct {
    int8_t   temp_c;            /**< of the ESC, not of the motor                                        */
    float    volts, amps;
    uint16_t mah;
    uint32_t erpm;              /**< electrical: mechanical x pairs of poles; 0 = the motor does not turn */
    uint32_t ms;                /**< when it came                                                        */
    uint8_t  wire;              /**< 0 = ESC A, 1 = ESC B: written by the board, not by this module     */
} esc_tlm_t;

typedef struct {
    uint8_t   used;             /**< bit i: channel i is asked                                           */
    uint8_t   asked;            /**< 1..4: the answer of this channel is awaited, 0 = none               */
    uint8_t   next;
    uint8_t   n, b[ETL_BYTES];
    uint32_t  t_ms;             /**< last question, or its failure                                       */
    esc_tlm_t v[ETL_MOTORS];
    volatile uint32_t good;     /**< answers; also tells a reader that v[] changed under it              */
    uint32_t  missed, bad;      /**< no answer in time; wrong checksum                                   */
    uint8_t   seen;             /**< bit i: channel i has answered at least once                         */
} etl_t;

/** 1 = the ten bytes are a valid answer. Ten zeros are not one, although their checksum is right: a wire held low. */
uint8_t etl_decode(const uint8_t b[ETL_BYTES], esc_tlm_t *v);

void    etl_init(etl_t *l, uint8_t used);
/** bytes received since the last call */
void    etl_feed(etl_t *l, const uint8_t *b, uint32_t n, uint32_t now_ms);
/** Right before a DShot frame, after etl_feed(): the channel to ask with it, as a mask with one bit; 0 = none */
uint8_t etl_ask(etl_t *l, uint32_t now_ms);
/** 1 = *v is the value of channel ch, not older than ETL_OLD_MS. A task that the writer interrupts may call it. */
uint8_t etl_read(const etl_t *l, uint8_t ch, uint32_t now_ms, esc_tlm_t *v);

/** Revolutions per minute of the motor; poles = magnets of the rotor */
uint32_t etl_rpm(uint32_t erpm, uint32_t poles);

#endif /* ESC_TLM_H */
