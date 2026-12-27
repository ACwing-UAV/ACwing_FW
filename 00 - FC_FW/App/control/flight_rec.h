/**
 * @file  flight_rec.h
 * @brief Record of the link for each flight (HANDOVER_INDOOR F10), from ARM to DISARM: longest silence of the phone,
 *        number of silences above FR_GAP_MS, resets of the Bluetooth bridge, why the last landing began.
 *
 * The flight core sends it as EVENT FLIGHT_RECORD at every disarm, just before DISARMED: it reaches the app and the
 * flight log with no new record type. A step every 4 ms: the longest silence is right to one step.
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef FLIGHT_REC_H
#define FLIGHT_REC_H

#include <stdint.h>

#define FR_GAP_MS 250u          /**< as the neutral sticks (F1) and acceptance test 1 */

/** why the last landing began; 4 bits in the event, never renumber */
enum {
    FR_NONE = 0,                /**< no landing                                          */
    FR_PILOT = 1,               /**< put down with the stick                             */
    FR_COMMAND = 2,             /**< LAND or RTH, from the app or the radio switch       */
    FR_APP_LINK = 3,            /**< the phone was silent                                */
    FR_RADIO = 4,               /**< radio failsafe                                      */
    FR_BATTERY = 5,
    FR_FLOW = 6,                /**< optical flow lost, fsFlowLost = land                */
    FR_NOT_RECOVERED = 7,       /**< hand launch or flip not level in time               */
    FR_TOF = 8,                 /**< ToF lost indoors                                    */
    FR_NO_STICKS = 9,           /**< the app sent no sticks any more, with the link up    */
    FR_ESC = 10,                /**< one ESC of two stopped                               */
    FR_MOTOR = 11,              /**< a motor lost, and too little left to go on          */
    FR_GPS = 12,                /**< position of the GNSS lost, fsGpsLost = land         */
    FR_FENCE = 13               /**< gfMaxDist reached, gfAction = RTH                   */
};

typedef struct {
    uint16_t longest_ms;
    uint8_t  gaps, in_gap;
    uint8_t  reason;
    uint8_t  cause;             /**< said during this step, taken if a landing began     */
    uint8_t  landing;
} fr_t;

void    fr_arm(fr_t *r);
/** every step while armed; counts = 0: the app is not in control, its silence does not matter */
void    fr_silence(fr_t *r, uint8_t counts, uint32_t silence_ms);
/** something orders a landing now. It is the reason only if no landing was running: see fr_landing() */
void    fr_cause(fr_t *r, uint8_t cause);
/** at the end of every step: 1 = LAND or RTH runs */
void    fr_landing(fr_t *r, uint8_t landing);
/** touched down without LAND or RTH */
void    fr_put_down(fr_t *r);
/** arg of EVENT FLIGHT_RECORD: bits 0-15 longest silence in ms, 16-23 silences above FR_GAP_MS, 24-27 reason,
 *  28-30 bridge resets (7 = 7 or more) */
int32_t fr_pack(const fr_t *r, uint32_t bridge_resets);

#endif /* FLIGHT_REC_H */
