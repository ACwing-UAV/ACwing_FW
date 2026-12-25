/**
 * @file  land_lock.h
 * @brief The landing that is not given back (HANDOVER_INDOOR F1, F7, F8). Indoors only: outdoors nothing here acts.
 *
 *   F1  in the air, nothing from the phone for LL_SILENCE_MS: LAND, whatever fsAppShort and fsAppLong say.
 *   F8  a LAND started by the silence or ordered by the app is locked: it goes on when the link is back. Only an
 *       accepted SET_MODE or TAKEOFF ends the lock, and the disarm (KILL, DISARM on the ground, the automatic ones).
 *       The lock outlives the touchdown: the sticks do not start the motors again.
 *   F7  a LAND without a height ends after LL_BLIND_MS with the motors off.
 *
 * Pure logic, flight-control context. No HAL, no RTOS.
 */
#ifndef LAND_LOCK_H
#define LAND_LOCK_H

#include <stdint.h>

#define LL_SILENCE_MS  1000u
#define LL_BLIND_MS    8000u

typedef struct { uint8_t locked; } ll_t;

/** arm, disarm, accepted SET_MODE or TAKEOFF */
void     ll_release(ll_t *l);
/** LAND accepted from the app */
void     ll_ordered(ll_t *l, uint8_t indoor);
/** every step in the air with the app in control: 1 = LAND now, whatever runs */
uint8_t  ll_silent(ll_t *l, uint8_t indoor, uint32_t silence_ms);
/** 1 = this landing may not be replaced: HOLD and RTH refused, no other failsafe action */
uint8_t  ll_keeps(const ll_t *l, uint8_t landing);
/** longest LAND without a height, ms; `outdoor_ms`: the limit outdoors */
uint32_t ll_blind_ms(uint8_t indoor, uint32_t outdoor_ms);

#endif /* LAND_LOCK_H */
