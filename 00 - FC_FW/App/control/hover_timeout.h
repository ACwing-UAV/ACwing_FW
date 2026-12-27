/**
 * @file  hover_timeout.h
 * @brief A failsafe hover is temporary (parameter fsHoverTime): the drone hovers so that the link can come back, then it
 *        lands by itself.
 *
 *   ht_over  the time without the link is over: the hover ends
 *   ht_then  what follows: RTH if it was asked for and is possible, else LAND, never another hover
 *   ht_keep  a landing or a return that runs is not replaced: a silence does not turn it into a hover on the spot
 *
 * A HOLD ordered by a connected pilot is not a failsafe and has no limit here.
 * Pure logic. No HAL, no RTOS.
 */
#ifndef HOVER_TIMEOUT_H
#define HOVER_TIMEOUT_H

#include <stdint.h>

/** `silence_ms` without the link, `limit_s` = fsHoverTime (counted from the last frame, not from the start of the hover) */
uint8_t ht_over(uint32_t silence_ms, float limit_s);
/** PV2_AUTO_*: the action after the hover */
uint8_t ht_then(uint8_t action);
/** PV2_AUTO_*: the action to run, with `running` the present one and `action` the one of the failsafe */
uint8_t ht_keep(uint8_t running, uint8_t action);

#endif /* HOVER_TIMEOUT_H */
