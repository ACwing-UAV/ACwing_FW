/**
 * @file  dshot_tim.h
 * @brief The DShot wires: TIM3 (outputs 1-4) and TIM5 (outputs 5-8), one DMA1 stream each, one frame per call.
 *
 * What to send, and when, is in app/motor_out.c and App/control/dshot_out.c. Here:
 *   - normal DMA, never circular: with the CPU stopped the lines stay low and the ESCs stop by their own time-out;
 *   - a frame that has started is never cut. AM32 counts 32 edges and does not look for the start of a frame: after a cut
 *     one it reads every next frame across two of ours, ignores them all and stops only at its time-out (0.5 s).
 *
 * On the NUCLEO only outputs 1-4, 5 and 8 have a pin (board_pins.h).
 */
#ifndef DSHOT_TIM_H
#define DSHOT_TIM_H

#include <stdint.h>
#include "dshot.h"

/** Timers, DMA and pins; the lines are low. 0 = ok; -1: not the normal CPU clock (clock.h), or buf not in a DMA memory. The pins
 *  then stay in their safe state. buf, len: where the frames will be. */
int     dshot_tim_init(const void *buf, uint32_t len);
/** 1 = the last frames are out and the pause after them has passed: dshot_tim_start() may be called */
uint8_t dshot_tim_ready(void);
/** Sends one frame on each timer: DSHOT_BURST_WORDS words, not touched until dshot_tim_ready(). Only when ready. */
void    dshot_tim_start(const uint32_t *w_1_4, const uint32_t *w_5_8);
/** For a transfer that never ends: DMA off, lines low */
void    dshot_tim_abort(void);
/** Fault handler and last act before a reset: lets the frames in progress end, then sends two stops. Interrupts off, every
 *  wait limited, 0.4 ms at most. Does nothing before dshot_tim_init(). */
void    dshot_tim_cut(void);

#endif /* DSHOT_TIM_H */
