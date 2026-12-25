/**
 * @file  evt_time.h
 * @brief When each event of the radio core arrived (ADR 0016 §3): stamped in the IPCC interrupt, read by the BLE thread.
 *
 * Stamped later, in the thread, a thread blocked for a second would make old RC frames look fresh. The key is the
 * address of the event buffer. An event without a stamp counts as ET_UNKNOWN_MS old: its RC and its start commands are
 * dropped, a KILL or a LAND still passes.
 *
 * One writer (interrupt), one reader (thread). No HAL, no RTOS.
 */
#ifndef EVT_TIME_H
#define EVT_TIME_H

#include <stdint.h>

#define ET_SLOTS       96u      /**< more than the events that fit in the pool of app_entry.c (1.3 KB, 20 B or more each) */
#define ET_UNKNOWN_MS  1000u

typedef struct {
    struct { const void *volatile key; uint32_t t_ms; } slot[ET_SLOTS];
    volatile uint32_t full;     /**< events not stamped: no free slot */
    uint32_t          missing;  /**< events read without a stamp      */
} evt_time_t;

void     et_put(evt_time_t *e, const void *key, uint32_t t_ms);      /**< interrupt */
/** Time of arrival; frees the slot. Before the buffer goes back to the radio core, or its address could come again. */
uint32_t et_take(evt_time_t *e, const void *key, uint32_t now_ms);   /**< thread */

#endif /* EVT_TIME_H */
