/**
 * @file  watch.h
 * @brief Who may feed the watchdog: only when every registered task has reported within its own time limit.
 *
 * No hardware, no RTOS: host-tested. Feeding from one task alone would hide the others being blocked.
 */
#ifndef WATCH_H
#define WATCH_H

#include <stdint.h>

#define WATCH_MAX 8u

typedef struct {
    volatile uint32_t last_ms[WATCH_MAX];
    uint32_t limit_ms[WATCH_MAX];
    uint32_t n;
} watch_t;

void    watch_init(watch_t *w);
/** Before the tasks run. Returns the identifier, or -1 when full. */
int     watch_add(watch_t *w, uint32_t limit_ms, uint32_t now_ms);
/** From the task itself */
void    watch_report(watch_t *w, int id, uint32_t now_ms);
/** 1 = all in time: feed. No task registered = 0. */
uint8_t watch_ok(const watch_t *w, uint32_t now_ms);

#endif /* WATCH_H */
