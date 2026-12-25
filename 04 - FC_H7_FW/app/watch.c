/**
 * @file  watch.c
 * @brief Who may feed the watchdog (see watch.h).
 */
#include "watch.h"
#include <string.h>

void watch_init(watch_t *w) { memset(w, 0, sizeof *w); }

int watch_add(watch_t *w, uint32_t limit_ms, uint32_t now_ms)
{
    if (w->n >= WATCH_MAX) return -1;
    w->limit_ms[w->n] = limit_ms;
    w->last_ms[w->n] = now_ms;
    return (int)w->n++;
}

void watch_report(watch_t *w, int id, uint32_t now_ms)
{
    if (id >= 0 && (uint32_t)id < w->n) w->last_ms[id] = now_ms;
}

uint8_t watch_ok(const watch_t *w, uint32_t now_ms)
{
    for (uint32_t i = 0; i < w->n; ++i) {
        const int32_t age = (int32_t)(now_ms - w->last_ms[i]);      /* < 0: reported just after now was read */
        if (age > (int32_t)w->limit_ms[i]) return 0u;
    }
    return (uint8_t)(w->n > 0u);
}
