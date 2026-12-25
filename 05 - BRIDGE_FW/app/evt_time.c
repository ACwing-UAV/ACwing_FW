/**
 * @file  evt_time.c
 */
#include "evt_time.h"
#include "bridge_link.h"        /* BL_BARRIER */

void et_put(evt_time_t *e, const void *key, uint32_t t_ms)
{
    for (uint32_t i = 0; i < ET_SLOTS; ++i) {
        if (e->slot[i].key) continue;
        e->slot[i].t_ms = t_ms;
        BL_BARRIER();                       /* the time before the key */
        e->slot[i].key = key;
        return;
    }
    e->full++;
}

uint32_t et_take(evt_time_t *e, const void *key, uint32_t now_ms)
{
    for (uint32_t i = 0; i < ET_SLOTS; ++i) {
        if (e->slot[i].key != key) continue;
        BL_BARRIER();
        const uint32_t t = e->slot[i].t_ms;
        BL_BARRIER();                       /* read before the slot is free */
        e->slot[i].key = 0;
        return t;
    }
    e->missing++;
    return now_ms - ET_UNKNOWN_MS;
}
