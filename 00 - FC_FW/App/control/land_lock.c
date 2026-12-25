/**
 * @file  land_lock.c
 * @brief The landing that is not given back (see land_lock.h).
 */
#include "land_lock.h"

void ll_release(ll_t *l) { l->locked = 0u; }

void ll_ordered(ll_t *l, uint8_t indoor) { if (indoor) l->locked = 1u; }

uint8_t ll_silent(ll_t *l, uint8_t indoor, uint32_t silence_ms)
{
    if (!indoor || silence_ms <= LL_SILENCE_MS) return 0u;
    l->locked = 1u;
    return 1u;
}

uint8_t ll_keeps(const ll_t *l, uint8_t landing) { return (uint8_t)(l->locked && landing); }

uint32_t ll_blind_ms(uint8_t indoor, uint32_t outdoor_ms) { return indoor ? LL_BLIND_MS : outdoor_ms; }
