/**
 * @file  restart.c
 * @brief How the previous run ended (see restart.h).
 */
#include "restart.h"
#include <string.h>

#define MAGIC      0xFA017EC1u
#define FLASH_FROM 0x08000000u

static uint32_t sum(const rst_record_t *r) { return ~(r->magic ^ (r->reason * 3u) ^ r->pc ^ (r->lr * 5u) ^ r->cfsr ^ (r->armed * 7u)); }

void rst_seal(rst_record_t *r) { r->magic = MAGIC; r->check = sum(r); }
void rst_clear(rst_record_t *r) { memset(r, 0, sizeof *r); rst_seal(r); }
uint8_t rst_valid(const rst_record_t *r) { return (uint8_t)(r->magic == MAGIC && r->check == sum(r)); }

rst_reason_t rst_reason(const rst_record_t *r, uint8_t watchdog)
{
    const uint8_t ok = rst_valid(r);
    if (ok && r->reason != 0u && r->reason <= RST_MEMORY) return (rst_reason_t)r->reason;
    if (watchdog) return RST_WATCHDOG;
    return (ok && r->armed) ? RST_ARMED : RST_WELL;
}

uint32_t rst_event_arg(rst_reason_t reason, uint32_t pc)
{
    if (reason == RST_WELL) return 0u;
    const uint32_t at = pc - FLASH_FROM;
    return ((uint32_t)reason << 24) | (at < 0x1000000u ? at : 0u);
}
