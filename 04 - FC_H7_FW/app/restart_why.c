/**
 * @file  restart_why.c
 */
#include "restart_why.h"
#include "restart.h"
#include "stm32h7xx.h"

static rst_reason_t recorded(uint32_t fault)
{
    switch (fault) {
    case FAULT_NONE:   return RST_WELL;
    case FAULT_STACK:  return RST_STACK;
    case FAULT_HEAP:   return RST_MEMORY;
    case FAULT_ASSERT:
    case FAULT_ARMED:  return RST_ASSERT;
    default:           return RST_FAULT;
    }
}

uint32_t restart_why(const fault_record_t *last, uint32_t rsr)
{
    const rst_reason_t r = recorded(last->reason);
    if (r != RST_WELL) return rst_event_arg(r, last->pc);        /* it says more than the flags */
    if (rsr & RCC_RSR_IWDG1RSTF) return rst_event_arg(RST_WATCHDOG, 0u);
    return rst_event_arg(last->armed ? RST_ARMED : RST_WELL, 0u);
}
