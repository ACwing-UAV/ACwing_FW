/**
 * @file  test_restart.c
 * @brief app/restart_why.c: from the fault record and the flags of the reset to the argument of EVENT 52.
 */
#include "restart_why.h"
#include "restart.h"
#include "stm32h7xx.h"
#include <stdio.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t why(uint32_t fault, uint32_t pc, uint32_t armed, uint32_t rsr)
{
    const fault_record_t r = { .reason = fault, .pc = pc, .armed = armed };
    return restart_why(&r, rsr);
}

int main(void)
{
    static const struct { uint32_t fault; rst_reason_t why; } k[] = {
        { FAULT_HARD, RST_FAULT }, { FAULT_MEM, RST_FAULT }, { FAULT_BUS, RST_FAULT }, { FAULT_USAGE, RST_FAULT }, { FAULT_NMI, RST_FAULT },
        { FAULT_ASSERT, RST_ASSERT }, { FAULT_ARMED, RST_ASSERT }, { FAULT_STACK, RST_STACK }, { FAULT_HEAP, RST_MEMORY },
    };
    CHECK(why(FAULT_NONE, 0u, 0u, RCC_RSR_PORRSTF | RCC_RSR_PINRSTF) == 0u, "power-on");
    CHECK(why(FAULT_NONE, 0u, 0u, RCC_RSR_SFTRSTF) == 0u, "update");
    for (unsigned i = 0; i < sizeof k / sizeof *k; ++i)
        CHECK(why(k[i].fault, 0x08021234u, 1u, RCC_RSR_SFTRSTF) == (((uint32_t)k[i].why << 24) | 0x21234u), "fault %u", (unsigned)k[i].fault);
    CHECK(why(FAULT_BUS, 0x08000100u, 0u, RCC_RSR_IWDG1RSTF) == 0x01000100u, "the record says more than the flag");
    CHECK(why(FAULT_HARD, 0u, 0u, 0u) == 0x01000000u, "address not known");
    CHECK(why(FAULT_NONE, 0x08021234u, 1u, RCC_RSR_IWDG1RSTF) == 0x05000000u, "watchdog, without the address of an old fault");
    CHECK(why(FAULT_NONE, 0u, 1u, RCC_RSR_BORRSTF) == 0x06000000u, "armed until a supply dip");
    printf("restart: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
