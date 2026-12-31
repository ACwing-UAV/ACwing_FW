/**
 * @file  test_board_rev.c
 * @brief Revision pins of the flight board on the registers of port E: eight codes, the neighbours untouched, the pins given back.
 */
#define _GNU_SOURCE
#include "board_rev.h"
#include "board_pins.h"
#include "stm32h7xx.h"
#include <stdio.h>
#include <sys/mman.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

uint32_t   SystemCoreClock = 400000000u;
dwt_stub_t g_dwt;

int main(void)
{
    void *const page = (void *)(uintptr_t)(GPIOE_BASE & ~0xFFFu);
    if (mmap(page, 0x1000u, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED, -1, 0) != page) { perror("mmap"); return 1; }
    CHECK(!board_rev_ok(), "not read yet: no motors");
    for (uint32_t c = 0; c < 8u; ++c) {
        const uint32_t moder = 0xE5F41u | (0x3Fu << 14) | 0xFFF00000u, pupdr = 0x40000001u;
        GPIOE->MODER = moder; GPIOE->PUPDR = pupdr;
        GPIOE->IDR = (c << 7) | 0xFFFFFC7Fu;                   /* the other pins high */
        board_rev_read();
        CHECK(board_rev() == (char)('A' + 7 - (int)c), "code %u: %c", (unsigned)c, board_rev());
        CHECK(board_rev_ok() == (c == 7u), "code %u: %s", (unsigned)c, board_rev_ok() ? "motors" : "no motors");
        CHECK(GPIOE->MODER == moder && GPIOE->PUPDR == pupdr, "registers changed: %08x %08x", (unsigned)GPIOE->MODER, (unsigned)GPIOE->PUPDR);
    }
    printf("board_rev_test: %d passed, %d failed\n", s_checks - s_fail, s_fail);
    return s_fail != 0;
}
