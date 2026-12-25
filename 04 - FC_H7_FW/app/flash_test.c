/**
 * @file  flash_test.c
 * @brief Test of the configuration flash on the board (see flash_test.h).
 */
#include "flash_test.h"
#include "cfg_store.h"
#include "journal.h"
#include "nvm.h"
#include "cmsis_os2.h"
#include "stm32h7xx.h"
#include <string.h>

#define SAVES 70u                                  /* 32 per sector: three erases */
#define PAUSE_MS 10u                               /* 70 saves in a row would starve the report task, and the watchdog resets */

static cfg_image_t s_out, s_in;

static uint32_t to_us(uint32_t cycles) { return cycles / (SystemCoreClock / 1000000u); }
static void keep_max(uint32_t *m, uint32_t v) { if (v > *m) *m = v; }

/* two different contents one over the other: only the bits that go to 0 change, and the ECC of neither is left */
static uint32_t ecc_seen(void)
{
    static const uint32_t a[NVM_WORDS] = { 0x12345678u, 1u, 2u, 3u, 4u, 5u, 6u, 7u };
    static const uint32_t b[NVM_WORDS] = { 0x87654321u, 8u, 9u, 10u, 11u, 12u, 13u, 14u };
    uint32_t r[NVM_WORDS];
    if (nvm_erase(0u) != 0) return 0u;
    (void)nvm_program(0u, a);
    (void)nvm_program(0u, b);
    return nvm_read(0u, r) != 0 ? 1u : 0u;
}

static int save_one(uint32_t i)
{
    memset(&s_out, 0, sizeof s_out);
    for (uint32_t k = 0; k < CFG_PARAM_SLOTS; ++k) s_out.params[k] = (cfg_param_t){ .id = 0u, .value = (float)(i * 1000u + k) };
    if (cfg_save(&s_out) != 0 || cfg_load(&s_in) != 0) return -1;
    return memcmp(&s_out, &s_in, sizeof s_in);
}

static void save_timed(flash_test_t *t, uint32_t i)
{
    const uint32_t c0 = DWT->CYCCNT, k0 = osKernelGetTickCount();
    if (save_one(i) != 0) t->failed++;
    const uint32_t us = to_us(DWT->CYCCNT - c0), ticks = osKernelGetTickCount() - k0;
    t->saves++;
    if (i % JRN_PER_SECTOR != 0u) { keep_max(&t->save_us, us); return; }
    keep_max(&t->erase_save_us, us);
    keep_max(&t->ticks_lost, us / 1000u > ticks ? us / 1000u - ticks : 0u);
}

void flash_test_run(flash_test_t *t)
{
    memset(t, 0, sizeof *t);
    t->ecc_seen = ecc_seen();
    if (nvm_erase(0u) != 0 || nvm_erase(1u) != 0) t->failed++;
    for (uint32_t i = 0; i < SAVES; ++i) {
        save_timed(t, i);
        osDelay(PAUSE_MS);
    }
}
