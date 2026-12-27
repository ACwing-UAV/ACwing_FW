/**
 * @file  flash_h7.c
 * @brief Internal flash of the STM32H743 (see flash_h7.h).
 */
#include "flash_h7.h"
#include "stm32h7xx.h"
#include <stddef.h>

#define KEY1            0x45670123u
#define KEY2            0xCDEF89ABu
#define ERRORS          (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR | FLASH_SR_OPERR)
#define CLEAR_ALL       (FLASH_CCR_CLR_EOP | FLASH_CCR_CLR_WRPERR | FLASH_CCR_CLR_PGSERR | FLASH_CCR_CLR_STRBERR | \
                         FLASH_CCR_CLR_INCERR | FLASH_CCR_CLR_OPERR)
#define CLEAR_ECC       (FLASH_CCR_CLR_SNECCERR | FLASH_CCR_CLR_DBECCERR)
#define BUSY            (FLASH_SR_BSY | FLASH_SR_WBNE | FLASH_SR_QW)
#define PROGRAM_MS      5u
#define ERASE_MS        5000u                              /* limits, well above the times of the data sheet */

typedef struct { volatile uint32_t *keyr, *cr, *sr, *ccr; } bank_t;

static bank_t bank_of(uint32_t addr)
{
    if (addr >= MAP_BANK2_ADDR) return (bank_t){ &FLASH->KEYR2, &FLASH->CR2, &FLASH->SR2, &FLASH->CCR2 };
    return (bank_t){ &FLASH->KEYR1, &FLASH->CR1, &FLASH->SR1, &FLASH->CCR1 };
}

static int bad_addr(uint32_t addr, uint32_t unit)
{
    return addr < MAP_SLOT0_ADDR || addr >= MAP_BANK2_ADDR + MAP_BANK_BYTES || addr % unit != 0u;
}

/* ---- controller ---- */
static void cycles_on(void)
{
    if (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) return;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static int wait_idle(const bank_t *b, uint32_t ms, void (*step)(void))
{
    const uint32_t t0 = DWT->CYCCNT, limit = ms * (SystemCoreClock / 1000u);
    while (*b->sr & BUSY) {
        if (DWT->CYCCNT - t0 > limit) return -1;
        if (step) step();
    }
    return (*b->sr & ERRORS) ? -1 : 0;
}

static int bank_open(const bank_t *b)
{
    cycles_on();
    *b->ccr = CLEAR_ALL;
    if (wait_idle(b, PROGRAM_MS, NULL) != 0) return -1;
    if (*b->cr & FLASH_CR_LOCK) { *b->keyr = KEY1; *b->keyr = KEY2; }
    return (*b->cr & FLASH_CR_LOCK) ? -1 : 0;
}

static void bank_close(const bank_t *b)
{
    *b->cr &= ~(FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_SNB);
    *b->cr |= FLASH_CR_LOCK;
}

static void cache_drop(uint32_t addr, uint32_t bytes)
{
    __DSB();
    SCB_InvalidateDCache_by_Addr((void *)addr, (int32_t)bytes);
}

/* ---- reading: a double ECC error is a bus fault, which FAULTMASK and BFHFNMIGN turn into a flag ---- */
static void copy_ignoring_faults(const volatile uint32_t *src, uint32_t dst[FLASH_WORD_N])
{
    const uint32_t mask = __get_FAULTMASK();
    __disable_fault_irq();                                 /* one flash word: well below 1 us with the bank idle */
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    __DSB(); __ISB();
    for (uint32_t i = 0; i < FLASH_WORD_N; ++i) dst[i] = src[i];
    __DSB(); __ISB();
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __DSB(); __ISB();
    __set_FAULTMASK(mask);
}

int flash_h7_read(uint32_t addr, uint32_t dst[FLASH_WORD_N])
{
    if (bad_addr(addr, FLASH_WORD_BYTES)) return -1;
    const bank_t b = bank_of(addr);
    *b.ccr = CLEAR_ECC;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;                   /* write 1 to clear */
    copy_ignoring_faults((const volatile uint32_t *)addr, dst);
    const uint32_t bad = (*b.sr & FLASH_SR_DBECCERR) | (SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk);
    *b.ccr = CLEAR_ECC;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    return bad ? -1 : 0;
}

/* ---- writing ---- */
int flash_h7_program(uint32_t addr, const uint32_t src[FLASH_WORD_N])
{
    if (bad_addr(addr, FLASH_WORD_BYTES)) return -1;
    const bank_t b = bank_of(addr);
    if (bank_open(&b) != 0) return -1;
    volatile uint32_t *dst = (volatile uint32_t *)addr;
    *b.cr = (*b.cr & ~(FLASH_CR_SER | FLASH_CR_PSIZE)) | FLASH_CR_PSIZE | FLASH_CR_PG;    /* 64 bits at a time */
    __DSB(); __ISB();
    for (uint32_t i = 0; i < FLASH_WORD_N; ++i) dst[i] = src[i];
    __DSB(); __ISB();
    const int r = wait_idle(&b, PROGRAM_MS, NULL);
    bank_close(&b);
    cache_drop(addr, FLASH_WORD_BYTES);
    return r;
}

int flash_h7_erase(uint32_t addr, void (*wait)(void))
{
    if (bad_addr(addr, FLASH_SECTOR_BYTES)) return -1;
    const bank_t b = bank_of(addr);
    if (bank_open(&b) != 0) return -1;
    const uint32_t sector = (addr % MAP_BANK_BYTES) / FLASH_SECTOR_BYTES;
    *b.cr = (*b.cr & ~(FLASH_CR_PG | FLASH_CR_SNB | FLASH_CR_PSIZE)) | FLASH_CR_PSIZE | FLASH_CR_SER | (sector << FLASH_CR_SNB_Pos);
    *b.cr |= FLASH_CR_START;
    __DSB();
    const int r = wait_idle(&b, ERASE_MS, wait);
    bank_close(&b);
    cache_drop(addr, FLASH_SECTOR_BYTES);
    return r;
}
