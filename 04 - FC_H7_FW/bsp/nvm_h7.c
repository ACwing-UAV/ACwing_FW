/**
 * @file  nvm_h7.c
 * @brief Configuration sectors in bank 2 of the STM32H743 (see app/nvm.h). Registers of RM0433, chapter 4 (FLASH).
 *
 * The code runs from bank 1, so it does not stop while bank 2 is busy. A read of bank 2 meanwhile would: nobody but this
 * file reads the area, and the MPU makes it Device memory (mem.c), without speculative reads and never in the caches.
 */
#include "nvm.h"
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

static void (*s_wait)(void);

void nvm_on_wait(void (*f)(void)) { s_wait = f; }

/* ---- controller ---- */
static void cycles_on(void)
{
    if (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) return;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static int wait_idle(uint32_t ms, void (*step)(void))
{
    const uint32_t t0 = DWT->CYCCNT, limit = ms * (SystemCoreClock / 1000u);
    while (FLASH->SR2 & BUSY) {
        if (DWT->CYCCNT - t0 > limit) return -1;
        if (step) step();
    }
    return (FLASH->SR2 & ERRORS) ? -1 : 0;
}

static int bank_open(void)
{
    cycles_on();
    FLASH->CCR2 = CLEAR_ALL;
    if (wait_idle(PROGRAM_MS, NULL) != 0) return -1;
    if (FLASH->CR2 & FLASH_CR_LOCK) { FLASH->KEYR2 = KEY1; FLASH->KEYR2 = KEY2; }
    return (FLASH->CR2 & FLASH_CR_LOCK) ? -1 : 0;
}

static void bank_close(void)
{
    FLASH->CR2 &= ~(FLASH_CR_PG | FLASH_CR_SER | FLASH_CR_SNB);
    FLASH->CR2 |= FLASH_CR_LOCK;
}

/* the area is not cached; this keeps the driver right even if the MPU region is changed */
static void cache_drop(uint32_t addr, uint32_t bytes)
{
    __DSB();
    SCB_InvalidateDCache_by_Addr((void *)addr, (int32_t)bytes);
}

/* ---- reading: a double ECC error is a bus fault, which FAULTMASK and BFHFNMIGN turn into a flag ---- */
static void copy_ignoring_faults(const volatile uint32_t *src, uint32_t dst[NVM_WORDS])
{
    const uint32_t mask = __get_FAULTMASK();
    __disable_fault_irq();                                 /* one flash word: well below 1 us with the bank idle */
    SCB->CCR |= SCB_CCR_BFHFNMIGN_Msk;
    __DSB(); __ISB();
    for (uint32_t i = 0; i < NVM_WORDS; ++i) dst[i] = src[i];
    __DSB(); __ISB();
    SCB->CCR &= ~SCB_CCR_BFHFNMIGN_Msk;
    __DSB(); __ISB();
    __set_FAULTMASK(mask);
}

int nvm_read(uint32_t off, uint32_t dst[NVM_WORDS])
{
    if (off >= MAP_CFG_BYTES || off % FLASH_WORD_BYTES) return -1;
    FLASH->CCR2 = CLEAR_ECC;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;                   /* write 1 to clear */
    copy_ignoring_faults((const volatile uint32_t *)(MAP_CFG_ADDR + off), dst);
    const uint32_t bad = (FLASH->SR2 & FLASH_SR_DBECCERR) | (SCB->CFSR & SCB_CFSR_BUSFAULTSR_Msk);
    FLASH->CCR2 = CLEAR_ECC;
    SCB->CFSR = SCB_CFSR_BUSFAULTSR_Msk;
    return bad ? -1 : 0;
}

/* ---- writing ---- */
int nvm_program(uint32_t off, const uint32_t src[NVM_WORDS])
{
    if (off >= MAP_CFG_BYTES || off % FLASH_WORD_BYTES || bank_open() != 0) return -1;
    volatile uint32_t *dst = (volatile uint32_t *)(MAP_CFG_ADDR + off);
    FLASH->CR2 = (FLASH->CR2 & ~(FLASH_CR_SER | FLASH_CR_PSIZE)) | FLASH_CR_PSIZE | FLASH_CR_PG;    /* 64 bits at a time */
    __DSB(); __ISB();
    for (uint32_t i = 0; i < NVM_WORDS; ++i) dst[i] = src[i];
    __DSB(); __ISB();
    const int r = wait_idle(PROGRAM_MS, NULL);
    bank_close();
    cache_drop(MAP_CFG_ADDR + off, FLASH_WORD_BYTES);
    return r;
}

int nvm_erase(uint32_t sector)
{
    if (sector >= MAP_CFG_SECTORS || bank_open() != 0) return -1;
    FLASH->CR2 = (FLASH->CR2 & ~(FLASH_CR_PG | FLASH_CR_SNB | FLASH_CR_PSIZE)) | FLASH_CR_PSIZE | FLASH_CR_SER |
                 ((MAP_CFG_FIRST + sector) << FLASH_CR_SNB_Pos);
    FLASH->CR2 |= FLASH_CR_START;
    __DSB();
    const int r = wait_idle(ERASE_MS, s_wait);
    bank_close();
    cache_drop(MAP_CFG_ADDR + sector * FLASH_SECTOR_BYTES, FLASH_SECTOR_BYTES);
    return r;
}
