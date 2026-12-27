/**
 * @file  rom_boot.c
 */
#include "rom_boot.h"
#include "flow_regs.h"
#include "stm32c0xx.h"

/* magic, major, minor, patch, 0: at 0xC0 of the image (linker script) */
__attribute__((section(".fw_id"), used)) static const uint8_t k_id[8] =
    { 'A', 'C', 'W', 'F', FLOW_FW_MAJOR, FLOW_FW_MINOR, FLOW_FW_PATCH, 0u };

static uint32_t flag(void) { return FLASH->ACR & FLASH_ACR_PROGEMPTY; }

void rom_boot_enter(void)
{
    FLASH->ACR |= FLASH_ACR_PROGEMPTY;
    if (flag()) NVIC_SystemReset();
}

void rom_boot_leave(void)
{
    if (!flag()) return;
    FLASH->ACR &= ~FLASH_ACR_PROGEMPTY;
    if (!flag()) NVIC_SystemReset();
}
