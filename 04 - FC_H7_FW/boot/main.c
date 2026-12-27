/**
 * @file  main.c
 * @brief Bootloader of the STM32H743: MCUboot (ADR 0021).
 *
 *   1. motor outputs safe, before anything else (pins.c of the board). They stay so until the application takes over;
 *   2. boot_go(): puts a new image in place for a first run, takes back the old one if the new one was not confirmed, checks
 *      hash, signature and board of the image to start;
 *   3. watchdog on, jump. A new image that stops before it starts its own watchdog is so taken back too.
 *
 * It runs on the internal 64 MHz oscillator, the state after a reset, and leaves the clocks as they are: no crystal needed to
 * start, nothing for the application to undo. LED: it flickers during a swap, some tens of seconds;
 * on, fixed = no image to start: load one with the debugger or over USB (BOOT button, ROM bootloader).
 */
#include "bootutil/bootutil.h"
#include "bootutil/fault_injection_hardening.h"
#include "bootutil/image.h"
#include "boot_layout.h"
#include "iwdg.h"
#include "pins.h"
#include "slot_flash.h"
#include "stm32h7xx.h"

#define FIRST_RUN_MS 500u           /* reset to iwdg_start() of the application: some ms, 100 with a crystal that fails */

void boot_feed(void)
{
    static uint8_t on;
    iwdg_feed();                    /* runs only if an option byte starts it by hardware */
    pin_write(PIN_LED_STAT, on ^= 1u);
}

/* The flash is Device memory but for the sector of this code: no speculative read can meet a damaged word */
static void mpu_on(void)
{
    ARM_MPU_Disable();
    MPU->RBAR = ARM_MPU_RBAR(0u, MAP_BANK1_ADDR);
    MPU->RASR = ARM_MPU_RASR(1u, ARM_MPU_AP_FULL, 0u, 1u, 0u, 1u, 0u, ARM_MPU_REGION_SIZE_2MB);
    MPU->RBAR = ARM_MPU_RBAR(1u, MAP_BOOT_ADDR);
    MPU->RASR = ARM_MPU_RASR(0u, ARM_MPU_AP_PRO, 0u, 0u, 1u, 0u, 0u, ARM_MPU_REGION_SIZE_128KB);
    ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
}

static void flash_64mhz(void)       /* one wait state instead of the seven after a reset */
{
    FLASH->ACR = FLASH_ACR_LATENCY_1WS | (1u << FLASH_ACR_WRHIGHFREQ_Pos);
    (void)FLASH->ACR;
}

static void __attribute__((noreturn)) stop(void)
{
    pin_write(PIN_LED_STAT, 1u);
    for (;;) { iwdg_feed(); }
}

/* the state after a reset, but for the vector table and the watchdog */
static void __attribute__((noreturn)) jump(uint32_t vectors)
{
    const uint32_t sp = ((const volatile uint32_t *)vectors)[0], pc = ((const volatile uint32_t *)vectors)[1];
    SCB_DisableICache();
    ARM_MPU_Disable();
    SCB->VTOR = vectors;
    __DSB(); __ISB();
    __ASM volatile("msr msp, %0 \n bx %1" :: "r" (sp), "r" (pc));
    __builtin_unreachable();
}

int main(void)
{
    pins_safe();
    mpu_on();
    flash_64mhz();
    SCB_EnableICache();
    acw_flash_set_ops(&g_slot_flash);
    struct boot_rsp rsp;
    FIH_DECLARE(rc, FIH_FAILURE);
    FIH_CALL(boot_go, rc, &rsp);
    if (FIH_NOT_EQ(rc, FIH_SUCCESS)) stop();
    pin_write(PIN_LED_STAT, 0u);
    iwdg_start(FIRST_RUN_MS);
    jump(ACW_FLASH_BASE + rsp.br_image_off + rsp.br_hdr->ih_hdr_size);
}

/* a fault in here: the outputs are safe already */
void HardFault_Handler(void) { stop(); }
