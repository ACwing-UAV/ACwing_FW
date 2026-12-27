/**
 * @file  main.c
 * @brief Start of the bridge: clocks, the peripherals the ST stack needs, threads.
 */
#include "main.h"
#include "app_entry.h"
#include "bridge.h"
#include "clock.h"
#include "cmsis_os2.h"
#include "periph.h"
#include "rom_boot.h"

int main(void)
{
    rom_boot_leave();
    const uint8_t cause = (uint8_t)(RCC->CSR >> 24);
    __HAL_RCC_CLEAR_RESET_FLAGS();
    HAL_Init();
    MX_APPE_Config();                       /* HSE trim of the module, from its OTP: before the clocks */
    clock_init();
    periph_init();
    if (osKernelInitialize() != osOK) Error_Handler();
    bridge_start(cause);
    MX_APPE_Init();                         /* starts the radio core; app_ble.c goes on when it is ready */
    (void)osKernelStart();
    Error_Handler();
}

/* No STATUS from here on: the flight MCU resets this MCU within 0.6 s, or 3 s after the last reset */
void Error_Handler(void)
{
    __disable_irq();
    for (;;) { }
}
