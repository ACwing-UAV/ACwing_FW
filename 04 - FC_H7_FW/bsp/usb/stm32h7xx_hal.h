/**
 * @file  stm32h7xx_hal.h
 * @brief Takes the place of the main header of ST's HAL for the USB driver (vendor/st_hal_pcd) and the USB library of App/.
 *        The functions are in usb_otg.c.
 */
#ifndef STM32H7XX_HAL_H
#define STM32H7XX_HAL_H

#include "stm32h7xx_hal_def.h"

#define HAL_PCD_MODULE_ENABLED
#define USE_HAL_PCD_REGISTER_CALLBACKS 0U

uint32_t HAL_GetTick(void);
void     HAL_Delay(uint32_t ms);
uint32_t HAL_RCC_GetHCLKFreq(void);

/* 96-bit identifier of the chip, for the serial number of the USB device */
static inline uint32_t HAL_GetUIDw0(void) { return *(const volatile uint32_t *)UID_BASE; }
static inline uint32_t HAL_GetUIDw1(void) { return *(const volatile uint32_t *)(UID_BASE + 4u); }
static inline uint32_t HAL_GetUIDw2(void) { return *(const volatile uint32_t *)(UID_BASE + 8u); }

#include "stm32h7xx_hal_pcd.h"

#endif /* STM32H7XX_HAL_H */
