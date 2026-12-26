/**
 * @file  stm32h7xx_hal_def.h
 * @brief The definitions of ST's HAL that the USB driver of vendor/st_hal_pcd uses. The rest of the HAL is not in this firmware.
 */
#ifndef STM32H7XX_HAL_DEF_H
#define STM32H7XX_HAL_DEF_H

#include <stddef.h>
#include "stm32h7xx.h"

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum { HAL_UNLOCKED = 0, HAL_LOCKED = 1 } HAL_LockTypeDef;

#define UNUSED(x)        ((void)(x))
#define __weak           __attribute__((weak))
#define assert_param(x)  ((void)0)
#define __HAL_LOCK(h)    do { if ((h)->Lock == HAL_LOCKED) return HAL_BUSY; (h)->Lock = HAL_LOCKED; } while (0)
#define __HAL_UNLOCK(h)  do { (h)->Lock = HAL_UNLOCKED; } while (0)

#endif /* STM32H7XX_HAL_DEF_H */
