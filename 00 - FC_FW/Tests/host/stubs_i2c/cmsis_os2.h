/* Host stand-in for CMSIS-RTOS2: only what bsp/imu_i2c.c uses, given a behaviour by test_i2c.c. */
#ifndef I2C_STUB_CMSIS_OS2_H
#define I2C_STUB_CMSIS_OS2_H

#include <stdint.h>
#include <stddef.h>

typedef void *osThreadId_t;
typedef void *osMutexId_t;
typedef enum { osOK = 0, osErrorTimeout = -2 } osStatus_t;
typedef enum { osKernelInactive = 0, osKernelRunning = 2 } osKernelState_t;
typedef struct { const char *name; uint32_t attr_bits; } osMutexAttr_t;
#define osMutexPrioInherit  2u
#define osFlagsWaitAny      0u
#define osFlagsError        0x80000000u
#define osFlagsErrorTimeout 0xFFFFFFFEu

osMutexId_t     osMutexNew(const osMutexAttr_t *a);
osStatus_t      osMutexAcquire(osMutexId_t m, uint32_t timeout_ms);
osStatus_t      osMutexRelease(osMutexId_t m);
osKernelState_t osKernelGetState(void);
osThreadId_t    osThreadGetId(void);
uint32_t        osThreadFlagsSet(osThreadId_t t, uint32_t flags);
uint32_t        osThreadFlagsClear(uint32_t flags);
uint32_t        osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout_ms);
osStatus_t      osDelay(uint32_t ms);

#endif /* I2C_STUB_CMSIS_OS2_H */
