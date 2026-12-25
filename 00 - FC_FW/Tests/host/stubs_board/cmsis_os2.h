/* Host stand-in for CMSIS-RTOS2: only what app_main.c uses, given a behaviour by test_flight_loop.c. */
#ifndef BOARD_STUB_CMSIS_OS2_H
#define BOARD_STUB_CMSIS_OS2_H

#include <stdint.h>
#include <stddef.h>

typedef void *osThreadId_t;
typedef void *osMessageQueueId_t;
typedef void (*osThreadFunc_t)(void *arg);
typedef enum { osOK = 0, osError = -1 } osStatus_t;
typedef enum { osPriorityBelowNormal = 16, osPriorityRealtime = 48 } osPriority_t;
typedef struct { const char *name; uint32_t stack_size; osPriority_t priority; } osThreadAttr_t;
#define osFlagsWaitAny  0u
#define osFlagsError    0x80000000u

osThreadId_t       osThreadNew(osThreadFunc_t f, void *arg, const osThreadAttr_t *attr);
uint32_t           osThreadFlagsSet(osThreadId_t t, uint32_t flags);
uint32_t           osThreadFlagsWait(uint32_t flags, uint32_t options, uint32_t timeout_ms);
osMessageQueueId_t osMessageQueueNew(uint32_t n, uint32_t size, const void *attr);
osStatus_t         osMessageQueuePut(osMessageQueueId_t q, const void *msg, uint8_t prio, uint32_t timeout_ms);
osStatus_t         osMessageQueueGet(osMessageQueueId_t q, void *msg, uint8_t *prio, uint32_t timeout_ms);
uint32_t           osKernelGetTickCount(void);
osStatus_t         osDelay(uint32_t ms);

#endif /* BOARD_STUB_CMSIS_OS2_H */
