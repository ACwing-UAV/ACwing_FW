/* Host stand-in for the FreeRTOS task.h: the calls of mem_health() in app_main.c. */
#ifndef BOARD_STUB_TASK_H
#define BOARD_STUB_TASK_H

#include "FreeRTOS.h"

typedef void *TaskHandle_t;
typedef struct { TaskHandle_t xHandle; uint16_t usStackHighWaterMark; } TaskStatus_t;
uint32_t    ulTaskGetIdleRunTimeCounter(void);
UBaseType_t uxTaskGetNumberOfTasks(void);
UBaseType_t uxTaskGetSystemState(TaskStatus_t *t, UBaseType_t n, uint32_t *run_time);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t t);
const char *pcTaskGetName(TaskHandle_t t);

#endif /* BOARD_STUB_TASK_H */
