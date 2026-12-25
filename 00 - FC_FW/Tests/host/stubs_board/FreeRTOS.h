/* Host stand-in for FreeRTOS.h: the types app_main.c uses (see task.h). */
#ifndef BOARD_STUB_FREERTOS_H
#define BOARD_STUB_FREERTOS_H

#include <stdint.h>
#include <stddef.h>

typedef unsigned long UBaseType_t;
typedef uint32_t      StackType_t;
size_t xPortGetMinimumEverFreeHeapSize(void);

#endif /* BOARD_STUB_FREERTOS_H */
