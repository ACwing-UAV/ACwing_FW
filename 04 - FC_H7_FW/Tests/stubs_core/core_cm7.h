/** The Cortex-M7 for the host tests of a register driver: what ST's device header needs, and a cycle counter the test moves. */
#ifndef CORE_CM7_STUB_H
#define CORE_CM7_STUB_H
#include <stdint.h>
#define __I  volatile const
#define __O  volatile
#define __IO volatile
typedef struct { volatile uint32_t CYCCNT; } dwt_stub_t;
extern dwt_stub_t g_dwt;
#define DWT (&g_dwt)
#define __DSB() ((void)0)
/* the waiting loops of bsp/dshot_tim.c and bsp/adc_meas.c move the time of the test */
void test_poll(void);
#define DSHOT_TIM_POLL() test_poll()
#define ADC_POLL() test_poll()
#endif
