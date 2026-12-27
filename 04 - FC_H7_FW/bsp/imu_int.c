/**
 * @file  imu_int.c
 * @brief EXTI lines of INT1 of the two IMUs (see imu_int.h). PE0 and PC13 on both boards.
 */
#include "imu_int.h"
#include "fault.h"
#include "pins.h"
#include "stm32h7xx.h"

static void (*s_edge)(void);
static void (*s_edge2)(void);
static volatile uint32_t s_cyc, s_count, s_cyc2, s_count2;

void imu_int_init(void (*edge_isr)(void))
{
    s_edge = edge_isr;
    pin_pull(PIN_IMU1_INT1, PIN_PULL_DOWN);   /* no IMU: no interrupts from a floating input */
    if (pin_irq_rising(PIN_IMU1_INT1) != 0u) fault_stop(FAULT_ASSERT);   /* another pin needs another vector */
    NVIC_SetPriority(EXTI0_IRQn, 5u);
    NVIC_EnableIRQ(EXTI0_IRQn);
}

/* line 13 is also the one of BARO_INT (PD13) on the flight board: the barometer is polled */
void imu_int2_init(void (*edge_isr)(void))
{
    s_edge2 = edge_isr;
    pin_pull(PIN_IMU2_INT1, PIN_PULL_DOWN);
    if (pin_irq_rising(PIN_IMU2_INT1) != 13u) fault_stop(FAULT_ASSERT);
    NVIC_SetPriority(EXTI15_10_IRQn, 5u);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

uint32_t imu_int2_cycles(void) { return s_cyc2; }
uint32_t imu_int2_count(void)  { return s_count2; }

uint32_t imu_int_cycles(void) { return s_cyc; }
uint32_t imu_int_count(void)  { return s_count; }

void EXTI0_IRQHandler(void)
{
    s_cyc = DWT->CYCCNT;
    EXTI_D1->PR1 = 1u;
    s_count++;
    s_edge();
}

void EXTI15_10_IRQHandler(void)
{
    s_cyc2 = DWT->CYCCNT;
    EXTI_D1->PR1 = 1u << 13;
    s_count2++;
    s_edge2();
}
