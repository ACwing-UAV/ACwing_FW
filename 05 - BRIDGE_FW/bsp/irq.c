/**
 * @file  irq.c
 * @brief Interrupts of the ST stack and faults. The UART has its own in link_uart.c; SVC, PendSV and SysTick are the RTOS's.
 */
#include "main.h"
#include "app_common.h"
#include "hw_if.h"

extern IPCC_HandleTypeDef hipcc;
extern RTC_HandleTypeDef  hrtc;
extern TIM_HandleTypeDef  htim17;           /* HAL time base */

/* a fault ends the STATUS frames: the flight MCU resets this MCU */
void NMI_Handler(void)        { Error_Handler(); }
void HardFault_Handler(void)  { Error_Handler(); }
void MemManage_Handler(void)  { Error_Handler(); }
void BusFault_Handler(void)   { Error_Handler(); }
void UsageFault_Handler(void) { Error_Handler(); }
void fault_assert(void)       { Error_Handler(); }          /* configASSERT of the shared FreeRTOSConfig.h */
void vApplicationStackOverflowHook(void *task, char *name) { (void)task; (void)name; Error_Handler(); }

/* app_conf.h turns these HAL names into the handlers of the ST stack */
void IPCC_C1_RX_IRQHandler(void) { HAL_IPCC_RX_IRQHandler(&hipcc); }
void IPCC_C1_TX_IRQHandler(void) { HAL_IPCC_TX_IRQHandler(&hipcc); }
void RTC_WKUP_IRQHandler(void)   { HAL_RTCEx_WakeUpTimerIRQHandler(&hrtc); }
void HSEM_IRQHandler(void)       { HAL_HSEM_IRQHandler(); }

void TIM1_TRG_COM_TIM17_IRQHandler(void) { HAL_TIM_IRQHandler(&htim17); }
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h) { if (h->Instance == TIM17) HAL_IncTick(); }
