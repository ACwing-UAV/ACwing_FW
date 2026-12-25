/**
 * @file  periph.c
 * @brief Same settings as the generated files of 00 - FC_FW. The handles have the names that app_entry.c and app_ble.c use.
 */
#include "periph.h"
#include "main.h"
#include "app_common.h"
#include "shci.h"

#ifdef STM32WB5Mxx
_Static_assert(CFG_BLE_LS_SOURCE & SHCI_C2_BLE_INIT_CFG_BLE_LS_MOD5MM_DEV, "the radio core must know that this is the module");
#endif

IPCC_HandleTypeDef hipcc;
RTC_HandleTypeDef  hrtc;
RNG_HandleTypeDef  hrng;

static void must(HAL_StatusTypeDef st) { if (st != HAL_OK) Error_Handler(); }

static void irq(IRQn_Type n, uint32_t prio)
{
    HAL_NVIC_SetPriority(n, prio, 0u);
    HAL_NVIC_EnableIRQ(n);
}

void HAL_MspInit(void)
{
    __HAL_RCC_HSEM_CLK_ENABLE();
    HAL_NVIC_SetPriority(PendSV_IRQn, 15u, 0u);
    irq(HSEM_IRQn, 5u);
}

static void clock_of(uint32_t what, uint32_t rtc, uint32_t rng)
{
    RCC_PeriphCLKInitTypeDef p = { 0 };
    p.PeriphClockSelection = what;
    p.RTCClockSelection = rtc;
    p.RngClockSelection = rng;
    must(HAL_RCCEx_PeriphCLKConfig(&p));
}

void HAL_IPCC_MspInit(IPCC_HandleTypeDef *h)
{
    (void)h;
    __HAL_RCC_IPCC_CLK_ENABLE();
    irq(IPCC_C1_RX_IRQn, 5u);               /* above the UART: the time of arrival is taken here */
    irq(IPCC_C1_TX_IRQn, 5u);
}

void HAL_RTC_MspInit(RTC_HandleTypeDef *h)
{
    (void)h;
    clock_of(RCC_PERIPHCLK_RTC, RCC_RTCCLKSOURCE_LSE, 0u);
    __HAL_RCC_RTC_ENABLE();
    __HAL_RCC_RTCAPB_CLK_ENABLE();
    irq(RTC_WKUP_IRQn, 5u);
}

void HAL_RNG_MspInit(RNG_HandleTypeDef *h)
{
    (void)h;
    clock_of(RCC_PERIPHCLK_RNG, 0u, RCC_RNGCLKSOURCE_LSI);
    __HAL_RCC_RNG_CLK_ENABLE();
}

void periph_init(void)
{
    hipcc.Instance = IPCC;
    must(HAL_IPCC_Init(&hipcc));

    hrtc.Instance = RTC;
    hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
    hrtc.Init.AsynchPrediv = CFG_RTC_ASYNCH_PRESCALER;
    hrtc.Init.SynchPrediv = CFG_RTC_SYNCH_PRESCALER;
    hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
    hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
    hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
    hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
    must(HAL_RTC_Init(&hrtc));
    must(HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 0u, RTC_WAKEUPCLOCK_RTCCLK_DIV16));

    hrng.Instance = RNG;
    hrng.Init.ClockErrorDetection = RNG_CED_ENABLE;
    must(HAL_RNG_Init(&hrng));
}
