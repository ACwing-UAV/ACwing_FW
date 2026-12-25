/**
 * @file  clock.c
 */
#include "clock.h"
#include "main.h"

static void must(HAL_StatusTypeDef st) { if (st != HAL_OK) Error_Handler(); }

void clock_init(void)
{
    HAL_PWR_EnableBkUpAccess();
    __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_MEDIUMHIGH);         /* as ST's examples for this module */
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    RCC_OscInitTypeDef o = { 0 };
    o.OscillatorType = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_LSI1 | RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_LSE;
    o.HSEState = RCC_HSE_ON;
    o.LSEState = RCC_LSE_ON;
    o.HSIState = RCC_HSI_ON;
    o.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    o.LSIState = RCC_LSI_ON;
    o.PLL.PLLState = RCC_PLL_ON;
    o.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    o.PLL.PLLM = RCC_PLLM_DIV2;
    o.PLL.PLLN = 8;
    o.PLL.PLLP = RCC_PLLP_DIV2;
    o.PLL.PLLR = RCC_PLLR_DIV2;
    o.PLL.PLLQ = RCC_PLLQ_DIV2;
    must(HAL_RCC_OscConfig(&o));

    RCC_ClkInitTypeDef c = { 0 };
    c.ClockType = RCC_CLOCKTYPE_HCLK4 | RCC_CLOCKTYPE_HCLK2 | RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    c.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    c.AHBCLKDivider = RCC_SYSCLK_DIV1;
    c.APB1CLKDivider = RCC_HCLK_DIV1;
    c.APB2CLKDivider = RCC_HCLK_DIV1;
    c.AHBCLK2Divider = RCC_SYSCLK_DIV2;                         /* radio core: 32 MHz */
    c.AHBCLK4Divider = RCC_SYSCLK_DIV1;
    must(HAL_RCC_ClockConfig(&c, FLASH_LATENCY_3));

    RCC_PeriphCLKInitTypeDef p = { 0 };
    p.PeriphClockSelection = RCC_PERIPHCLK_SMPS | RCC_PERIPHCLK_RFWAKEUP | RCC_PERIPHCLK_USART1;
    p.RFWakeUpClockSelection = RCC_RFWKPCLKSOURCE_LSE;
    p.SmpsClockSelection = RCC_SMPSCLKSOURCE_HSI;
    p.SmpsDivSelection = RCC_SMPSCLKDIV_RANGE0;
    p.Usart1ClockSelection = RCC_USART1CLKSOURCE_PCLK2;         /* 64 MHz / 2 Mbaud = 32, exact */
    must(HAL_RCCEx_PeriphCLKConfig(&p));
}
