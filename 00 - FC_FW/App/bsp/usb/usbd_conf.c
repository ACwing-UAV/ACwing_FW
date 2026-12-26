/**
 * @file  usbd_conf.c
 * @brief USB FS device of the STM32WB55 (PA11/PA12): clock, interrupt and
 *        packet memory. Written after the ST template usbd_conf_template.c and
 *        the STM32CubeWB CDC examples. The calls between the USB library and
 *        the driver are in usbd_glue.c, the same for the STM32H743.
 *
 * Clocking: the USB peripheral runs from HSI48, trimmed by the CRS on the
 * USB start-of-frame (no crystal needed). On the WB55, CPU2 also uses HSI48
 * (RNG): CPU1 holds hardware semaphore CFG_HW_CLK48_CONFIG_SEMID while USB is
 * on, so CPU2 never switches HSI48 off (AN5289 §4.7).
 */
#include "usbd_conf.h"
#include "usbd_core.h"
#include "usbd_cdc.h"
#include "hw_conf.h"
#include "stm32wbxx_ll_crs.h"
#include "stm32wbxx_ll_rcc.h"
#include "stm32wbxx_ll_hsem.h"
#include "stm32wbxx_ll_bus.h"

PCD_HandleTypeDef hpcd_USB_FS;

/* ------------------------------------------------------------------ clocks */
static void clk48_on(void)
{
    /* keep HSI48 on for us: CPU2 checks this semaphore before turning it off */
    while (LL_HSEM_1StepLock(HSEM, CFG_HW_CLK48_CONFIG_SEMID)) { }
    while (LL_HSEM_1StepLock(HSEM, CFG_HW_RCC_SEMID)) { }
    LL_RCC_HSI48_Enable();
    while (!LL_RCC_HSI48_IsReady()) { }
    LL_RCC_SetUSBClockSource(LL_RCC_USB_CLKSOURCE_HSI48);
    LL_HSEM_ReleaseLock(HSEM, CFG_HW_RCC_SEMID, 0);

    /* CRS: trim HSI48 on the 1 kHz USB SOF */
    LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_CRS);
    LL_CRS_SetSyncDivider(LL_CRS_SYNC_DIV_1);
    LL_CRS_SetSyncPolarity(LL_CRS_SYNC_POLARITY_RISING);
    LL_CRS_SetSyncSignalSource(LL_CRS_SYNC_SOURCE_USB);
    LL_CRS_SetReloadCounter(__LL_CRS_CALC_CALCULATE_RELOADVALUE(48000000u, 1000u));
    LL_CRS_SetFreqErrorLimit(34u);
    LL_CRS_EnableAutoTrimming();
    LL_CRS_EnableFreqErrorCounter();
}

/* ------------------------------------------------------------------ MSP */
void HAL_PCD_MspInit(PCD_HandleTypeDef *pcd)
{
    if (pcd->Instance != USB) return;
    /* PA11/PA12 are set to AF10 (USB) by MX_GPIO_Init */
    clk48_on();
    __HAL_RCC_USB_CLK_ENABLE();
    HAL_PWREx_EnableVddUSB();
    /* below configMAX_SYSCALL_INTERRUPT_PRIORITY: the callbacks use no RTOS call, but keep it safe */
    HAL_NVIC_SetPriority(USB_LP_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(USB_LP_IRQn);
}

void HAL_PCD_MspDeInit(PCD_HandleTypeDef *pcd)
{
    if (pcd->Instance != USB) return;
    __HAL_RCC_USB_CLK_DISABLE();
    HAL_NVIC_DisableIRQ(USB_LP_IRQn);
}

void USB_LP_IRQHandler(void) { HAL_PCD_IRQHandler(&hpcd_USB_FS); }

/* ------------------------------------------------------------------ USBD_LL */
USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    hpcd_USB_FS.pData = pdev;
    pdev->pData = &hpcd_USB_FS;
    hpcd_USB_FS.Instance = USB;
    hpcd_USB_FS.Init.dev_endpoints = 8;
    hpcd_USB_FS.Init.speed = PCD_SPEED_FULL;
    hpcd_USB_FS.Init.phy_itface = PCD_PHY_EMBEDDED;
    hpcd_USB_FS.Init.Sof_enable = DISABLE;
    hpcd_USB_FS.Init.low_power_enable = DISABLE;
    hpcd_USB_FS.Init.lpm_enable = DISABLE;
    hpcd_USB_FS.Init.battery_charging_enable = DISABLE;
    if (HAL_PCD_Init(&hpcd_USB_FS) != HAL_OK) return USBD_FAIL;

    /* packet memory: 8 × 8-byte BTABLE, then the endpoint buffers */
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x00, PCD_SNG_BUF, 0x18);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, 0x80, PCD_SNG_BUF, 0x58);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, CDC_IN_EP,  PCD_SNG_BUF, 0xC0);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, CDC_OUT_EP, PCD_SNG_BUF, 0x110);
    HAL_PCDEx_PMAConfig(&hpcd_USB_FS, CDC_CMD_EP, PCD_SNG_BUF, 0x100);
    return USBD_OK;
}
