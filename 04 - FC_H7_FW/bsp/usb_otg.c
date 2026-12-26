/**
 * @file  usb_otg.c
 * @brief USB device of the STM32H743: OTG_FS on PA11 and PA12, full speed, internal transceiver. Clock, supply, interrupt and
 *        packet memory for ST's driver (vendor/st_hal_pcd). The device itself is the one of App/bsp: usb_cdc.c.
 *
 * - 48 MHz from the external clock of the board, through PLL3: USB wants 0.25 %, and the internal 48 MHz oscillator is within
 *   that only after it has been trimmed on the PC. Without the external clock there is no USB.
 * - The CPU moves the bytes, without DMA: the buffers may be in DTCM.
 * - VBUS is not wired to the OTG block. The device shows itself at once; a cable pulled out is seen as a suspended bus after
 *   3 ms, and then the device is no longer "configured".
 * - The interrupt is below the ones of the IMU and of the bridge: a packet of 64 bytes must not delay a sample.
 */
#include "stm32h7xx_hal.h"
#include "clock.h"
#include "cmsis_os2.h"
#include "pins.h"
#include "usbd_conf.h"
#include "usbd_core.h"
#include "usbd_cdc.h"

#define IRQ_PRIO     7u
#define SUPPLY_LOOPS 100000u                     /* the detector needs some microseconds */

/* packet memory in words of 32 bits, 1024 in all: reception, then the IN endpoints. At least 16 each */
#define FIFO_RX      128u
#define FIFO_EP0     32u
#define FIFO_DATA    256u                        /* 16 packets: the interrupt has time */
#define FIFO_CMD     16u
_Static_assert(FIFO_RX + FIFO_EP0 + FIFO_DATA + FIFO_CMD <= 1024u, "packet memory");
_Static_assert((CDC_IN_EP & 0x7Fu) == 1u && (CDC_CMD_EP & 0x7Fu) == 2u, "one FIFO for each IN endpoint, in order");

static PCD_HandleTypeDef s_pcd;

/* ------------------------------------------------------------ what ST's driver asks for */
uint32_t HAL_GetTick(void)          { return osKernelGetTickCount(); }
void     HAL_Delay(uint32_t ms)     { (void)osDelay(ms); }
uint32_t HAL_RCC_GetHCLKFreq(void)  { return CLOCK_AHB_HZ; }

static uint8_t supply_on(void)
{
    PWR->CR3 |= PWR_CR3_USB33DEN;
    for (uint32_t i = 0; i < SUPPLY_LOOPS; ++i) if (PWR->CR3 & PWR_CR3_USB33RDY) return 1u;
    return 0u;
}

/* other tasks of the start switch clocks in the same registers */
static void clock_on(void)
{
    const uint32_t m = __get_PRIMASK();
    __disable_irq();
    RCC->D2CCIP2R = (RCC->D2CCIP2R & ~RCC_D2CCIP2R_USBSEL) | RCC_D2CCIP2R_USBSEL_1;      /* PLL3 Q */
    RCC->AHB1ENR |= RCC_AHB1ENR_USB2OTGFSEN;
    (void)RCC->AHB1ENR;
    RCC->AHB1LPENR &= ~RCC_AHB1LPENR_USB2OTGFSULPILPEN;                                 /* or the core stops when the CPU sleeps */
    __set_PRIMASK(m);
}

/* called by HAL_PCD_Init() */
void HAL_PCD_MspInit(PCD_HandleTypeDef *pcd)
{
    (void)pcd;
    clock_on();
    pin_to_peripheral(PIN_USB_DM);
    pin_to_peripheral(PIN_USB_DP);
    NVIC_SetPriority(OTG_FS_IRQn, IRQ_PRIO);
    NVIC_EnableIRQ(OTG_FS_IRQn);
}

void OTG_FS_IRQHandler(void) { HAL_PCD_IRQHandler(&s_pcd); }

/* ------------------------------------------------------------ USB library */
static HAL_StatusTypeDef fifos(void)
{
    HAL_StatusTypeDef r = HAL_PCDEx_SetRxFiFo(&s_pcd, FIFO_RX);
    if (r == HAL_OK) r = HAL_PCDEx_SetTxFiFo(&s_pcd, 0u, FIFO_EP0);
    if (r == HAL_OK) r = HAL_PCDEx_SetTxFiFo(&s_pcd, CDC_IN_EP & 0x7Fu, FIFO_DATA);
    if (r == HAL_OK) r = HAL_PCDEx_SetTxFiFo(&s_pcd, CDC_CMD_EP & 0x7Fu, FIFO_CMD);
    return r;
}

USBD_StatusTypeDef USBD_LL_Init(USBD_HandleTypeDef *pdev)
{
    if (!clock_usb48() || !supply_on()) return USBD_FAIL;
    s_pcd.pData = pdev;
    pdev->pData = &s_pcd;
    s_pcd.Instance = USB_OTG_FS;
    s_pcd.Init.dev_endpoints = 9u;
    s_pcd.Init.speed = PCD_SPEED_FULL;
    s_pcd.Init.phy_itface = PCD_PHY_EMBEDDED;
    s_pcd.Init.dma_enable = 0u;
    s_pcd.Init.vbus_sensing_enable = 0u;
    if (HAL_PCD_Init(&s_pcd) != HAL_OK) return USBD_FAIL;
    return fifos() == HAL_OK ? USBD_OK : USBD_FAIL;
}
