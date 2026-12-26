/**
 * @file  usbd_glue.c
 * @brief Calls between the ST USB device library and ST's PCD driver, the same
 *        for the STM32WB55 and the STM32H743. The parts that depend on the
 *        chip (clock, interrupt, packet memory: USBD_LL_Init()) are in
 *        usbd_conf.c and in 04 - FC_H7_FW/bsp/usb_otg.c.
 *
 * USBD_LL_Transmit() is the only call that comes from a task too (the pump of
 * usb_cdc.c): see USBD_IRQ_OFF in usbd_conf.h.
 */
#include "usbd_conf.h"
#include "usbd_core.h"
#include "usbd_cdc.h"

/* ------------------------------------------------------------------ PCD -> USBD */
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *pcd)          { USBD_LL_SetupStage((USBD_HandleTypeDef *)pcd->pData, (uint8_t *)pcd->Setup); }
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *pcd, uint8_t ep) { USBD_LL_DataOutStage((USBD_HandleTypeDef *)pcd->pData, ep, pcd->OUT_ep[ep].xfer_buff); }
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *pcd, uint8_t ep)  { USBD_LL_DataInStage((USBD_HandleTypeDef *)pcd->pData, ep, pcd->IN_ep[ep].xfer_buff); }
void HAL_PCD_SOFCallback(PCD_HandleTypeDef *pcd)                  { USBD_LL_SOF((USBD_HandleTypeDef *)pcd->pData); }
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *pcd)
{
    USBD_LL_SetSpeed((USBD_HandleTypeDef *)pcd->pData, USBD_SPEED_FULL);
    USBD_LL_Reset((USBD_HandleTypeDef *)pcd->pData);
}
void HAL_PCD_SuspendCallback(PCD_HandleTypeDef *pcd)              { USBD_LL_Suspend((USBD_HandleTypeDef *)pcd->pData); }
void HAL_PCD_ResumeCallback(PCD_HandleTypeDef *pcd)               { USBD_LL_Resume((USBD_HandleTypeDef *)pcd->pData); }
void HAL_PCD_ISOOUTIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t ep) { USBD_LL_IsoOUTIncomplete((USBD_HandleTypeDef *)pcd->pData, ep); }
void HAL_PCD_ISOINIncompleteCallback(PCD_HandleTypeDef *pcd, uint8_t ep)  { USBD_LL_IsoINIncomplete((USBD_HandleTypeDef *)pcd->pData, ep); }
void HAL_PCD_ConnectCallback(PCD_HandleTypeDef *pcd)              { USBD_LL_DevConnected((USBD_HandleTypeDef *)pcd->pData); }
void HAL_PCD_DisconnectCallback(PCD_HandleTypeDef *pcd)           { USBD_LL_DevDisconnected((USBD_HandleTypeDef *)pcd->pData); }

/* ------------------------------------------------------------------ USBD_LL */
static USBD_StatusTypeDef st(HAL_StatusTypeDef h)
{
    return h == HAL_OK ? USBD_OK : (h == HAL_BUSY ? USBD_BUSY : USBD_FAIL);
}

USBD_StatusTypeDef USBD_LL_DeInit(USBD_HandleTypeDef *pdev)  { return st(HAL_PCD_DeInit((PCD_HandleTypeDef *)pdev->pData)); }
USBD_StatusTypeDef USBD_LL_Start(USBD_HandleTypeDef *pdev)   { return st(HAL_PCD_Start((PCD_HandleTypeDef *)pdev->pData)); }
USBD_StatusTypeDef USBD_LL_Stop(USBD_HandleTypeDef *pdev)    { return st(HAL_PCD_Stop((PCD_HandleTypeDef *)pdev->pData)); }

USBD_StatusTypeDef USBD_LL_OpenEP(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t type, uint16_t mps)
{
    return st(HAL_PCD_EP_Open((PCD_HandleTypeDef *)pdev->pData, ep, mps, type));
}
USBD_StatusTypeDef USBD_LL_CloseEP(USBD_HandleTypeDef *pdev, uint8_t ep)      { return st(HAL_PCD_EP_Close((PCD_HandleTypeDef *)pdev->pData, ep)); }
USBD_StatusTypeDef USBD_LL_FlushEP(USBD_HandleTypeDef *pdev, uint8_t ep)      { return st(HAL_PCD_EP_Flush((PCD_HandleTypeDef *)pdev->pData, ep)); }
USBD_StatusTypeDef USBD_LL_StallEP(USBD_HandleTypeDef *pdev, uint8_t ep)      { return st(HAL_PCD_EP_SetStall((PCD_HandleTypeDef *)pdev->pData, ep)); }
USBD_StatusTypeDef USBD_LL_ClearStallEP(USBD_HandleTypeDef *pdev, uint8_t ep) { return st(HAL_PCD_EP_ClrStall((PCD_HandleTypeDef *)pdev->pData, ep)); }

uint8_t USBD_LL_IsStallEP(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    PCD_HandleTypeDef *h = (PCD_HandleTypeDef *)pdev->pData;
    return (ep & 0x80u) ? h->IN_ep[ep & 0x7Fu].is_stall : h->OUT_ep[ep & 0x7Fu].is_stall;
}

USBD_StatusTypeDef USBD_LL_SetUSBAddress(USBD_HandleTypeDef *pdev, uint8_t addr)
{
    return st(HAL_PCD_SetAddress((PCD_HandleTypeDef *)pdev->pData, addr));
}

USBD_StatusTypeDef USBD_LL_Transmit(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t *buf, uint32_t size)
{
    USBD_IRQ_OFF();
    const USBD_StatusTypeDef r = st(HAL_PCD_EP_Transmit((PCD_HandleTypeDef *)pdev->pData, ep, buf, size));
    USBD_IRQ_ON();
    return r;
}

USBD_StatusTypeDef USBD_LL_PrepareReceive(USBD_HandleTypeDef *pdev, uint8_t ep, uint8_t *buf, uint32_t size)
{
    return st(HAL_PCD_EP_Receive((PCD_HandleTypeDef *)pdev->pData, ep, buf, size));
}

uint32_t USBD_LL_GetRxDataSize(USBD_HandleTypeDef *pdev, uint8_t ep)
{
    return HAL_PCD_EP_GetRxCount((PCD_HandleTypeDef *)pdev->pData, ep);
}

void USBD_LL_Delay(uint32_t ms) { HAL_Delay(ms); }

/* ------------------------------------------------------------------ static memory */
void *USBD_static_malloc(uint32_t size)
{
    static uint32_t mem[(sizeof(USBD_CDC_HandleTypeDef) / 4u) + 1u];
    return size <= sizeof mem ? mem : NULL;
}
void USBD_static_free(void *p) { (void)p; }
