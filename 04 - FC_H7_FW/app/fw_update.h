/**
 * @file  fw_update.h
 * @brief Receives a new firmware for this STM32H743 over USB or Bluetooth and hands it to the bootloader (ADR 0024).
 *
 *   IDLE -> FW_BEGIN -> ERASING -> RECEIVING -> CHECKING -> READY -> FW_APPLY -> RESTARTING
 *
 * The image goes into slot 1. The running firmware is not touched: an update that stops at any point changes nothing. The
 * signature is checked here with the code of the bootloader, which checks it again before the swap.
 *
 *   - no arming and no saving from FW_BEGIN until READY or the end (fc_flash_begin): the transfer owns the flash of bank 2;
 *   - blocks are taken in order only. One that is lost, repeated or too early is dropped without a word: the sender goes back
 *     to `next` of the FW frame, also after a disconnection. FW_BEGIN of the same image goes on from there;
 *   - no request to the bootloader before the signature is good and FW_APPLY has come.
 *
 * Contexts: fwu_data in the interrupt of the UART (BLE) or in the log task (USB), of the link of the transfer only; fwu_work
 * in its own task of low priority, the only one that writes; the others in the AppTask. No HAL, no RTOS.
 */
#ifndef FW_UPDATE_H
#define FW_UPDATE_H

#include <stdint.h>
#include "app_task.h"
#include "flash_map.h"

#define FWU_RING       8192u        /**< bytes received and not written yet, power of 2 */
#define FWU_ROOM_MAX   6144u        /**< offered to the sender; with the frames around them, below USBL_RX_SIZE */
#define FWU_ACK_BYTES  1024u        /**< a frame at least every so many bytes */
#define FWU_FRAME_MS   200u
#define FWU_TIMEOUT_MS 120000u      /**< without data: time to connect again */
#define FWU_RESTART_MS 500u         /**< the last frame and the ACK go out */

enum { FWU_BLE = 0, FWU_USB = 1 };

/** 0 = ok for the int functions. Offsets from the start of slot 1 */
typedef struct {
    int      (*erase)(uint32_t off);                    /**< one sector; other tasks run meanwhile */
    int      (*program)(uint32_t off, const uint32_t w[FLASH_WORD_BYTES / 4u]);
    int      (*check)(void);                            /**< slot 1: hash, signature, board */
    int      (*request)(void);                          /**< slot 1 at the next start, on trial */
    uint8_t  (*confirmed)(void);                        /**< the running firmware needs no way back */
    uint8_t  (*still)(void);                            /**< disarmed, no motor test */
    uint8_t  (*cmd_max)(uint8_t link);                  /**< longest FW_DATA that this link carries */
    void     (*restart)(void);
    uint8_t  *ring;                                     /**< FWU_RING bytes */
    uint8_t  run[8];                                    /**< pv2_fw_t */
    uint32_t board;
} fwu_port_t;

void fwu_init(const fwu_port_t *port);
extern const app_fw_t g_fwu;                            /**< for app_task_cfg_t.fw */

void fwu_data_ble(const uint8_t *cmd, uint16_t len);    /**< for appl_on_bulk() */
void fwu_data_usb(const uint8_t *cmd, uint16_t len);    /**< for usbl_on_bulk() */

/** One step; 0 = nothing to do now */
uint8_t fwu_work(void);

#endif /* FW_UPDATE_H */
