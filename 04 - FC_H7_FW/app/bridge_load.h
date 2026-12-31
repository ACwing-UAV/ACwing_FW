/**
 * @file  bridge_load.h
 * @brief Loads the firmware of the BLE bridge (STM32WB5MMG) through the ROM bootloader of ST, on the serial port of the link (ADR 0023).
 *
 * Boot pin high and reset: the bridge starts from its ROM, USART1 at 115200 baud, even parity (AN3155). The flash is
 * compared with the image first, up to the first difference. Then erase, write and read back; the first block, with
 * the vectors, goes last: a program loaded half way never starts.
 *
 * Only the pages of the image are erased. The BLE stack of the radio core, at the top of the flash, is never touched.
 *
 * brl_step every ms in the link task; brl_rx and brl_tx_done in the interrupts of the UART. No HAL, no RTOS: host-tested
 * (Tests/test_bridge_load.c).
 */
#ifndef BRIDGE_LOAD_H
#define BRIDGE_LOAD_H

#include <stdint.h>

#define BRL_CHIP_ID     0x0495u
#define BRL_FLASH_ADDR  0x08000000u
#define BRL_PAGE        4096u
#define BRL_BLOCK       256u
#define BRL_FRAME_MAX   (BRL_BLOCK + 2u)
#define BRL_IMAGE_MAX   (504u * 1024u)      /**< the linker script of the bridge; the radio stack is above */

typedef struct { const uint8_t *data; uint32_t len; uint8_t fw[3]; } brl_image_t;

typedef struct {
    void (*start)(const uint8_t *data, uint16_t n);     /**< sends; brl_tx_done at the end */
    void (*stop)(void);
    void (*reset)(uint8_t low);
    void (*rom)(uint8_t on);                            /**< boot pin high, and the serial port of the ROM bootloader; 0: back */
} brl_port_t;

typedef enum {
    BRL_NONE = 0,       /**< never tried */
    BRL_RUNNING,
    BRL_DONE,
    BRL_SAME,           /**< the firmware was already there, whole: the fault is another */
    BRL_FAILED
} brl_state_t;

void        brl_init(const brl_port_t *port, const brl_image_t *img);
/** 1 = started. The link must be silent and the motors off */
uint8_t     brl_start(uint32_t now_ms);
void        brl_step(uint32_t now_ms);
void        brl_rx(const uint8_t *data, uint32_t n);
void        brl_tx_done(void);
uint8_t     brl_busy(void);
brl_state_t brl_state(void);
uint8_t     brl_percent(void);

#endif /* BRIDGE_LOAD_H */
