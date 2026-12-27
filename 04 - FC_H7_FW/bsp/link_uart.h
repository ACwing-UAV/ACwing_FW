/**
 * @file  link_uart.h
 * @brief Serial port to the BLE bridge: 2 Mbaud, 8N1, CTS and RTS, DMA in both directions (ADR 0016).
 *
 * USART3 on the flight board, USART2 on the NUCLEO (BOARD_LINK_USART); pins BLE_* of board_pins.h.
 */
#ifndef LINK_UART_H
#define LINK_UART_H

#include <stdint.h>

#define LINK_BAUD 2000000u
#define LINK_ROM_BAUD 115200u

/** From a thread, once the callbacks may run */
void link_uart_init(void);
void link_uart_start(const uint8_t *data, uint16_t n);  /**< copies the frame into the DMA memory, up to LINK_TX_MAX */
void link_uart_stop(void);              /**< cuts the frame in progress: no byte of it leaves any more */
void link_uart_bridge_reset(uint8_t low);   /**< WB_NRST */
/** 1: boot pin of the bridge high, and the port as ST's ROM bootloader wants it (even parity, no CTS and RTS). 0: as before.
 *  Nothing may be in transmission */
void link_uart_rom(uint8_t on);

/* given by the application, all in the same interrupt priority: never one inside the other */
void link_uart_on_rx(const uint8_t *data, uint32_t n);
void link_uart_on_tx_done(void);

#define LINK_TX_MAX 260u
extern volatile uint32_t g_uart_errors; /**< overrun, framing, noise */

#endif /* LINK_UART_H */
