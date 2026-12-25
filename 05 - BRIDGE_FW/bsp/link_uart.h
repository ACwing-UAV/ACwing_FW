/**
 * @file  link_uart.h
 * @brief USART1 to the flight MCU: 2 Mbaud, 8N1, CTS and RTS, DMA in both directions (ADR 0016).
 *
 *   PA9   USART1_TX    net BLE_RX    -> PD9  USART3_RX of the STM32H743
 *   PA10  USART1_RX    net BLE_TX    <- PD8  USART3_TX
 *   PA11  USART1_CTS   net BLE_RTS   <- PD12 USART3_RTS
 *   PA12  USART1_RTS   net BLE_CTS   -> PD11 USART3_CTS
 * (hardware repository, generator/design.py, sheet BLE_USB_SD_LED: U13)
 */
#ifndef LINK_UART_H
#define LINK_UART_H

#include <stdint.h>

#define LINK_BAUD 2000000u

/** From a thread, once the callbacks may run */
void link_uart_init(void);
void link_uart_start(const uint8_t *data, uint16_t n);
void link_uart_stop(void);              /**< cuts the frame in progress: no byte of it leaves any more */

/* given by the application, both in the same interrupt priority: never one inside the other */
void link_uart_on_rx(const uint8_t *data, uint32_t n);
void link_uart_on_tx_done(void);

extern volatile uint32_t g_uart_errors; /**< overrun, framing, noise */

#endif /* LINK_UART_H */
