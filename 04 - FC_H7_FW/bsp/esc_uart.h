/**
 * @file  esc_uart.h
 * @brief Telemetry wires of the two ESCs: two serial ports that only receive, 115200 baud, 8N1.
 *
 * | Wire | Pin | Port | DMA |
 * |---|---|---|---|
 * | TLM_A, motors 1-4 | PB12 | UART5 | DMA1 stream 5 |
 * | TLM_B, motors 5-8 | PB15 | USART1 | DMA1 stream 6 |
 *
 * No interrupt: the DMA fills a ring, and the task that sends the DShot frames reads it at every turn. The ESCs pull the
 * wire low and let it go: the pull-up of the pin makes the high level.
 */
#ifndef ESC_UART_H
#define ESC_UART_H

#include <stdint.h>

/** 0 = both ports receive; -1: the clocks are not the expected ones, or the rings are in a memory the DMA cannot reach */
int      esc_uart_init(void);
/** Bytes received on the wire of ESC 0 (A) or 1 (B) since the last call, up to cap. Never waits. */
uint32_t esc_uart_read(uint8_t esc, uint8_t *b, uint32_t cap);
/** noise and wrong stop bits, both wires; restarts of the DMA */
extern volatile uint32_t g_esc_uart_errors;

#endif /* ESC_UART_H */
