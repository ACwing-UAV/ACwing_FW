/**
 * @file  rc_uart.h
 * @brief Receiver UART: reception into a lock-free ring. Built by the STM32H743 (04 - FC_H7_FW/bsp/rc_uart.c); the
 *        NUCLEO-WB55 has no receiver.
 *
 * The DMA is the only producer, the RcTask the only consumer. Not run on hardware yet.
 */
#ifndef RC_UART_H
#define RC_UART_H

#include <stdint.h>
#include "rc_input.h"

/** (re)opens the port with the serial settings of a protocol; baud 0 closes it. 0 = ok */
int      rc_uart_open(const rc_uart_cfg_t *cfg);
/** received bytes since the last call (at most cap) */
uint32_t rc_uart_read(uint8_t *dst, uint32_t cap);
/** framing / noise / overrun errors since power-on (diagnostics) */
uint32_t rc_uart_errors(void);

#endif /* RC_UART_H */
