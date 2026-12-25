/**
 * @file  console.h
 * @brief Text output on the serial port of the ST-LINK (NUCLEO only). On the flight board it does nothing.
 */
#ifndef CONSOLE_H
#define CONSOLE_H

#include <stdint.h>

void console_init(void);
void console_str(const char *s);                      /**< waits for the port: only for low-priority tasks */
void console_kv(const char *name, uint32_t v);        /**< " name=123"  */
void console_kd(const char *name, float v);           /**< " name=-12.3", one decimal; at most +-2e8 */
void console_kx(const char *name, uint32_t v);        /**< " name=0x..." */

#endif /* CONSOLE_H */
