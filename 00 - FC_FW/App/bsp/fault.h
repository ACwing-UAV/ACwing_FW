/**
 * @file  fault.h
 * @brief What happens when the firmware cannot go on: motor pins low, a record in RAM, reset.
 *
 * The PWM is made by the timer, which goes on when the code stops: without this the motors keep their last duty until
 * the watchdog resets (0.5 s). HardFault and the faults that become one, NMI, a failed assert, Error_Handler, a stack
 * overflow and a missing task all end here. The record survives the reset (not a long power cut): restart.h.
 */
#ifndef FAULT_H
#define FAULT_H

#include <stdint.h>
#include "restart.h"

/** First thing of app_start(): reads the record and the flags of the reset, and clears both. */
void     fault_boot(void);
/** arg of EVENT 52, 0 = the previous run ended well */
uint32_t fault_restart_arg(void);
/** armed or not, for a reset that leaves no other trace */
void     fault_note_armed(uint8_t armed);
void     fault_stop(rst_reason_t reason) __attribute__((noreturn));
/** from the fault vectors */
void     fault_exception(void) __attribute__((noreturn));
/** bench (Live Expressions, props off): g_dbg_fault = 1 makes a real fault in the calling task */
extern volatile uint8_t g_dbg_fault;
void     fault_bench(void);
/** configASSERT (FreeRTOSConfig.h) */
void     fault_assert(void) __attribute__((noreturn));

#endif /* FAULT_H */
