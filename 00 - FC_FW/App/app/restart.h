/**
 * @file  restart.h
 * @brief How the previous run ended, from what survives a reset: the flags of the reset and a record in RAM.
 *
 * Pure logic, host-testable. The record is written by bsp/fault.c.
 */
#ifndef RESTART_H
#define RESTART_H

#include <stdint.h>

typedef enum {
    RST_WELL = 0,             /**< power-on, button, update                                        */
    RST_FAULT = 1,            /**< HardFault, NMI and the faults that become one                   */
    RST_ASSERT = 2,           /**< failed check: configASSERT, Error_Handler                       */
    RST_STACK = 3,            /**< stack overflow of a task                                        */
    RST_MEMORY = 4,           /**< a task could not be created                                     */
    RST_WATCHDOG = 5,         /**< a task stopped                                                  */
    RST_ARMED = 6,            /**< armed until the reset, without any of these: supply dip, button */
} rst_reason_t;

typedef struct {
    uint32_t magic, reason, pc, lr, cfsr, armed;
    uint32_t check;           /**< rst_seal(): RAM is random after a power-on                      */
} rst_record_t;

void         rst_clear(rst_record_t *r);
void         rst_seal(rst_record_t *r);
uint8_t      rst_valid(const rst_record_t *r);
/** watchdog: the reset came from it */
rst_reason_t rst_reason(const rst_record_t *r, uint8_t watchdog);
/** arg of EVENT 52: reason << 24 | address of the fault from the start of the flash (0 = not known) */
uint32_t     rst_event_arg(rst_reason_t reason, uint32_t pc);

#endif /* RESTART_H */
