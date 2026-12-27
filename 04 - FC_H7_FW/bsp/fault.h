/**
 * @file  fault.h
 * @brief What happens when the firmware cannot go on: outputs safe, a record in the backup SRAM, reset.
 *
 * HardFault, MemManage, BusFault, UsageFault, NMI, a failed assert, a stack overflow and a full heap all end here. The
 * record survives the reset (not a power cut) and is read at the next start. An interrupt without a handler stays in the
 * loop of ST's start-up file: the watchdog resets, without a record.
 */
#ifndef FAULT_H
#define FAULT_H

#include <stdint.h>

typedef enum {
    FAULT_NONE = 0, FAULT_HARD, FAULT_MEM, FAULT_BUS, FAULT_USAGE, FAULT_NMI,
    FAULT_ASSERT, FAULT_STACK, FAULT_HEAP,
    FAULT_ARMED,                             /**< armed, or a motor pin in use, in a firmware that must not */
} fault_reason_t;

typedef struct {
    uint32_t magic;
    uint32_t reason;                         /**< fault_reason_t                                       */
    uint32_t count;                          /**< faults since power-on                                */
    uint32_t r0, r1, r2, r3, r12, lr, pc, psr;   /**< 0 if the stack was not readable; assert: pc = caller */
    uint32_t cfsr, hfsr, mmfar, bfar;
    uint32_t sp, exc;                        /**< stack pointer; number of the exception               */
    uint32_t armed;                          /**< still armed at the reset                             */
} fault_record_t;

/** Backup SRAM on, the record of the previous run moved to *last (reason 0 = none), detailed faults on */
void fault_init(fault_record_t *last);
/** Armed or not, for a reset that leaves no other trace: supply dip, reset button. After fault_init() */
void fault_note_armed(uint8_t armed);
/** Same path for errors found by the software. Does not return. */
void fault_stop(fault_reason_t reason) __attribute__((noreturn));

#endif /* FAULT_H */
