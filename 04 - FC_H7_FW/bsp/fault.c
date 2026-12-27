/**
 * @file  fault.c
 * @brief Faults: outputs safe, record, reset (see fault.h).
 */
#include "fault.h"
#include "pins.h"
#if MOTORS_ENABLE
#include "motors.h"
#endif
#include "stm32h7xx.h"

#define MAGIC 0xFA017EC0u
#define REC   ((volatile fault_record_t *)0x38800000u)       /* backup SRAM, not cacheable (mem.c) */
_Static_assert(sizeof(fault_record_t) % 4u == 0u, "whole words: a partial one can be lost at the reset (ECC)");

/* The motors first. With ESCs: whole stop frames before the pins go low, because the ESCs ignore what follows a cut frame
 * (dshot_tim.h) */
static void outputs_safe(void)
{
#if MOTORS_ENABLE
    motors_cut();
#endif
    pins_safe();
}

static void bkpram_on(void)
{
    PWR->CR1 |= PWR_CR1_DBP;
    (void)PWR->CR1;
    RCC->AHB4ENR |= RCC_AHB4ENR_BKPRAMEN;
    (void)RCC->AHB4ENR;
    __DSB();
}

void fault_init(fault_record_t *last)
{
    bkpram_on();
    if (REC->magic != MAGIC) {                               /* first start after a power-on: random content */
        volatile uint32_t *w = (volatile uint32_t *)REC;
        for (uint32_t i = 0; i < sizeof(fault_record_t) / 4u; ++i) w[i] = 0u;
        REC->magic = MAGIC;
    }
    *last = *REC;
    REC->reason = FAULT_NONE;
    REC->armed = 0u;
    __DSB();
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;
    SCB->SHCSR |= SCB_SHCSR_USGFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_MEMFAULTENA_Msk;
}

void fault_note_armed(uint8_t armed)
{
    REC->armed = armed;
    __DSB();
}

/* the exception frame can be anywhere after a stack overflow: read it only inside a RAM */
static int frame_readable(uint32_t sp)
{
    if (sp & 3u) return 0;
    return (sp >= 0x20000000u && sp <= 0x20020000u - 32u) || (sp >= 0x24000000u && sp <= 0x24080000u - 32u);
}

static void store_frame(const uint32_t *f)
{
    REC->r0 = f[0]; REC->r1 = f[1]; REC->r2 = f[2]; REC->r3 = f[3];
    REC->r12 = f[4]; REC->lr = f[5]; REC->pc = f[6]; REC->psr = f[7];
}

static void clear_frame(void)
{
    static const uint32_t z[8];
    store_frame(z);
}

static void record(uint32_t reason, uint32_t sp)
{
    bkpram_on();
    REC->count = (REC->magic == MAGIC) ? REC->count + 1u : 1u;
    REC->magic = MAGIC;
    REC->reason = reason;
    REC->cfsr = SCB->CFSR; REC->hfsr = SCB->HFSR; REC->mmfar = SCB->MMFAR; REC->bfar = SCB->BFAR;
    REC->sp = sp;
    REC->exc = __get_IPSR();
}

static void reset_now(void) __attribute__((noreturn));
static void reset_now(void) { __DSB(); NVIC_SystemReset(); }

void fault_stop(fault_reason_t reason)
{
    __disable_irq();
    outputs_safe();
    record(reason, __get_MSP());
    clear_frame();
    REC->pc = (uint32_t)__builtin_return_address(0);
    reset_now();
}

/* from the vectors: sp = the stack in use at the fault */
__attribute__((used)) void fault_from_exception(uint32_t sp)
{
    __disable_irq();
    outputs_safe();
    static const uint8_t reason_of[7] = { 0, 0, FAULT_NMI, FAULT_HARD, FAULT_MEM, FAULT_BUS, FAULT_USAGE };
    const uint32_t n = __get_IPSR();
    record(n < 7u ? reason_of[n] : FAULT_HARD, sp);
    if (frame_readable(sp)) store_frame((const uint32_t *)sp);
    else clear_frame();
    reset_now();
}

/* the stack in use may be the one that has overflowed: the handler has its own, and nothing returns from here */
__attribute__((used, aligned(8))) uint32_t g_fault_stack[128];

/* every fault vector: the frame is on the main or on the process stack (bit 2 of LR) */
#define VECTOR(name)                                                                    \
    __attribute__((naked)) void name(void)                                              \
    {                                                                                   \
        __asm volatile ("tst lr, #4\n ite eq\n mrseq r0, msp\n mrsne r0, psp\n"          \
                        "ldr r1, =g_fault_stack + 512\n msr msp, r1\n b fault_from_exception\n");    \
    }
VECTOR(NMI_Handler)
VECTOR(HardFault_Handler)
VECTOR(MemManage_Handler)
VECTOR(BusFault_Handler)
VECTOR(UsageFault_Handler)
