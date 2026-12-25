/**
 * @file  fault.c
 * @brief Faults: motors, record, reset (see fault.h).
 */
#include "fault.h"
#include "motors.h"
#include "main.h"

static rst_record_t s_rec __attribute__((section(".noinit")));
static uint32_t     s_arg;

void fault_boot(void)
{
    const uint8_t wdg = (uint8_t)((RCC->CSR & RCC_CSR_IWDGRSTF) != 0u);
    const rst_reason_t why = rst_reason(&s_rec, wdg);
    s_arg = rst_event_arg(why, why <= RST_MEMORY ? s_rec.pc : 0u);
    RCC->CSR |= RCC_CSR_RMVF;
    rst_clear(&s_rec);
}

uint32_t fault_restart_arg(void) { return s_arg; }

volatile uint8_t g_dbg_fault;
void fault_bench(void) { if (g_dbg_fault) __ASM volatile ("udf #0"); }

void fault_note_armed(uint8_t armed)
{
    s_rec.armed = armed;
    rst_seal(&s_rec);
}

static void stop(rst_reason_t reason, uint32_t pc, uint32_t lr) __attribute__((noreturn));
static void stop(rst_reason_t reason, uint32_t pc, uint32_t lr)
{
    __disable_irq();
    motors_cut();                                            /* the motors first */
    s_rec.reason = reason; s_rec.pc = pc; s_rec.lr = lr; s_rec.cfsr = SCB->CFSR;
    rst_seal(&s_rec);
    __DSB();
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) __BKPT(0);   /* a debugger sees the place */
    NVIC_SystemReset();
    for (;;) { }
}

void fault_stop(rst_reason_t reason) { stop(reason, (uint32_t)__builtin_return_address(0), 0u); }
void fault_assert(void)              { stop(RST_ASSERT, (uint32_t)__builtin_return_address(0), 0u); }

/* The address is taken only from a task: RETTOBASE = no interrupt was running, so the frame is on the process stack.
 * Not from LR: the compiler joins the equal vectors and LR is lost. After a stack overflow the pointer can be
 * anywhere: read only inside the RAM. */
void fault_exception(void)
{
    motors_cut();
    const uint32_t sp = __get_PSP();
    const int task = (SCB->ICSR & SCB_ICSR_RETTOBASE_Msk) != 0u;
    if (!task || (sp & 3u) || sp < SRAM1_BASE || sp > SRAM1_BASE + SRAM1_SIZE - 32u) stop(RST_FAULT, 0u, 0u);
    const uint32_t *f = (const uint32_t *)sp;
    stop(RST_FAULT, f[6], f[5]);
}
