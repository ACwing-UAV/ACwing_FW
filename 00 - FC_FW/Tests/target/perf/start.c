/* Start-up of the performance image on the emulated Cortex-M4F / M7 (QEMU mps2-an386, mps2-an500): vectors, FPU, newlib. */
#include <stdint.h>
extern uint32_t _stack_top;
extern void _start(void);

static void stop(void)                           /* a fault: semihosting exit with an error, or QEMU would hang */
{
    register uint32_t op __asm("r0") = 0x18u, why __asm("r1") = 0x20023u;
    __asm volatile("bkpt 0xAB" : : "r"(op), "r"(why));
    for (;;) { }
}
__attribute__((naked)) static void reset(void)
{
    __asm volatile("ldr r0, =0xE000ED88\n ldr r1, [r0]\n orr r1, r1, #0xF00000\n str r1, [r0]\n dsb\n isb\n"
                   "ldr r0, =_start\n bx r0\n");
}
/* --profile: SysTick interrupts the flight, and the address it interrupts is counted (16 bytes a bin) */
#define BINS 0x10000u
uint16_t g_perf_bin[BINS];
__attribute__((used)) static void sample(const uint32_t *frame) { if ((frame[6] >> 4) < BINS) g_perf_bin[frame[6] >> 4]++; }
__attribute__((naked)) static void tick(void) { __asm volatile("mov r0, sp\n b sample\n"); }

__attribute__((section(".vectors"), used)) static const void *const s_vectors[16] = {
    &_stack_top, reset, stop, stop, stop, stop, stop, 0, 0, 0, 0, stop, stop, 0, stop, tick };
