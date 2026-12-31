/**
 * @file  mem.h
 * @brief Memory protection, caches, and the memories that a DMA can use.
 *
 * | Memory | Reached by | Cache | Use |
 * |---|---|---|---|
 * | DTCM 128 KB | CPU only (not DMA1, DMA2) | – | stacks, heap, all normal variables |
 * | AXI SRAM 480 KB | every DMA but BDMA | yes | MEM_LARGE, not cleared: large data of the CPU alone (raw_log.c) |
 * | AXI SRAM, last 32 KB | the same, SDMMC1 too | **no** | MEM_DMA_AXI (free) |
 * | D2 SRAM 288 KB | DMA1, DMA2 | **no** | MEM_DMA_D2 (serial ports, SPI, I2C1, I2C2, timers) |
 * | SRAM4 64 KB | BDMA | **no** | MEM_DMA_D3 (I2C4, ADC3) |
 * | backup SRAM 4 KB | CPU | **no** | fault record |
 *
 * A DMA buffer must be declared with one of the MEM_DMA macros. mem_dma_ok() is for the check at the start of a driver:
 * a buffer in DTCM gives no error at build time, only a DMA that never works.
 */
#ifndef MEM_H
#define MEM_H

#include <stdint.h>

#define MEM_DMA_D2   __attribute__((section(".dma_d2"),  aligned(32)))
#define MEM_LARGE    __attribute__((section(".large"),   aligned(32)))
#define MEM_DMA_AXI  __attribute__((section(".dma_axi"), aligned(32)))
#define MEM_DMA_D3   __attribute__((section(".dma_d3"),  aligned(32)))

/** MPU, instruction and data cache on; clocks of the D2 memories; DMA sections cleared */
void mem_init(void);
/** 1 if DMA1/DMA2 can use this buffer without any cache maintenance */
uint8_t mem_dma_ok(const void *p, uint32_t len);
/** DMA1 copies a buffer; 1 if the CPU sees the result. Proves the MPU set-up of the D2 memory with the caches on. */
uint8_t mem_dma_selftest(void);

#endif /* MEM_H */
