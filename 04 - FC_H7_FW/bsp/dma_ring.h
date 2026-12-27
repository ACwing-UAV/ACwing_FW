/**
 * @file  dma_ring.h
 * @brief Reception of a serial port into a ring, by a stream of DMA1 and without interrupts. For the ports that a task reads
 *        at every turn: the ESCs (esc_uart.h) and the radio receiver (rc_uart.c).
 */
#ifndef DMA_RING_H
#define DMA_RING_H

#include <stdint.h>
#include "stm32h7xx.h"

typedef struct {
    DMA_Stream_TypeDef     *s;                  /**< stream 4 to 7 of DMA1. DMAMUX1 channel = number of the stream */
    DMAMUX_Channel_TypeDef *mux;
    uint32_t req, flags;                        /**< DMAMUX1 request; all the flags of the stream in HIFCR */
    volatile uint32_t *from;                    /**< RDR of the port */
    uint8_t *ring;                              /**< in a MEM_DMA memory */
    uint32_t size;
} dma_ring_t;

#define DMA1_S5_FLAGS 0x00000F40u
#define DMA1_S6_FLAGS 0x003D0000u
#define DMA1_S7_FLAGS 0x0F400000u

/** Empty ring, reception on. The clock of DMA1 must be on. *pos = where the reader is */
void     dring_start(const dma_ring_t *r, uint32_t *pos);
void     dring_stop(const dma_ring_t *r);
/** 1 = the stream works; 0: a transfer error has switched it off */
uint8_t  dring_running(const dma_ring_t *r);
/** Bytes since the last call, up to cap. Never waits. */
uint32_t dring_read(const dma_ring_t *r, uint32_t *pos, uint8_t *b, uint32_t cap);

#endif /* DMA_RING_H */
