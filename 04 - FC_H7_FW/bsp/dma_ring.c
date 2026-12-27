/**
 * @file  dma_ring.c
 * @brief Reception into a ring (see dma_ring.h). Registers of RM0433, chapters 15 (DMA) and 17 (DMAMUX).
 */
#include "dma_ring.h"

/* TRBUFF: without it a DMA stream can stop for ever with a USART (errata ES0392) */
#define DMA_RX (DMA_SxCR_MINC | DMA_SxCR_CIRC | DMA_SxCR_TRBUFF)

void dring_stop(const dma_ring_t *r)
{
    r->s->CR &= ~DMA_SxCR_EN;
    for (uint32_t i = 0; i < 10000u && (r->s->CR & DMA_SxCR_EN); ++i) { }
    DMA1->HIFCR = r->flags;
}

void dring_start(const dma_ring_t *r, uint32_t *pos)
{
    dring_stop(r);
    r->mux->CCR = r->req;
    r->s->FCR = 0u;                             /* direct mode, bytes */
    r->s->PAR = (uint32_t)r->from;
    r->s->M0AR = (uint32_t)r->ring;
    r->s->NDTR = r->size;
    *pos = 0u;
    r->s->CR = DMA_RX;
    r->s->CR |= DMA_SxCR_EN;
}

uint8_t dring_running(const dma_ring_t *r) { return (uint8_t)((r->s->CR & DMA_SxCR_EN) != 0u); }

uint32_t dring_read(const dma_ring_t *r, uint32_t *pos, uint8_t *b, uint32_t cap)
{
    const uint32_t end = (r->size - r->s->NDTR) % r->size;
    uint32_t n = 0u;
    while (n < cap && *pos != end) {
        b[n++] = r->ring[*pos];
        *pos = (*pos + 1u) % r->size;
    }
    return n;
}
