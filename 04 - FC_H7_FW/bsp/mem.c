/**
 * @file  mem.c
 * @brief Memory protection and caches (see mem.h).
 */
#include "mem.h"
#include "flash_map.h"
#include "stm32h7xx.h"
#include <string.h>

#define D2_BASE    0x30000000u
#define D2_LEN     (288u * 1024u)
#define NORMAL_NC  1u, 0u, 0u, 0u                            /* TEX 1, not shareable, not cacheable, not bufferable */

_Static_assert(MAP_CFG_BYTES == 256u * 1024u && MAP_CFG_ADDR % MAP_CFG_BYTES == 0u, "an MPU region is aligned to its size");

extern uint32_t _sdma_d2, _edma_d2, _sdma_axi, _edma_axi, _sdma_d3, _edma_d3;

static void region(uint32_t n, uint32_t base, uint32_t size, uint32_t no_exec, uint32_t access,
                   uint32_t tex, uint32_t s, uint32_t c, uint32_t b, uint32_t srd)
{
    MPU->RBAR = ARM_MPU_RBAR(n, base);
    MPU->RASR = ARM_MPU_RASR(no_exec, access, tex, s, c, b, srd, size);
}

static void mpu_on(void)
{
    ARM_MPU_Disable();
    /* external memories (0x60000000..0xDFFFFFFF): none fitted, no speculative read can start there */
    region(0u, 0x00000000u, ARM_MPU_REGION_SIZE_4GB, 1u, ARM_MPU_AP_NONE, 0u, 1u, 0u, 0u, 0x87u);
    /* NULL pointers: ITCM at address 0 is not used */
    region(1u, 0x00000000u, ARM_MPU_REGION_SIZE_64KB, 1u, ARM_MPU_AP_NONE, 0u, 1u, 0u, 0u, 0u);
    region(2u, D2_BASE,     ARM_MPU_REGION_SIZE_512KB, 1u, ARM_MPU_AP_FULL, NORMAL_NC, 0u);
    region(3u, 0x24078000u, ARM_MPU_REGION_SIZE_32KB,  1u, ARM_MPU_AP_FULL, NORMAL_NC, 0u);
    region(4u, 0x38000000u, ARM_MPU_REGION_SIZE_64KB,  1u, ARM_MPU_AP_FULL, NORMAL_NC, 0u);
    region(5u, 0x38800000u, ARM_MPU_REGION_SIZE_4KB,   1u, ARM_MPU_AP_FULL, NORMAL_NC, 0u);
    /* configuration in flash: Device memory, so no speculative read while its bank is erased and nothing in the cache */
    region(6u, MAP_CFG_ADDR, ARM_MPU_REGION_SIZE_256KB, 1u, ARM_MPU_AP_FULL, 0u, 1u, 0u, 1u, 0u);
    ARM_MPU_Enable(MPU_CTRL_PRIVDEFENA_Msk);
}

static void clear(uint32_t *a, uint32_t *b) { while (a < b) *a++ = 0u; }

void mem_init(void)
{
    RCC->AHB2ENR |= RCC_AHB2ENR_D2SRAM1EN | RCC_AHB2ENR_D2SRAM2EN | RCC_AHB2ENR_D2SRAM3EN;
    (void)RCC->AHB2ENR;
    __DSB();
    mpu_on();
    SCB_EnableICache();
    SCB_EnableDCache();
    clear(&_sdma_d2, &_edma_d2);
    clear(&_sdma_axi, &_edma_axi);
    clear(&_sdma_d3, &_edma_d3);
}

uint8_t mem_dma_ok(const void *p, uint32_t len)
{
    const uint32_t a = (uint32_t)p;
    return (uint8_t)(a >= D2_BASE && len <= D2_LEN && a - D2_BASE <= D2_LEN - len);
}

uint8_t mem_dma_selftest(void)
{
    static MEM_DMA_D2 uint32_t src[16], dst[16];
    if (!mem_dma_ok(src, sizeof src) || !mem_dma_ok(dst, sizeof dst)) return 0u;
    for (uint32_t i = 0; i < 16u; ++i) { src[i] = 0xA5000000u + i * 0x01010101u; dst[i] = 0u; }
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    (void)RCC->AHB1ENR;
    DMA1_Stream0->CR = 0u;
    DMA1->LIFCR = 0x3Du;                                     /* flags of stream 0 */
    DMA1_Stream0->PAR = (uint32_t)src;
    DMA1_Stream0->M0AR = (uint32_t)dst;
    DMA1_Stream0->NDTR = 16u;
    DMA1_Stream0->FCR = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH;     /* memory to memory needs the FIFO */
    __DSB();
    DMA1_Stream0->CR = DMA_SxCR_DIR_1 | DMA_SxCR_PINC | DMA_SxCR_MINC | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_EN;
    for (uint32_t i = 0; i < 100000u && !(DMA1->LISR & (DMA_LISR_TCIF0 | DMA_LISR_TEIF0)); ++i) { }
    __DSB();
    return (uint8_t)((DMA1->LISR & DMA_LISR_TCIF0) != 0u && memcmp(src, dst, sizeof src) == 0);
}
