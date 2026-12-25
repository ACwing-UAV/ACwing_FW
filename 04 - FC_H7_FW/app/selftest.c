/**
 * @file  selftest.c
 * @brief Shared code on this CPU (see selftest.h).
 */
#include "selftest.h"
#include "iwdg.h"
#include "mem.h"
#include "telemetry.h"
#include "iekf.h"
#include "stm32h7xx.h"
#include <math.h>

#define STEPS 480u          /* 2 s at 240 Hz */

static uint8_t crc_ok(void)
{
    static const uint8_t v[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    return (uint8_t)(tlm_crc16(v, sizeof v) == 0x29B1u);      /* published check value of CRC-16/CCITT-FALSE */
}

static void cycles_on(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

/* started 10 deg off in roll, at rest: gravity must bring it back below 2 deg */
static uint8_t iekf_ok(uint32_t *cycles)
{
    static iekf_t f;
    iekf_config_t c;
    const float s = 0.17364818f, k = 0.98480775f;
    const iekf_seed_t seed = { .R0 = { 1, 0, 0, 0, k, -s, 0, s, k }, .g_ref = { 0, 0, 1 }, .m_ref = { 1, 0, 0 },
                               .nom_acc = 9.81f, .nom_mag = 1.0f };
    const float acc[3] = { 0.0f, 0.0f, 9.81f }, dth[3] = { 0.0f, 0.0f, 0.0f };
    iekf_default_config(&c);
    iekf_init(&f, &c, &seed);
    uint32_t worst = 0u;
    for (uint32_t i = 0; i < STEPS; ++i) {
        const uint32_t t0 = DWT->CYCCNT;
        iekf_propagate_dtheta(&f, dth, 1.0f / 240.0f);
        (void)iekf_update_acc(&f, acc);
        const uint32_t dt = DWT->CYCCNT - t0;
        if (dt > worst) worst = dt;
        iwdg_feed();                                          /* a loop with a fixed end; long on the 64 MHz clock */
    }
    *cycles = worst;
    return (uint8_t)(f.R[8] > 0.99939f);                      /* cos 2 deg; NaN fails */
}

void selftest_run(selftest_t *r)
{
    cycles_on();
    r->passed = 0u;
    if (crc_ok())                  r->passed |= SELFTEST_CRC;
    if (iekf_ok(&r->iekf_cycles))  r->passed |= SELFTEST_IEKF;
    if (mem_dma_selftest())        r->passed |= SELFTEST_DMA;
}
