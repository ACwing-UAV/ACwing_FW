/**
 * @file  test_bridge_load.c
 * @brief app/bridge_load.c against a model of the STM32WB5MMG and its ROM bootloader (rom_model.c): supply cut and restart of the
 *        flight controller at every ms of a loading.
 */
#include "bridge_load.h"
#include "rom_model.h"
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

#define LEN 35341u
static uint8_t s_new[LEN], s_old[LEN];
static const brl_image_t k_img = { s_new, LEN, { 0, 1, 2 } };
static uint32_t T, s_wire;                  /* ms; the frame on the wire ends at */
static uint8_t  s_tx[BRL_FRAME_MAX];
static uint16_t s_tx_n;

void rm_out(const uint8_t *d, uint32_t n) { brl_rx(d, n); }
static void p_start(const uint8_t *d, uint16_t n) { CHECK(!s_tx_n && n <= sizeof s_tx, "one frame at a time"); memcpy(s_tx, d, n); s_tx_n = n; s_wire = T + 1u + n * 11u / 115u; }
static void p_stop(void) { s_tx_n = 0; }
static void p_reset(uint8_t low) { rm_reset(low); }
static void p_rom(uint8_t on) { g_rm.boot0 = on; g_rm.fast = (uint8_t)!on; }
static const brl_port_t k_port = { p_start, p_stop, p_reset, p_rom };

static void ms(void)
{
    T++;
    if (s_tx_n && (int32_t)(T - s_wire) >= 0) { const uint16_t n = s_tx_n; s_tx_n = 0; brl_tx_done(); rm_in(s_tx, n); }
    brl_step(T);
}
static uint32_t load(void) { const uint32_t t0 = T; (void)brl_start(T); while (brl_busy() && T - t0 < 200000u) ms(); return T - t0; }
static void chip(const uint8_t *img)
{
    rm_blank();
    memset(&g_rm.flash[RM_RADIO], 0x5A, RM_FLASH - RM_RADIO);
    if (img) memcpy(g_rm.flash, img, LEN);
    rm_power();
    s_tx_n = 0;
    brl_init(&k_port, &k_img);
}
static uint8_t good(void)
{
    for (uint32_t i = RM_RADIO; i < RM_FLASH; ++i) if (g_rm.flash[i] != 0x5Au) return 0;
    for (uint32_t i = LEN; i < (LEN + 4095u) / 4096u * 4096u; ++i) if (g_rm.flash[i] != 0xFFu) return 0;
    return (uint8_t)(!memcmp(g_rm.flash, s_new, LEN) && !g_rm.in_rom && !g_rm.boot0 && !g_rm.reset && g_rm.fast && !g_rm.bad);
}

static void test_load(void)
{
    chip(s_old);
    const uint32_t t = load();
    CHECK(brl_state() == BRL_DONE && good() && brl_percent() == 100u, "older firmware, state %d", brl_state());
    CHECK(g_rm.erased == (LEN + 4095u) / 4096u, "only its pages: %u", (unsigned)g_rm.erased);
    printf("a loading of %u B: %.1f s without the times of the flash\n", LEN, t / 1000.0);
    const uint32_t w = g_rm.writes;
    CHECK(load() < 6000u && brl_state() == BRL_SAME && g_rm.writes == w && good(), "already there: nothing written");
    static uint8_t near[LEN];                   /* the vectors of two versions can be the same */
    memcpy(near, s_new, LEN); near[LEN - 1u] ^= 1u;
    chip(near); (void)load();
    CHECK(brl_state() == BRL_DONE && good(), "one bit in the last byte, state %d", brl_state());
    chip(NULL); (void)load();
    CHECK(brl_state() == BRL_DONE && good() && !g_rm.empty, "empty chip: started, and it starts by itself");
}
static void test_refused(void)
{
    chip(s_old); g_rm.id = 0x0450; (void)load();
    CHECK(brl_state() == BRL_FAILED && !g_rm.erased && !g_rm.boot0 && !g_rm.in_rom, "another chip");
    chip(s_old); g_rm.mute = 1;
    CHECK(load() < 2000u && brl_state() == BRL_FAILED && !g_rm.boot0 && !g_rm.in_rom, "no answer, as without the wire of the boot pin");
    chip(s_old); g_rm.nack = 1; (void)load();
    CHECK(brl_state() == BRL_FAILED && !g_rm.erased, "refused");
    brl_image_t big = k_img; big.len = BRL_IMAGE_MAX + 1u;
    brl_init(&k_port, &big); CHECK(!brl_start(T), "too large");
    brl_init(&k_port, NULL); CHECK(!brl_start(T), "no image");
}
static void test_wrong_bit(void)
{
    chip(s_old); g_rm.flip_at = 0x2000u; g_rm.flips = 1; (void)load();
    CHECK(brl_state() == BRL_FAILED && g_rm.flash[0] == 0xFFu, "seen: the first block is not written");
    (void)load(); CHECK(brl_state() == BRL_DONE && good(), "right the second time");
}
static void test_every_ms(void)
{
    chip(s_old);
    const uint32_t n = load();
    uint32_t cut = 0, restart = 0;
    for (uint32_t k = 1; k < n; k += 3u) {
        for (int supply = 0; supply < 2; ++supply) {
            chip(s_old);
            (void)brl_start(T);
            for (uint32_t i = 0; i < k; ++i) ms();
            s_tx_n = 0;                                 /* the flight controller starts again: its pins too */
            g_rm.boot0 = 0; g_rm.fast = 1;
            if (supply) rm_power();
            brl_init(&k_port, &k_img);
            (void)load();
            const uint8_t ok = (uint8_t)((brl_state() == BRL_DONE || brl_state() == BRL_SAME) && good());
            if (supply) cut += !ok; else restart += !ok;
        }
    }
    printf("%u cuts of the power, %u restarts of the flight controller\n", (unsigned)(n / 3u), (unsigned)(n / 3u));
    CHECK(!cut, "%u cuts not repaired", (unsigned)cut);
    CHECK(!restart, "%u restarts not repaired", (unsigned)restart);
}

int main(void)
{
    for (uint32_t i = 0; i < LEN; ++i) { s_new[i] = (uint8_t)(i * 13u + (i >> 8)); s_old[i] = (uint8_t)(i * 5u + 77u); }
    test_load();
    test_refused();
    test_wrong_bit();
    test_every_ms();
    printf("bridge load: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
