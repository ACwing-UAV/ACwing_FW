/**
 * @file  test_flow_load.c
 * @brief drivers/flow_bridge/flow_load.c under app/ext_sens.c, against a model of the STM32C011: its flash, the flag "flash empty"
 *        and the ROM bootloader (AN4221). Power cut and flight-controller reset at every transaction of a loading.
 */
#include "ext_sens.h"
#include "proto_v2.h"
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ images */
#define LEN 3917u                                   /* not a multiple of anything */
static uint8_t s_new[LEN], s_old[LEN], s_first[LEN];
static const flow_image_t k_img = { s_new, LEN };

static void make_image(uint8_t *d, uint8_t major, uint8_t minor, uint8_t seed)
{
    for (uint32_t i = 0; i < LEN; ++i) d[i] = (uint8_t)(i * 7u + (i >> 8) + seed);
    const uint8_t id[8] = { 'A', 'C', 'W', 'F', major, minor, 0, 0 };
    memcpy(d + FLOW_IMAGE_ID, id, sizeof id);
}

/* ------------------------------------------------------------ the chip */
static struct {
    uint8_t  flash[16384], in_rom, empty, cmd, stage, ans[132], here;
    uint32_t n_ans, addr, busy, writes, erases, bad;
    uint16_t id;
    /* faults */
    uint8_t  no_flag, flip, stuck, mute;
} c;
static uint32_t s_calls, s_cut_at, s_reset_at;      /* bus transactions; 0 = never */
static uint8_t  s_armed, s_cut, s_reset;

static uint8_t blank(void) { for (int i = 0; i < 8; ++i) if (c.flash[i] != 0xFFu) return 0; return 1; }
static void start(void) { c.in_rom = c.empty; c.cmd = c.stage = 0; c.n_ans = c.busy = 0; }
static void power_on(void) { c.empty = blank(); start(); }

static void answer(uint8_t a) { c.ans[0] = a; c.n_ans = 1u; }
static void nack(void) { c.cmd = c.stage = 0; answer(0x1F); }
static uint8_t sum(const uint8_t *b, uint32_t n) { uint8_t x = 0; while (n--) x ^= *b++; return x; }

static void rom_command(const uint8_t *b, uint32_t n)
{
    if (n != 2u || (b[0] ^ b[1]) != 0xFFu || !strchr("\x02\x45\x32\x11\x21", b[0]) || !b[0]) { nack(); return; }
    answer(0x79);
    if (b[0] == 0x02u) {
        const uint8_t id[4] = { 1, (uint8_t)(c.id >> 8), (uint8_t)c.id, 0x79 };
        memcpy(c.ans + 1, id, 4);
        c.n_ans = 5u;
        return;
    }
    c.cmd = b[0];
    c.stage = 1u;
}
static void rom_address(const uint8_t *b, uint32_t n)
{
    c.addr = ((uint32_t)b[0] << 24 | (uint32_t)b[1] << 16 | (uint32_t)b[2] << 8 | b[3]) - 0x08000000u;
    if (n != 5u || sum(b, 5) || c.addr >= sizeof c.flash) { nack(); return; }
    answer(0x79);
    c.stage = 2u;
}
static void rom_go(void) { c.in_rom = 0; if (c.empty && !c.no_flag) { c.empty = 0; start(); } }   /* rom_boot_leave() */
static void rom_write(const uint8_t *b, uint32_t n)
{
    const uint32_t len = b[0] + 1u;
    if (n != len + 2u || sum(b, n)) { nack(); return; }
    if ((c.addr | len) % 8u) c.bad++;
    for (uint32_t i = 0; i < len; ++i) { if (c.flash[c.addr + i] != 0xFFu) c.bad++; c.flash[c.addr + i] = b[1 + i]; }
    if (c.flip && c.addr == 0x400u) { c.flash[c.addr + 5u] ^= 1u; c.flip--; }
    c.writes++;
    answer(0x79);
    c.busy = 2u;
    c.cmd = c.stage = 0;
}
static void rom_erase_pages(const uint8_t *b, uint32_t n)
{
    if (n != 17u || sum(b, n)) { nack(); return; }
    for (uint32_t p = 0; p < 8u; ++p) memset(&c.flash[2048u * (b[2 * p] << 8 | b[2 * p + 1])], 0xFF, 2048);
    c.erases++;
    answer(0x79);
    c.busy = 30u;
    c.cmd = c.stage = 0;
}
static void rom_frame(const uint8_t *b, uint32_t n)
{
    if (!c.stage) { rom_command(b, n); return; }
    if (c.cmd == 0x45u && c.stage == 1u) { if (n != 3u || sum(b, 3) || b[1] != 7u) nack(); else { answer(0x79); c.stage = 2u; } return; }
    if (c.cmd == 0x45u) { rom_erase_pages(b, n); return; }
    if (c.stage == 1u) { rom_address(b, n); if (c.stage == 2u && c.cmd == 0x21u) c.stage = 9u; return; }
    if (c.cmd == 0x32u) { rom_write(b, n); return; }
    if (n != 2u || (b[0] ^ b[1]) != 0xFFu) { nack(); return; }
    c.ans[0] = 0x79;
    memcpy(c.ans + 1, &c.flash[c.addr], b[0] + 1u);
    c.n_ans = b[0] + 2u;
    c.cmd = c.stage = 0;
}

/* ------------------------------------------------------------ the bus */
static uint8_t cut(void)
{
    s_calls++;
    if (s_cut_at && s_calls == s_cut_at) { s_cut = 1; return 1; }
    if (s_reset_at && s_calls == s_reset_at) s_reset = 1;
    return 0;
}
static int32_t rom_send(void *h, uint8_t first, const uint8_t *d, uint16_t n)
{
    uint8_t b[160] = { first };
    (void)h;
    if (cut() || !c.here || !c.in_rom || c.mute) return -1;
    memcpy(b + 1, d, n);
    c.n_ans = 0;
    rom_frame(b, n + 1u);
    return 0;
}
static int32_t rom_recv(void *h, uint8_t *d, uint16_t n)
{
    (void)h;
    if (cut() || !c.here || !c.in_rom || c.mute) return -1;
    if (c.stuck || c.busy) { if (c.busy) c.busy--; memset(d, 0x76, n); return 0; }
    if (c.n_ans < n) return -1;
    memcpy(d, c.ans, n);
    memmove(c.ans, c.ans + n, c.n_ans - n);
    c.n_ans -= n;
    if (c.stage == 9u) rom_go();
    return 0;
}
static int32_t app_rd(void *h, uint8_t reg, uint8_t *d, uint16_t n)
{
    uint8_t r[0x40] = { [0] = 0xF1, [1] = 0x10, [2] = 0x03, [8] = 90 };
    (void)h;
    if (!c.here || c.in_rom) return -1;
    memcpy(r + FLOW_REG_FW, c.flash + FLOW_IMAGE_ID + 4u, 3);
    if (r[FLOW_REG_FW] == 1u && !r[FLOW_REG_FW + 1u]) r[FLOW_REG_FW] = 0;       /* the 1.0 has no such register */
    memcpy(d, r + reg, n);
    return 0;
}
static int32_t app_wr(void *h, uint8_t reg, const uint8_t *d, uint16_t n)
{
    (void)h;
    if (!c.here || c.in_rom) return -1;
    if (reg == FLOW_REG_BOOT && n == 4u && !memcmp(d, "BOOT", 4) && !c.no_flag) { c.empty = 1; start(); }
    return 0;
}
static int32_t no16(void *h, uint16_t r, uint8_t *d, uint16_t n) { (void)h; (void)r; (void)d; (void)n; return -1; }
static int32_t no16w(void *h, uint16_t r, const uint8_t *d, uint16_t n) { (void)h; (void)r; (void)d; (void)n; return -1; }
static void nodelay(uint32_t ms) { (void)ms; }
static uint32_t s_finds;
static uint16_t find(void) { s_finds++; return (uint16_t)(!c.here ? 0u : c.in_rom ? EXT_S_FLOW_ROM : PV2_S_FLOW); }
static uint8_t still(void) { return (uint8_t)!s_armed; }

/* ------------------------------------------------------------ */
static uint32_t s_now;
static void fc_start(const flow_image_t *img)
{
    ext_buses_t b = { 0 };
    b.tof = (vl53_bus_t){ .write = no16w, .read = no16, .delay_ms = nodelay };
    b.flow = (sensor_bus_t){ .write = app_wr, .read = app_rd, .delay_ms = nodelay };
    b.flow_rom = (sensor_bus_t){ .write = rom_send, .recv = rom_recv };
    b.flow_img = img;
    b.still = still;
    b.find = find;
    ext_init(&b);
}
static void chip(const uint8_t *image)
{
    memset(&c, 0, sizeof c);
    memset(c.flash, 0xFF, sizeof c.flash);
    if (image) memcpy(c.flash, image, LEN);
    c.here = 1;
    c.id = 0x0443;
    power_on();
    s_calls = s_cut_at = s_reset_at = s_cut = s_reset = s_armed = 0;
}
static void run(uint32_t ms)
{
    for (const uint32_t end = s_now + ms; (int32_t)(end - s_now) > 0; s_now += EXT_PERIOD_MS) {
        ext_sample_t x;
        ext_step(s_now);
        while (ext_take(&x)) { }
        if (s_cut)   { s_cut = 0;   power_on(); fc_start(&k_img); }             /* one battery for both */
        if (s_reset) { s_reset = 0; fc_start(&k_img); }                         /* the bridge stays in the middle of a command */
    }
}
static uint8_t loaded(void)
{
    for (uint32_t i = LEN; i < sizeof c.flash; ++i) if (c.flash[i] != 0xFFu) return 0;
    return (uint8_t)(!memcmp(c.flash, s_new, LEN) && !c.in_rom && !c.empty && !c.bad && (ext_sensors() & PV2_S_FLOW));
}

/* ------------------------------------------------------------ */
static void test_update(void)
{
    chip(s_old); fc_start(&k_img); run(12000);
    CHECK(loaded() && c.erases == 1u && flow_load_state() == FLOW_LOAD_DONE && flow_load_percent() == 100u, "older version: state %d", flow_load_state());
    printf("a loading of %u B: %u transactions, %.1f s at one every %u ms\n", LEN, (unsigned)s_calls, s_calls * EXT_PERIOD_MS / 1000.0, EXT_PERIOD_MS);
    const uint32_t n = s_calls;
    run(20000);
    CHECK(s_calls == n && c.erases == 1u, "and then no more");
    fc_start(&k_img); run(5000);
    CHECK(s_calls == n && flow_load_state() == FLOW_LOAD_NONE && loaded(), "same version: nothing to do");
}
static void test_empty_chip(void)
{
    chip(NULL); fc_start(&k_img); run(12000);
    CHECK(loaded(), "a board without firmware");
}
static void test_left_alone(void)
{
    chip(s_first); fc_start(&k_img); run(12000);
    CHECK(!memcmp(c.flash, s_first, LEN) && !s_calls && (ext_sensors() & PV2_S_FLOW), "1.0: works, not touched");
    chip(s_old); fc_start(NULL); run(12000);
    CHECK(!memcmp(c.flash, s_old, LEN) && !s_calls && (ext_sensors() & PV2_S_FLOW), "no image in this firmware");
    static const uint8_t junk[LEN];
    const flow_image_t bad = { junk, LEN };
    chip(s_old); fc_start(&bad); run(12000);
    CHECK(!s_calls && (ext_sensors() & PV2_S_FLOW), "an image without identity is not used");
    chip(NULL); c.id = 0x0460; fc_start(&k_img); run(30000);
    CHECK(!c.erases && !c.writes && s_calls < 20u && flow_load_state() == FLOW_LOAD_FAILED, "another chip at 0x64: %u calls", (unsigned)s_calls);
}
static void test_does_not_enter(void)
{
    chip(s_old); c.no_flag = 1; fc_start(&k_img); run(30000);
    CHECK(!s_calls && flow_load_state() == FLOW_LOAD_ASKED && (ext_sensors() & PV2_S_FLOW), "it stays with its firmware, in use");
}
static void test_armed(void)
{
    chip(s_old); s_armed = 1; fc_start(&k_img); run(5000);
    CHECK(!s_calls && (ext_sensors() & PV2_S_FLOW), "armed: used as it is");
    s_armed = 0; run(2500);
    const uint32_t n = s_calls, f = s_finds;
    CHECK(n > 20u && flow_load_busy(), "disarmed: it starts, %u", (unsigned)n);
    { const uint32_t g = s_finds; run(1500); CHECK(s_finds == g && s_calls > n, "the bus is not set up again during the loading"); }
    const uint32_t m = s_calls;
    s_armed = 1; run(5000);
    CHECK(s_calls == m && s_finds > f, "armed half way: it waits, the other devices are searched");
    s_armed = 0; run(12000);
    CHECK(loaded(), "and it goes on");
}
static void test_faults(void)
{
    chip(s_old); c.flip = 1; fc_start(&k_img); run(20000);
    CHECK(loaded() && c.erases == 2u, "a wrong bit is seen and all is written again");
    chip(s_old); c.flip = 200; fc_start(&k_img); run(60000);
    CHECK(flow_load_state() == FLOW_LOAD_FAILED && c.erases == FLOW_LOAD_TRIES && blank(), "worn out: %u loads", (unsigned)c.erases);
    CHECK(!(ext_sensors() & PV2_S_FLOW), "no half firmware started");
    chip(NULL); c.stuck = 1; fc_start(&k_img); run(30000);
    CHECK(flow_load_state() == FLOW_LOAD_FAILED && !c.erases, "always busy");
    chip(s_old); fc_start(&k_img); run(3000); c.mute = 1; run(20000);
    CHECK(flow_load_state() == FLOW_LOAD_FAILED, "silent half way");
    c.mute = 0; power_on(); fc_start(&k_img); run(12000);
    CHECK(loaded(), "loaded at the next start");
}
/* at every transaction of a whole loading */
static void test_every_cut(void)
{
    chip(s_old); fc_start(&k_img); run(12000);
    const uint32_t n = s_calls;
    uint32_t bad_cut = 0, bad_reset = 0;
    for (uint32_t k = 1; k <= n; ++k) {
        chip(s_old); s_cut_at = k; fc_start(&k_img); run(25000);
        bad_cut += !loaded();
        chip(s_old); s_reset_at = k; fc_start(&k_img); run(25000);
        bad_reset += !loaded();
    }
    printf("%u cuts of the power, %u resets of the flight controller\n", (unsigned)n, (unsigned)n);
    CHECK(!bad_cut, "%u cuts left a bridge without its firmware", (unsigned)bad_cut);
    CHECK(!bad_reset, "%u resets left a bridge without its firmware", (unsigned)bad_reset);
}

int main(void)
{
    make_image(s_new, 1, 2, 3); make_image(s_old, 1, 1, 9); make_image(s_first, 1, 0, 5);
    test_update();
    test_empty_chip();
    test_left_alone();
    test_does_not_enter();
    test_armed();
    test_faults();
    test_every_cut();
    printf("flow_load: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
