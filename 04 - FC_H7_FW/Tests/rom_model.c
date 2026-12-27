/**
 * @file  rom_model.c
 */
#include "rom_model.h"
#include <string.h>

struct rm g_rm;
static uint8_t  s_b[300], s_cmd, s_stage;
static uint32_t s_n, s_addr;

static uint8_t blank(void) { for (int i = 0; i < 8; ++i) if (g_rm.flash[i] != 0xFFu) return 0; return 1; }
static void begin(void) { g_rm.in_rom = (uint8_t)(g_rm.boot0 || g_rm.empty); g_rm.synced = 0; s_n = 0; s_cmd = s_stage = 0; }

void rm_blank(void) { memset(&g_rm, 0, sizeof g_rm); memset(g_rm.flash, 0xFF, sizeof g_rm.flash); g_rm.id = 0x0495; g_rm.fast = 1; }
void rm_power(void) { g_rm.empty = blank(); begin(); }
void rm_reset(uint8_t low) { if (g_rm.reset && !low) begin(); g_rm.reset = low; }

static uint8_t sum(const uint8_t *b, uint32_t n) { uint8_t x = 0; while (n--) x ^= *b++; return x; }
static void say(uint8_t a) { rm_out(&a, 1); }
static void end(uint8_t a) { s_cmd = s_stage = 0; s_n = 0; say(a); }

static void command(void)
{
    if (s_n < 2u) return;
    const uint8_t c = s_b[0];
    if ((s_b[0] ^ s_b[1]) != 0xFFu || g_rm.nack) { end(0x1F); return; }
    if (c == 0x02u) {
        const uint8_t a[5] = { 0x79, 1, (uint8_t)(g_rm.id >> 8), (uint8_t)g_rm.id, 0x79 };
        s_n = 0; rm_out(a, 2); rm_out(a + 2, 3);
        return;
    }
    if (c != 0x11u && c != 0x31u && c != 0x44u && c != 0x21u) { end(0x1F); return; }
    s_cmd = c; s_stage = 1; s_n = 0;
    say(0x79);
}
static void address(void)
{
    if (s_n < 5u) return;
    s_addr = ((uint32_t)s_b[0] << 24 | (uint32_t)s_b[1] << 16 | (uint32_t)s_b[2] << 8 | s_b[3]) - 0x08000000u;
    if (sum(s_b, 5) || s_addr >= RM_FLASH) { end(0x1F); return; }
    if (s_cmd == 0x21u) {                   /* the firmware starts: rom_boot_leave() */
        end(0x79);
        g_rm.in_rom = 0;
        g_rm.empty = 0;
        return;
    }
    s_stage = 2; s_n = 0;
    say(0x79);
}
static void erase(void)
{
    const uint32_t k = s_n >= 2u ? ((uint32_t)s_b[0] << 8 | s_b[1]) + 1u : 0u;
    if (!k || s_n < 3u + 2u * k) return;
    if (sum(s_b, s_n)) { end(0x1F); return; }
    for (uint32_t i = 0; i < k; ++i) {
        const uint32_t p = (uint32_t)s_b[2 + 2 * i] << 8 | s_b[3 + 2 * i];
        if (p * 4096u >= RM_RADIO) { g_rm.bad++; continue; }
        memset(&g_rm.flash[p * 4096u], 0xFF, 4096);
        g_rm.erased++;
    }
    end(0x79);
}
static void write(void)
{
    const uint32_t n = s_n ? s_b[0] + 1u : 0u;
    if (!n || s_n < n + 2u) return;
    if (sum(s_b, s_n)) { end(0x1F); return; }
    if ((s_addr | n) % 8u || s_addr + n > RM_RADIO) g_rm.bad++;
    else for (uint32_t i = 0; i < n; ++i) { if (g_rm.flash[s_addr + i] != 0xFFu) g_rm.bad++; g_rm.flash[s_addr + i] = s_b[1 + i]; }
    if (g_rm.flips && s_addr == g_rm.flip_at) { g_rm.flips--; g_rm.flash[s_addr + 9u] ^= 4u; }
    g_rm.writes++;
    end(0x79);
}
static void read(void)
{
    if (s_n < 2u) return;
    if ((s_b[0] ^ s_b[1]) != 0xFFu) { end(0x1F); return; }
    const uint32_t n = s_b[0] + 1u;
    end(0x79);
    for (uint32_t i = 0; i < n; i += 50u) rm_out(&g_rm.flash[s_addr + i], n - i < 50u ? n - i : 50u);     /* in pieces */
}

void rm_in(const uint8_t *d, uint32_t n)
{
    if (!g_rm.in_rom || g_rm.reset || g_rm.mute) return;
    if (g_rm.fast) return;                  /* another baud rate */
    for (uint32_t i = 0; i < n && g_rm.in_rom; ++i) {
        if (!g_rm.synced) { if (d[i] == 0x7Fu) { g_rm.synced = 1; say(0x79); } continue; }
        if (s_n < sizeof s_b) s_b[s_n++] = d[i];
        if (!s_stage) command();
        else if (s_cmd == 0x44u) erase();
        else if (s_stage == 1u) address();
        else if (s_cmd == 0x31u) write();
        else read();
    }
}
