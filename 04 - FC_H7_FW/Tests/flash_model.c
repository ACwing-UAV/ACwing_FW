/**
 * @file  flash_model.c
 * @brief Flash of the STM32H743 in RAM (see flash_model.h).
 */
#include "flash_model.h"
#if FM_SECTORS == 2
#include "nvm.h"
#else
#include "flash_h7.h"
#endif
#include <string.h>

fm_flash_t fm;
#define FM_U32 (FLASH_WORD_BYTES / 4u)
uint32_t   fm_violations, fm_steps;
jmp_buf    fm_power_lost;
uint32_t   fm_special[FM_SPECIAL], fm_special_n;

static uint32_t s_cut, s_rnd = 1u;
static fm_cut_t s_kind;
static void (*s_wait)(void);

static uint32_t rnd(void) { s_rnd = s_rnd * 1664525u + 1013904223u; return s_rnd >> 16; }

static void blank_word(uint32_t w, fm_state_t s) { memset(fm.byte[w], 0xFF, FLASH_WORD_BYTES); fm.state[w] = (uint8_t)s; }

void fm_new(void)
{
    memset(&fm, 0, sizeof fm);
    for (uint32_t w = 0; w < FM_WORDS; ++w) blank_word(w, FM_BLANK);
    fm_power_on();
}
void fm_power_on(void) { s_cut = 0u; fm_steps = 0u; fm_special_n = 0u; }
void fm_cut_at(uint32_t step, fm_cut_t kind) { fm_steps = 0u; s_cut = step; s_kind = kind; }
void fm_damage(uint32_t off) { fm.state[off / FLASH_WORD_BYTES] = FM_DAMAGED; }

static int cut_now(void) { return ++fm_steps == s_cut; }
static void power_lost(void) { fm_power_on(); longjmp(fm_power_lost, 1); }

/* the last KB of the two update slots (app/flash_map.h) */
static int slot_mark(uint32_t w)
{
    const uint32_t a = (MAP_SLOT0_ADDR + MAP_SLOT0_BYTES - MAP_BANK1_ADDR) / FLASH_WORD_BYTES,
                   b = (MAP_SLOT1_ADDR + MAP_SLOT1_BYTES - MAP_BANK1_ADDR) / FLASH_WORD_BYTES;
    return (w < a && w >= a - 32u) || (w < b && w >= b - 32u);
}

static void special(void) { if (fm_special_n < FM_SPECIAL) fm_special[fm_special_n++] = fm_steps + 1u; }

static void word_store(uint32_t w, const uint32_t src[FM_U32])
{
    const uint8_t was = fm.state[w];
    memcpy(fm.byte[w], src, FLASH_WORD_BYTES);
    fm.state[w] = was == FM_WEAK ? FM_DAMAGED : FM_GOOD;
    if (fm.bad_cell[w]) fm.byte[w][3] ^= 0x10u;
}

static int model_read(uint32_t off, uint32_t dst[FM_U32])
{
    const uint32_t w = off / FLASH_WORD_BYTES;
    if (off % FLASH_WORD_BYTES || w >= FM_WORDS) { fm_violations++; return -1; }
    memcpy(dst, fm.byte[w], FLASH_WORD_BYTES);
    if (fm.state[w] != FM_DAMAGED) return 0;
    memset(dst, 0xFF, FLASH_WORD_BYTES);                      /* the worst answer: it looks blank */
    return -1;
}

static int model_program(uint32_t off, const uint32_t src[FM_U32])
{
    const uint32_t w = off / FLASH_WORD_BYTES;
    if (off % FLASH_WORD_BYTES || w >= FM_WORDS) { fm_violations++; return -1; }
    if (fm.half_erased[w / FM_WORDS_PER_SECTOR]) fm_violations++;
    if (fm.state[w] == FM_GOOD || fm.state[w] == FM_DAMAGED) { fm_violations++; fm.state[w] = FM_DAMAGED; return 0; }
    if (slot_mark(w)) special();
    if (cut_now()) {
        if (s_kind == FM_CUT_EARLY) blank_word(w, FM_WEAK);
        else {
            word_store(w, src);
            if (s_kind == FM_CUT_HALF) fm.state[w] = FM_DAMAGED;
        }
        power_lost();
    }
    word_store(w, src);
    return 0;
}

static void erase_cut(uint32_t first)
{
    for (uint32_t w = first; w < first + FM_WORDS_PER_SECTOR && s_kind != FM_CUT_EARLY; ++w) {
        const uint32_t r = s_kind == FM_CUT_LATE ? 0u : rnd() % 3u;
        if (r == 0u) blank_word(w, FM_WEAK);
        if (r == 1u) fm.state[w] = FM_DAMAGED;
    }
}

static int model_erase(uint32_t sector)
{
    if (sector >= FM_SECTORS) { fm_violations++; return -1; }
    const uint32_t first = sector * FM_WORDS_PER_SECTOR;
    fm.half_erased[sector] = 1u;
    special();
    if (cut_now()) { erase_cut(first); power_lost(); }
    if (s_wait) s_wait();
    for (uint32_t w = first; w < first + FM_WORDS_PER_SECTOR; ++w) blank_word(w, FM_BLANK);
    fm.half_erased[sector] = 0u;
    fm.erases[sector]++;
    return 0;
}

#if FM_SECTORS == 2                                  /* ---- app/nvm.h ---- */
int nvm_read(uint32_t off, uint32_t dst[FM_U32]) { return model_read(off, dst); }
int nvm_program(uint32_t off, const uint32_t src[FM_U32]) { return model_program(off, src); }
int nvm_erase(uint32_t sector) { return model_erase(sector); }
void nvm_on_wait(void (*f)(void)) { s_wait = f; }
#else                                                /* ---- bsp/flash_h7.h ---- */
static uint32_t offset(uint32_t addr)                /* the bootloader and what is outside the chip: a violation */
{
    return addr < MAP_SLOT0_ADDR ? 1u : addr - MAP_BANK1_ADDR;
}
int flash_h7_read(uint32_t addr, uint32_t dst[FM_U32]) { return model_read(offset(addr), dst); }
int flash_h7_program(uint32_t addr, const uint32_t src[FM_U32]) { return model_program(offset(addr), src); }
int flash_h7_erase(uint32_t addr, void (*wait)(void))
{
    const uint32_t off = offset(addr);
    s_wait = wait;
    if (off % FLASH_SECTOR_BYTES) { fm_violations++; return -1; }
    return model_erase(off / FLASH_SECTOR_BYTES);
}
#endif
