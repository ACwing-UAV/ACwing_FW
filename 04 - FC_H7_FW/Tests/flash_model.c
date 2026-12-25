/**
 * @file  flash_model.c
 * @brief Flash of the STM32H743 in RAM (see flash_model.h).
 */
#include "flash_model.h"
#include "nvm.h"
#include <string.h>

fm_flash_t fm;
uint32_t   fm_violations, fm_steps;
jmp_buf    fm_power_lost;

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
void fm_power_on(void) { s_cut = 0u; fm_steps = 0u; }
void fm_cut_at(uint32_t step, fm_cut_t kind) { fm_steps = 0u; s_cut = step; s_kind = kind; }
void fm_damage(uint32_t off) { fm.state[off / FLASH_WORD_BYTES] = FM_DAMAGED; }

static int cut_now(void) { return ++fm_steps == s_cut; }
static void power_lost(void) { fm_power_on(); longjmp(fm_power_lost, 1); }

static void word_store(uint32_t w, const uint32_t src[NVM_WORDS])
{
    const uint8_t was = fm.state[w];
    memcpy(fm.byte[w], src, FLASH_WORD_BYTES);
    fm.state[w] = was == FM_WEAK ? FM_DAMAGED : FM_GOOD;
    if (fm.bad_cell[w]) fm.byte[w][3] ^= 0x10u;
}

/* ---- app/nvm.h ---- */
int nvm_read(uint32_t off, uint32_t dst[NVM_WORDS])
{
    const uint32_t w = off / FLASH_WORD_BYTES;
    if (off % FLASH_WORD_BYTES || w >= FM_WORDS) { fm_violations++; return -1; }
    memcpy(dst, fm.byte[w], FLASH_WORD_BYTES);
    if (fm.state[w] != FM_DAMAGED) return 0;
    memset(dst, 0xFF, FLASH_WORD_BYTES);                      /* the worst answer: it looks blank */
    return -1;
}

int nvm_program(uint32_t off, const uint32_t src[NVM_WORDS])
{
    const uint32_t w = off / FLASH_WORD_BYTES;
    if (off % FLASH_WORD_BYTES || w >= FM_WORDS) { fm_violations++; return -1; }
    if (fm.half_erased[w / FM_WORDS_PER_SECTOR]) fm_violations++;
    if (fm.state[w] == FM_GOOD || fm.state[w] == FM_DAMAGED) { fm_violations++; fm.state[w] = FM_DAMAGED; return 0; }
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

int nvm_erase(uint32_t sector)
{
    if (sector > 1u) { fm_violations++; return -1; }
    const uint32_t first = sector * FM_WORDS_PER_SECTOR;
    fm.half_erased[sector] = 1u;
    if (cut_now()) { erase_cut(first); power_lost(); }
    if (s_wait) s_wait();
    for (uint32_t w = first; w < first + FM_WORDS_PER_SECTOR; ++w) blank_word(w, FM_BLANK);
    fm.half_erased[sector] = 0u;
    fm.erases[sector]++;
    return 0;
}

void nvm_on_wait(void (*f)(void)) { s_wait = f; }
