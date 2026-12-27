/**
 * Host test of the bootloader of the STM32H743: the real MCUboot (boot_go, swap-using-move, ECDSA P-256) with the flash map
 * and the reading of damaged words (boot/port/slot_flash.c), on the whole flash simulated with the rules of the chip
 * (flash_model.h): a word is written once per erase, a write or an erase cut by a power loss leaves words that cannot be read.
 *
 * The part that matters: the power fails at every single write and erase of an update and of its revert, in three ways, and
 * then again at every step near the first cut. After that the board must always start, with the old or the new image, and end
 * where it would have ended without the cut. One exception, by design: cut at the very last write before the first run, the new
 * image has used up its only try and the old one is back.
 *
 *   boot_test        the steps at an erase or a mark and their neighbours, some of the long copies: some seconds
 *   boot_test all    many more: about a minute
 */
#include "boot_layout.h"
#include "bootutil/bootutil.h"
#include "bootutil/bootutil_public.h"
#include "bootutil/image.h"
#include "flash_model.h"
#include "slot_flash.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct { uint8_t d[MAP_IMAGE_MAX]; uint32_t n; } img_t;
static img_t v1, v2, v3, big, nucleo, noboard, badkey, reserve;

static void load(img_t *im, const char *name)
{
    char p[128];
    snprintf(p, sizeof p, "build/boot_img/%s.bin", name);
    FILE *f = fopen(p, "rb");
    if (!f) { printf("missing %s (make boot_test builds it)\n", p); exit(2); }
    memset(im->d, 0xFF, sizeof im->d);
    im->n = (uint32_t)fread(im->d, 1, sizeof im->d, f);
    if (fgetc(f) != EOF) { printf("%s does not fit\n", p); exit(2); }
    fclose(f);
}

/* ---- flash ---- */
static void erase_area(uint32_t off, uint32_t len) { for (uint32_t o = off; o < off + len; o += ACW_FLASH_PAGE) (void)g_slot_flash.erase_page(o); }
/* as the transfer will do: erase the slot, write the image */
static void put(uint32_t off, uint32_t size, const img_t *im)
{
    erase_area(off, size);
    (void)g_slot_flash.program(off, im->d, (im->n + FLASH_WORD_BYTES - 1u) / FLASH_WORD_BYTES * FLASH_WORD_BYTES);
}
static void receive(const img_t *im) { put(ACW_SLOT1_OFF, ACW_SLOT1_SIZE, im); }

static void factory(const img_t *im)
{
    static const uint32_t cfg[8] = { 0x5A5A5A5Au, 1u, 2u, 3u, 4u, 5u, 6u, 7u };
    fm_new();
    (void)g_slot_flash.program(ACW_CFG_OFF, cfg, sizeof cfg);
    (void)g_slot_flash.program(ACW_CFG_OFF + ACW_FLASH_PAGE, cfg, sizeof cfg);
    if (im) put(ACW_SLOT0_OFF, ACW_SLOT0_SIZE, im);
}
static int cfg_ok(void)
{
    const uint32_t s = ACW_CFG_OFF / ACW_FLASH_PAGE, w = ACW_CFG_OFF / FLASH_WORD_BYTES;
    return fm.erases[s] == 0u && fm.erases[s + 1u] == 0u && fm.byte[w][0] == 0x5Au && fm.state[w] == FM_GOOD && fm.state[w + 1u] == FM_BLANK;
}

/* ---- one start of the board: the image it runs, NULL = none, or the power failed ---- */
static int s_cut;
static const img_t *boot(void)
{
    struct boot_rsp rsp;
    memset(&rsp, 0, sizeof rsp);
    s_cut = 0;
    if (setjmp(fm_power_lost)) { s_cut = 1; return NULL; }
    FIH_DECLARE(rc, FIH_FAILURE);
    FIH_CALL(boot_go, rc, &rsp);
    if (FIH_NOT_EQ(rc, FIH_SUCCESS)) return NULL;
    if (rsp.br_image_off != ACW_SLOT0_OFF || rsp.br_hdr->ih_hdr_size != MAP_IMAGE_HEADER) return NULL;
    const img_t *const all[] = { &v1, &v2, &v3, &big, &nucleo, &noboard, &badkey, &reserve };
    for (unsigned i = 0; i < sizeof all / sizeof all[0]; ++i)
        if (memcmp(fm.byte[ACW_SLOT0_OFF / FLASH_WORD_BYTES], all[i]->d, all[i]->n) == 0) return all[i];
    return NULL;
}

/* ---- without power cuts ---- */
static void test_update(void)
{
    fm_new();
    CHECK(boot() == NULL, "blank flash: nothing to start");
    factory(&v1);
    CHECK(boot() == &v1, "slot 1 empty: starts slot 0");
    CHECK(boot_set_confirmed() == 0 && boot() == &v1, "confirmation without an update: nothing to do");

    receive(&v2);
    CHECK(boot() == &v1, "received, not requested: v1");
    CHECK(boot_set_pending(0) == 0 && boot() == &v2, "requested: v2 for a first run");
    CHECK(boot() == &v1, "not confirmed: v1 is back");
    CHECK(boot() == &v1, "and stays");

    receive(&v2);
    CHECK(boot_set_pending(0) == 0 && boot() == &v2 && boot_set_confirmed() == 0, "again, confirmed by the application");
    CHECK(boot_set_confirmed() == 0, "a second confirmation does not write");
    CHECK(boot() == &v2 && boot() == &v2, "v2 stays");

    receive(&big);
    CHECK(boot_set_pending(0) == 0 && boot() == &big, "the largest image: %u bytes", (unsigned)big.n);
    CHECK(boot() == &v2, "and back to the small one");
    CHECK(cfg_ok() && fm_violations == 0u, "configuration intact, no word written twice (%u)", (unsigned)fm_violations);
}

static void refused(const img_t *im, const char *why)
{
    factory(&v1);
    receive(im);
    CHECK(boot_set_pending(0) == 0 && boot() == &v1 && boot() == &v1, "%s: refused, v1 stays", why);
    factory(im);
    CHECK(boot() == NULL, "%s in slot 0: does not start", why);
}

static void test_reserve_key(void)
{
    factory(&v1);
    receive(&reserve);
    CHECK(boot_set_pending(0) == 0 && boot() == &reserve, "signed with the reserve key: started");
}

static void test_refused(void)
{
    refused(&badkey, "another key");
    refused(&nucleo, "image of the NUCLEO");
    refused(&noboard, "image without a board");
    factory(&v1);
    receive(&v2);
    fm.byte[(ACW_SLOT1_OFF + 5000u) / FLASH_WORD_BYTES][3] ^= 0x01u;
    CHECK(boot_set_pending(0) == 0 && boot() == &v1, "one bit changed after the signature: refused");
    factory(&v1);
    receive(&v2);
    fm_damage(ACW_SLOT1_OFF + 5024u);
    CHECK(boot_set_pending(0) == 0 && boot() == &v1, "a word that cannot be read: refused");
    fm_damage(ACW_SLOT0_OFF + 5024u);
    CHECK(boot() == NULL, "the same in slot 0: does not start, and does not stop at the read");
}

/* ---- power cuts ----
 * The state before the start under test, then cut at step n (kind k) and perhaps m steps later, then starts without cuts */
typedef struct { const char *name; const img_t *from, *to, *end; void (*prepare)(void); } scene_t;

static void ask(int perm) { factory(&v1); receive(&v3); (void)boot_set_pending(perm); }
static void want_test(void) { ask(0); }
static void want_perm(void) { ask(1); }
static void want_revert(void) { ask(0); (void)boot(); }
static void up_from_small(void) { factory(&v2); receive(&v1); (void)boot_set_pending(1); }
static const scene_t s_scene[] = {
    { "first run",       &v1, &v3, &v3, want_test },
    { "revert",          &v3, &v1, &v1, want_revert },
    { "permanent",       &v1, &v3, &v3, want_perm },
    { "larger image",    &v2, &v1, &v1, up_from_small },
};

/* the mark "the new image is in place, started once" is written */
static int tried(void)
{
    const uint32_t w = (ACW_SLOT0_OFF + ACW_SLOT0_SIZE) / FLASH_WORD_BYTES - 3u;
    return fm.state[w] == FM_GOOD || fm.state[w] == FM_DAMAGED;
}

static int s_all;
static fm_flash_t s_start;
static uint32_t s_bad;

static void run_cut(const scene_t *s, uint32_t n, fm_cut_t k, uint32_t m, fm_cut_t k2)
{
    memcpy(&fm, &s_start, sizeof fm);
    fm_violations = 0u;
    fm_cut_at(n, k);
    const img_t *r = boot();
    if (s_cut && m) { fm_cut_at(m, k2); r = boot(); }
    fm_power_on();
    const img_t *want = s->end;
    if (s_cut) {
        if (s->prepare == want_test && tried()) want = s->from;
        r = boot();
    }
    const int ok = r == want && cfg_ok() && fm_violations == 0u;
    if (!ok && s_bad++ < 10u)
        printf("  %s, cut at %u (%d) then %u (%d): %s, %u violations\n", s->name, (unsigned)n, (int)k, (unsigned)m, (int)k2,
               r == s->end ? "right image" : r == s->from ? "old image" : r ? "another image" : "NOTHING STARTS", (unsigned)fm_violations);
}

/* every step near an erase or a mark, and one of many in the long copies: those are all alike */
static int worth(uint32_t n, const uint8_t *mark) { return mark[n] || n % (s_all ? 97u : 1999u) == 0u; }

static uint8_t s_mark[200000];
static uint32_t find_marks(void)
{
    const uint32_t near = s_all ? 3u : 1u;
    uint32_t total;
    memcpy(&fm, &s_start, sizeof fm);
    fm_power_on();
    (void)boot();
    total = fm_steps;
    memset(s_mark, 0, sizeof s_mark);
    for (uint32_t i = 0; i < fm_special_n; ++i)
        for (uint32_t n = fm_special[i] > near ? fm_special[i] - near : 1u; n <= fm_special[i] + near && n < sizeof s_mark; ++n) s_mark[n] = 1u;
    return total;
}

static void test_cuts(const scene_t *s)
{
    s->prepare();
    memcpy(&s_start, &fm, sizeof fm);
    const uint32_t total = find_marks();
    uint32_t runs = 0u;
    s_bad = 0u;
    for (uint32_t n = 1u; n <= total; ++n) {
        if (!worth(n, s_mark)) continue;
        for (int k = 0; k < FM_CUT_KINDS; ++k) { run_cut(s, n, (fm_cut_t)k, 0u, FM_CUT_EARLY); runs++; }
    }
    CHECK(s_bad == 0u && total > 10000u, "%s: %u of %u power cuts end badly", s->name, (unsigned)s_bad, (unsigned)runs);
    printf("%s: %u writes and erases, power cut in %u ways\n", s->name, (unsigned)total, (unsigned)runs);
}

/* a second cut soon after the first: during the first steps of the recovery */
static void test_double_cuts(const scene_t *s)
{
    s->prepare();
    memcpy(&s_start, &fm, sizeof fm);
    const uint32_t total = find_marks();
    uint32_t runs = 0u;
    s_bad = 0u;
    for (uint32_t n = 1u; n <= total; ++n) {
        if (!s_mark[n]) continue;
        for (int k = 0; k < FM_CUT_KINDS; ++k)
            for (uint32_t m = 1u; m <= (s_all ? 4u : 2u); ++m) { run_cut(s, n, (fm_cut_t)k, m, (fm_cut_t)((n + m) % FM_CUT_KINDS)); runs++; }
    }
    CHECK(s_bad == 0u, "%s: %u of %u double cuts end badly", s->name, (unsigned)s_bad, (unsigned)runs);
    printf("%s: power cut twice in %u ways\n", s->name, (unsigned)runs);
}

/* the application confirms, and the power fails at that write */
static void test_confirm_cut(void)
{
    for (int k = 0; k < FM_CUT_KINDS; ++k) {
        want_test();
        (void)boot();
        fm_cut_at(1u, (fm_cut_t)k);
        if (setjmp(fm_power_lost) == 0) (void)boot_set_confirmed();
        fm_power_on();
        const img_t *r = boot();
        CHECK(r == (k == FM_CUT_EARLY ? &v1 : &v3) && boot() == r && fm_violations == 0u, "confirmation cut (%d): a clear outcome, and it stays", k);
    }
}

/* the request of an update, cut: the old image, or the new one, never none */
static void test_request_cut(void)
{
    for (uint32_t n = 1u; n <= 3u; ++n)
        for (int k = 0; k < FM_CUT_KINDS; ++k) {
            factory(&v1);
            receive(&v3);
            fm_cut_at(n, (fm_cut_t)k);
            if (setjmp(fm_power_lost) == 0) (void)boot_set_pending(1);
            fm_power_on();
            const img_t *r = boot();
            CHECK((r == &v1 || r == &v3) && fm_violations == 0u, "request cut at %u (%d)", (unsigned)n, k);
        }
}

int main(int argc, char **argv)
{
    s_all = argc > 1 && strcmp(argv[1], "all") == 0;
    load(&v1, "v1"); load(&v2, "v2"); load(&v3, "v3"); load(&big, "big");
    load(&nucleo, "nucleo"); load(&noboard, "noboard"); load(&badkey, "badkey"); load(&reserve, "reserve");
    acw_flash_set_ops(&g_slot_flash);
    test_update();
    test_refused();
    test_reserve_key();
    test_confirm_cut();
    test_request_cut();
    for (unsigned i = 0; i < sizeof s_scene / sizeof s_scene[0]; ++i) test_cuts(&s_scene[i]);
    for (unsigned i = 0; i < 2u; ++i) test_double_cuts(&s_scene[i]);
    printf("boot: %d checks, %d failed\n", s_pass + s_fail, s_fail);
    return s_fail != 0;
}
