/** Host test of the configuration in flash: app/journal.c, app/cfg_flash.c and the shared cfg_store.c on flash_model.c. */
#include "cfg_store.h"
#include "flash_model.h"
#include "journal.h"
#include "nvm.h"
#include <stdio.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else if (s_fail++ < 20) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static uint32_t crc32(const void *data, uint32_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t c = 0xFFFFFFFFu;
    while (len--) { c ^= *p++; for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u))); }
    return ~c;
}

#define LEN 100u                                              /* small records: 1 + 4 flash words */

/* record n: every byte depends on n */
static void fill(uint8_t *b, uint32_t len, uint32_t n) { for (uint32_t i = 0; i < len; ++i) b[i] = (uint8_t)(n * 31u + i * 7u); }

static int append_n(uint32_t n) { uint8_t b[LEN]; fill(b, LEN, n); return jrn_append((uint8_t)(n & 1u), b, LEN); }
static int holds(uint32_t n)
{
    uint8_t b[LEN], want[LEN];
    fill(want, LEN, n);
    return jrn_read((uint8_t)(n & 1u), b, LEN) == LEN && memcmp(b, want, LEN) == 0;
}

/* ------------------------------------------------------------ records */
static void test_basic(void)
{
    static uint8_t a[JRN_MAX_BYTES + 1u], b[JRN_MAX_BYTES];
    fm_new();
    CHECK(jrn_read(0u, b, sizeof b) == 0u, "new chip: no record");
    CHECK(jrn_append(0u, a, 0u) == -1 && jrn_append(0u, a, sizeof a) == -1 && fm_steps == 0u, "bad lengths: flash untouched");
    fill(a, JRN_MAX_BYTES, 3u);
    CHECK(jrn_append(5u, a, JRN_MAX_BYTES) == 0, "longest record");
    CHECK(jrn_read(5u, b, sizeof b) == JRN_MAX_BYTES && memcmp(a, b, sizeof b) == 0, "longest record read");
    CHECK(jrn_read(4u, b, sizeof b) == 0u, "another id");
    memset(b, 0, sizeof b);
    CHECK(jrn_read(5u, b, 33u) == JRN_MAX_BYTES && memcmp(a, b, 33u) == 0 && b[33] == 0u, "short buffer not overrun");
    for (uint32_t len = 1u; len <= 97u; ++len) {
        fill(a, len, len);
        CHECK(jrn_append(1u, a, len) == 0 && jrn_read(1u, b, sizeof b) == len && memcmp(a, b, len) == 0, "length %u", len);
    }
}

static void test_many(void)
{
    fm_new();
    for (uint32_t n = 1; n <= 1000u; ++n) {
        CHECK(append_n(n) == 0 && holds(n), "record %u", n);
        CHECK(n == 1u || holds(n - 1u), "record %u: the previous one is there", n);
    }
    CHECK(fm.erases[0] == 16u && fm.erases[1] == 16u, "1000 records: 32 erases, shared (%u %u)", fm.erases[0], fm.erases[1]);
}

/* ------------------------------------------------------------ power cuts */
/* 1 = the supply failed during the append */
static int append_cut(uint32_t n, uint32_t step, fm_cut_t kind)
{
    if (setjmp(fm_power_lost)) return 1;
    fm_cut_at(step, kind);
    CHECK(append_n(n) == 0, "append %u without a cut", n);
    fm_power_on();
    return 0;
}

/* the id of record n gives nothing, or an earlier whole record: never a part of n */
static int nothing_or(uint32_t n)
{
    uint8_t b[LEN], want[LEN];
    if (jrn_read((uint8_t)(n & 1u), b, LEN) == 0u) return 1;
    fill(want, LEN, n - 2u);
    return n > 2u && memcmp(b, want, LEN) == 0;
}

/* after a cut: the record n is there whole, or the one before is; then the journal goes on */
static uint32_t check_after_cut(uint32_t n, uint32_t step, int kind)
{
    const int now = holds(n), before = n > 1u && holds(n - 1u);
    CHECK(now || before || n == 1u, "cut at step %u kind %d of record %u: both lost", step, kind, n);
    CHECK(now || nothing_or(n), "cut at step %u kind %d of record %u: read half written", step, kind, n);
    return now ? n : n - 1u;
}

static void go_on(uint32_t last)
{
    for (uint32_t k = last + 1u; k <= last + 3u; ++k) CHECK(append_n(k) == 0 && holds(k), "record %u after a cut", k);
}

/* the second supply failure comes while the record is written again */
static void cut_twice(uint32_t last)
{
    static fm_flash_t kept;
    kept = fm;
    for (int kind = 0; kind < FM_CUT_KINDS; ++kind)
        for (uint32_t step = 1u;; ++step) {
            fm = kept;
            if (!append_cut(last + 1u, step, (fm_cut_t)kind)) break;
            go_on(check_after_cut(last + 1u, step, kind));
        }
}

/* two whole rounds of both sectors, every step of every record, every kind of cut */
static uint32_t test_cuts(uint32_t records, uint32_t twice_every)
{
    static fm_flash_t kept;
    uint32_t cuts = 0u;
    fm_new();
    for (uint32_t n = 1u; n <= records; ++n) {
        kept = fm;
        for (int kind = 0; kind < FM_CUT_KINDS; ++kind)
            for (uint32_t step = 1u;; ++step) {
                fm = kept;
                if (!append_cut(n, step, (fm_cut_t)kind)) break;
                cuts++;
                const uint32_t last = check_after_cut(n, step, kind);
                if (n % twice_every <= 1u) cut_twice(last); else go_on(last);
            }
        fm = kept;
        CHECK(append_n(n) == 0, "record %u", n);
    }
    return cuts;
}

/* the supply fails at random, again and again, on the same chip */
static void test_worn_out(void)
{
    uint32_t last = 0u, r = 7u;
    fm_new();
    for (uint32_t i = 0; i < 5000u; ++i) {
        r = r * 1103515245u + 12345u;
        const uint32_t n = last + 1u;
        last = append_cut(n, 1u + (r >> 16) % 8u, (fm_cut_t)((r >> 24) % 3u)) ? check_after_cut(n, i, -1) : n;
    }
    CHECK(last > 1000u, "it goes on (%u records)", last);
}

/* ------------------------------------------------------------ damaged flash */
static uint32_t slot_of(uint32_t n) { return (n - 1u) % JRN_SLOTS * JRN_SLOT_BYTES; }

static void test_ecc(void)
{
    for (uint32_t w = 0; w <= (LEN + 31u) / 32u; ++w) {
        fm_new();
        for (uint32_t n = 1; n <= 40u; ++n) (void)append_n(n);
        fm_damage(slot_of(40u) + w * FLASH_WORD_BYTES);
        CHECK(!holds(40u) && holds(39u) && holds(38u), "word %u of the newest record damaged: the previous one", w);
        CHECK(append_n(40u) == 0 && holds(40u) && holds(39u), "word %u damaged: saved again", w);
    }
    for (uint32_t off = 0; off < MAP_CFG_BYTES; off += FLASH_WORD_BYTES) fm_damage(off);
    uint8_t b[LEN];
    CHECK(jrn_read(0u, b, LEN) == 0u && jrn_read(1u, b, LEN) == 0u, "all damaged: no record");
    CHECK(append_n(1u) == 0 && holds(1u), "all damaged: starts again");
}

static void test_foreign_content(void)
{
    fm_new();
    for (uint32_t i = 0; i < sizeof fm.byte; ++i) (&fm.byte[0][0])[i] = (uint8_t)(i * 97u >> 3);
    memset(fm.state, FM_GOOD, sizeof fm.state);
    uint8_t b[LEN];
    CHECK(jrn_read(0u, b, LEN) == 0u, "content of something else: no record");
    CHECK(append_n(1u) == 0 && holds(1u) && append_n(2u) == 0 && holds(2u), "content of something else: starts");
}

/* a header that is almost right, or data without a header, in the way of the next record */
static void test_stray_words(void)
{
    uint8_t blank[LEN];
    memset(blank, 0xFF, sizeof blank);
    uint32_t h[8] = { 0x314A4341u, 1u, LEN, 1000u, crc32(blank, LEN), 0u, 0u, 0u };     /* only its own CRC is wrong */
    fm_new();
    CHECK(append_n(1u) == 0 && nvm_program(slot_of(2u), h) == 0, "header with a wrong CRC");
    CHECK(nvm_program(slot_of(3u) + 64u, h) == 0, "data without a header");
    CHECK(holds(1u) && append_n(2u) == 0 && holds(2u) && holds(1u), "both passed over");
    CHECK(fm.state[slot_of(4u) / FLASH_WORD_BYTES] == FM_GOOD, "the record is in the fourth slot");
    fm_damage(slot_of(5u));
    CHECK(append_n(3u) == 0 && holds(3u) && holds(2u), "damaged header passed over");
}

static void test_bad_cells(void)
{
    fm_new();
    (void)append_n(1u);
    fm.bad_cell[(1u * JRN_SLOT_BYTES) / FLASH_WORD_BYTES + 2u] = 1u;            /* data of slot 1   */
    fm.bad_cell[(2u * JRN_SLOT_BYTES) / FLASH_WORD_BYTES] = 1u;                 /* header of slot 2 */
    CHECK(append_n(2u) == 0 && holds(2u) && holds(1u), "two bad slots: the next one is used");
    CHECK(fm.erases[1] == 0u, "no erase for it");
    for (uint32_t s = 4u; s < JRN_PER_SECTOR; ++s) fm.bad_cell[s * JRN_SLOT_BYTES / FLASH_WORD_BYTES] = 1u;
    CHECK(append_n(3u) == 0 && holds(3u) && holds(2u) && fm.erases[1] == 1u, "the rest of the sector bad: the other sector");
    memset(fm.bad_cell, 1, sizeof fm.bad_cell);
    CHECK(append_n(4u) == -1 && holds(3u), "nothing can be written: refused, the last record intact");
    CHECK(append_n(4u) == -1 && holds(3u), "and again");
}

/* ------------------------------------------------------------ cfg_store.c on the journal */
static void image_n(cfg_image_t *im, uint32_t n)
{
    float v[PARAM_COUNT];
    memset(im, 0, sizeof *im);
    for (int i = 0; i < PARAM_COUNT; ++i) v[i] = (float)n + (float)i;
    cfg_params_put(im, v);
    snprintf(im->name, sizeof im->name, "drone %u", n);
    im->batt_used_mah = (float)n;
}

static int cfg_is(uint32_t n)
{
    cfg_image_t want, got;
    image_n(&want, n);
    if (cfg_load(&got) != 0 || got.version != CFG_VERSION) return 0;
    want.magic = got.magic; want.version = got.version; want.size = got.size; want.seq = got.seq;
    return memcmp(&want, &got, sizeof got) == 0;
}
static int cfg_save_n(uint32_t n) { cfg_image_t im; image_n(&im, n); im.seq = n - 1u; return cfg_save(&im); }

static int cfg_save_cut(uint32_t n, uint32_t step, fm_cut_t kind)
{
    if (setjmp(fm_power_lost)) return 1;
    fm_cut_at(step, kind);
    CHECK(cfg_save_n(n) == 0, "image %u without a cut", n);
    fm_power_on();
    return 0;
}

static uint32_t cfg_cuts(uint32_t n)
{
    static fm_flash_t kept;
    uint32_t cuts = 0u;
    kept = fm;
    for (int kind = 0; kind < FM_CUT_KINDS; ++kind)
        for (uint32_t step = 1u;; ++step) {
            fm = kept;
            if (!cfg_save_cut(n, step, (fm_cut_t)kind)) break;
            cuts++;
            CHECK(cfg_is(n) || cfg_is(n - 1u), "image %u cut at step %u kind %d: both lost", n, step, kind);
            CHECK(cfg_save_n(n + 1u) == 0 && cfg_is(n + 1u), "image %u after a cut", n + 1u);
        }
    fm = kept;
    return cuts;
}

static uint32_t test_cfg_store(void)
{
    cfg_image_t im;
    uint32_t cuts = 0u;
    fm_new();
    CHECK(cfg_load(&im) == -1, "new chip: defaults");
    for (uint32_t n = 1; n <= 200u; ++n) {
        if (n == 2u || n == 20u || n == 33u || n == 65u || n == 97u) cuts += cfg_cuts(n);       /* 33, 65, 97: after an erase */
        CHECK(cfg_save_n(n) == 0 && cfg_is(n), "image %u", n);
    }
    CHECK(cfg_load(&im) == 0 && im.seq == 200u, "sequence of cfg_store");
    fm_damage(slot_of(200u) + 64u);
    CHECK(cfg_is(199u), "newest image damaged: the one before");
    CHECK(cfg_save_n(201u) == 0 && cfg_is(201u), "and saved again");
    return cuts;
}

/* the sequence number of the journal goes over 2^32 */
static void test_sequence_wrap(void)
{
    uint8_t b[LEN];
    uint32_t h[8] = { 0x314A4341u, 1u, LEN, 0xFFFFFFFEu, 0u, 0u, 0u, 0u }, w[8];
    fm_new();
    fill(b, LEN, 1u);
    h[4] = crc32(b, LEN);
    h[7] = crc32(h, 28u);
    (void)nvm_program(0u, h);
    for (uint32_t i = 0; i < LEN; i += 32u) {
        memset(w, 0xFF, sizeof w);
        memcpy(w, b + i, LEN - i < 32u ? LEN - i : 32u);
        (void)nvm_program(32u + i, w);
    }
    CHECK(holds(1u), "a record made by hand: the format is the documented one");
    for (uint32_t n = 2; n <= 6u; ++n) CHECK(append_n(n) == 0 && holds(n) && holds(n - 1u), "over the wrap, record %u", n);
}

int main(void)
{
    test_basic();
    test_many();
    uint32_t cuts = test_cuts(140u, 32u);
    test_worn_out();
    test_ecc();
    test_foreign_content();
    test_stray_words();
    test_bad_cells();
    cuts += test_cfg_store();
    test_sequence_wrap();
    CHECK(fm_violations == 0u, "%u times a rule of the flash was broken", fm_violations);
    printf("journal: %d passed, %d failed (%u power cuts, more with a second one)\n", s_pass, s_fail, cuts);
    return s_fail ? 1 : 0;
}
