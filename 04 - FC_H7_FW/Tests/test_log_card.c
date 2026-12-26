/**
 * @file  test_log_card.c
 * @brief The flight log on a simulated microSD card: app/sd_card.c, app/log_file.c, FatFs and the LogTask of App/.
 *
 * The card answers to commands, as the real one. Loss of supply in the middle of a write, card pulled out in flight, cards
 * that cannot be used, and the files of the user, which must never change.
 *   ./log_card_test IMAGE   also writes an empty card for the emulator (Tests/renode)
 */
#include "sd_card.h"
#include "log_file.h"
#include "log_task.h"
#include "log_feed.h"
#include "log_queue.h"
#include "fc_core.h"
#include "params.h"
#include "diskio.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ the card */
#define MB      2048u                       /* blocks */
#define BLOCKS  (48u * MB)
static uint8_t *s_img;
static struct {
    uint8_t  in, old, app, fast, state;     /* old: byte addresses, no CMD8 */
    uint32_t serial, start_polls, polls, busy, writes, reads, read_fails_at, dies_at;      /* dies_at: number of the write in which it dies */
    uint8_t  sticks;                        /* a write that never ends */
    uint8_t  fail_status, whole;            /* whole: the block of the lost write stays as it was */
} C;
static uint32_t s_ms;

static void start(void) { C.state = 0u; C.app = 0u; C.fast = 0u; C.polls = 0u; }
static void full_speed(void) { C.fast = 1u; }
static int32_t cmd(uint8_t c, uint32_t arg, sd_resp_t kind, uint32_t r[4])
{
    if (!C.in) return -1;
    const uint8_t app = C.app;
    C.app = 0u;
    memset(r, 0, 16);
    switch (c) {
    case 0u:  CHECK(kind == SD_R_NONE && !C.fast, "CMD0"); C.state = 0u; return 0;
    case 8u:  if (C.old) return -1; r[0] = arg; return 0;
    case 55u: C.app = 1u; r[0] = C.old && !C.polls ? 1u << 22 : 0x120u; return 0;
    case 41u:
        CHECK(app && kind == SD_R_SHORT_NO_CRC, "ACMD41 after CMD55");
        r[0] = 0x00FF8000u;
        if (C.polls++ >= C.start_polls) { r[0] |= 1u << 31; if (!C.old) { CHECK(arg & (1u << 30), "HCS"); r[0] |= 1u << 30; } }
        return 0;
    case 2u:  CHECK(kind == SD_R_LONG, "CID"); r[0] = 0x03534453u; r[2] = C.serial; return 0;
    case 3u:  r[0] = 0xB3680500u; return 0;
    case 7u:  if (arg != 0xB3680000u) return -1; C.state = 4u; r[0] = 0x700u; return 0;
    case 16u: r[0] = 0x900u; return arg == 512u ? 0 : -1;
    case 13u:
        if (arg != 0xB3680000u) return -1;
        r[0] = C.fail_status ? 0x900u | 1u << 19 : C.busy ? 0xE00u : 0x900u;
        if (C.busy) C.busy--;
        return 0;
    default:  CHECK(0, "command %u", c); return -1;
    }
}
static uint8_t *at(uint32_t arg)
{
    CHECK(C.fast && C.state == 4u && !C.busy, "a transfer needs a selected card that is not busy");
    const uint32_t b = C.old ? arg / 512u : arg;
    CHECK(b < BLOCKS && (!C.old || arg % 512u == 0u), "block %u", b);
    return &s_img[512u * (b % BLOCKS)];
}
static int32_t rd(uint32_t arg, uint8_t *d) { if (!C.in || ++C.reads == C.read_fails_at) return -1; memcpy(d, at(arg), 512u); return 0; }
static int32_t wr(uint32_t arg, const uint8_t *d)
{
    if (!C.in) return -1;
    uint8_t *const p = at(arg);
    if (++C.writes == C.dies_at) { if (!C.whole) { memcpy(p, d, 100u); memset(p + 100, 0x5A, 412u); } C.in = 0u; return -1; }    /* half written */
    memcpy(p, d, 512u);
    C.busy = C.sticks ? 100000u : 1u;
    return 0;
}
static void     delay(uint32_t ms) { s_ms += ms; }
static uint32_t now_ms(void) { return s_ms; }

/* ------------------------------------------------------------ what the LogTask needs from the flight core */
static uint8_t s_armed;
void fc_snapshot(fc_state_t *s) { memset(s, 0, sizeof *s); s->armed = s_armed; }

/* ------------------------------------------------------------ the PC: format, files */
static FATFS   s_pc;
static FIL     s_pf;
static uint8_t s_user[100000];

/* the format needs the size of the card; the firmware does not */
DRESULT pc_ioctl(BYTE drive, BYTE c, void *d);
DRESULT pc_ioctl(BYTE drive, BYTE c, void *d)
{
    if (c == GET_SECTOR_COUNT) { *(LBA_t *)d = BLOCKS; return RES_OK; }
    if (c == GET_BLOCK_SIZE) { *(DWORD *)d = 1u; return RES_OK; }
    return disk_ioctl(drive, c, d);
}

static void pc_on(void)  { C.in = 1u; C.dies_at = 0u; C.busy = 0u; CHECK(sd_open() == 0 && f_mount(&s_pc, "", 1) == FR_OK, "PC: mount"); }
static void pc_off(void) { (void)f_mount(NULL, "", 0); }
static void format(BYTE kind)
{
    static uint8_t work[4096];
    const MKFS_PARM p = { kind, 0, 0, 0, kind == FM_FAT ? 0u : 512u };
    memset(s_img, 0, 512u * BLOCKS);
    C.in = 1u; C.serial++;
    CHECK(sd_open() == 0, "PC: card");
    const FRESULT r = f_mkfs("", &p, work, sizeof work);
    CHECK(r == FR_OK, "PC: format %u: %d", kind, r);
}
static void pc_write(const char *name, uint32_t bytes)
{
    UINT n;
    CHECK(f_open(&s_pf, name, FA_WRITE | FA_CREATE_ALWAYS) == FR_OK, "PC: %s", name);
    for (uint32_t k = 0; k < bytes; k += n) if (f_write(&s_pf, s_user, bytes - k < sizeof s_user ? bytes - k : sizeof s_user, &n) != FR_OK || !n) break;
    CHECK(f_close(&s_pf) == FR_OK, "PC: close");
}
static uint8_t user_file_ok(void)
{
    static uint8_t b[sizeof s_user];
    UINT n = 0;
    pc_on();
    const uint8_t ok = f_open(&s_pf, "HOLIDAY.JPG", FA_READ) == FR_OK && f_read(&s_pf, b, sizeof b, &n) == FR_OK &&
                       n == sizeof b && memcmp(b, s_user, n) == 0;
    (void)f_close(&s_pf);
    pc_off();
    return ok;
}
static FSIZE_t pc_size(const char *name)
{
    FILINFO i;
    pc_on();
    const FRESULT r = f_stat(name, &i);
    pc_off();
    return r == FR_OK ? i.fsize : 0u;
}

/* ------------------------------------------------------------ the FC */
static void power_on(void)
{
    static const log_task_cfg_t c = { .hw_rev = 'N', .fw = { 0, 36, 0 }, .open = log_file_open, .present = sd_present };
    static const sd_hw_t hw = { start, full_speed, cmd, rd, wr, delay, now_ms };
    sd_init(&hw);
    params_defaults();
    logf_set_clock(now_ms);
    s_armed = 0u;
    log_task_init(&c);
}
static void step(void)
{
    static const float q[4] = { 1, 0, 0, 0 }, v[3] = { 0, 0, 1 };
    logf_att(s_ms, q, v, v);
    s_ms += 20u;
    log_task_step(s_ms);
}
static void run(uint32_t ms) { for (const uint32_t t0 = s_ms; s_ms - t0 < ms;) step(); }
static void fly(uint32_t ms) { s_armed = 1u; run(ms); s_armed = 0u; run(1500u); }

/* records of a log; -1 if a sector or a record is wrong. The last record may be cut */
static int records(const log_entry_t *e)
{
    static uint8_t s[LOG_SECTOR];
    int n = 0;
    if (!e) return -1;
    for (uint32_t k = 0; k < e->nsect; ++k) {
        log_sector_hdr_t h;
        if (log_read(e->id, k * LOG_SECTOR, s, LOG_SECTOR) != 0) return -1;
        memcpy(&h, s, sizeof h);
        if (h.magic != LOG_MAGIC || h.log_id != e->id || h.seq != k) return -1;
        for (uint32_t i = LOG_HDR_SIZE; i + 3u < LOG_SECTOR && s[i] != 0xFFu; i += 3u + s[i + 1u], ++n)
            if (i + 2u + s[i + 1u] >= LOG_SECTOR || log_crc8(&s[i], 2u + s[i + 1u]) != s[i + 2u + s[i + 1u]])
                return k + 1u == e->nsect && s[LOG_SECTOR - 1u] == 0xFFu ? n : -1;       /* cut by the loss of the card */
    }
    return n;
}

/* ------------------------------------------------------------ */
static void test_cards(void)
{
    static const struct { BYTE fmt; uint8_t old; const char *name; } k[] = {
        { FM_FAT32, 0, "FAT32" }, { FM_FAT32 | FM_SFD, 0, "FAT32, no partitions" }, { FM_FAT, 1, "FAT16, old card" } };
    for (unsigned i = 0; i < 3u; ++i) {
        C.old = k[i].old; C.start_polls = 20u;
        format(k[i].fmt); pc_on(); pc_write("HOLIDAY.JPG", sizeof s_user); pc_off();
        power_on();
        run(100u);
        CHECK(log_file_state() == LOG_CARD_OK && log_task_pct() == 0u && log_count() == 0u, "%s: state %d", k[i].name, log_file_state());
        CHECK(!s_armed && !log_is_open(), "nothing recorded on the ground");
        fly(10000u);
        fly(5000u);
        CHECK(log_count() == 2u && records(log_entry(0)) > 540 && records(log_entry(1)) > 290, "%s: %u logs", k[i].name, log_count());
        power_on(); run(100u);
        CHECK(log_count() == 2u && records(log_entry(0)) > 540, "%s: after a power cycle", k[i].name);
        CHECK(pc_size("ACWING.LOG") == LOG_FILE_BYTES && pc_size("ACWING.NEW") == 0u && user_file_ok(), "%s: the files", k[i].name);
    }
    C.old = 0u; C.start_polls = 0u;
}

/* the bytes of the file, as the PC copies it, are the ring of sectors */
static void test_file_is_the_ring(void)
{
    log_sector_hdr_t h; UINT n = 0;
    pc_on();
    CHECK(f_open(&s_pf, "ACWING.LOG", FA_READ) == FR_OK && f_read(&s_pf, &h, sizeof h, &n) == FR_OK && n == sizeof h, "open");
    CHECK(h.magic == LOG_MAGIC && h.serial == 1u && h.log_id == 1u, "the first sector is at the start of the file");
    (void)f_close(&s_pf);
    pc_off();
}

static void test_no_card(void)
{
    C.in = 0u;
    power_on();
    fly(12000u);
    CHECK(log_task_pct() == 0xFFu && log_file_state() == LOG_CARD_NONE, "no card");
    format(FM_FAT32);
    run(6000u);
    CHECK(log_task_pct() == 0u, "a card put in later is found");
    C.in = 0u;
    run(6000u);
    CHECK(log_task_pct() == 0xFFu, "taken out on the ground: seen without a flight");
    C.in = 1u; C.start_polls = 100000u;
    run(6000u);
    { const uint32_t t0 = s_ms; (void)sd_open(); CHECK(s_ms - t0 >= SD_START_MS && s_ms - t0 < SD_START_MS + 20u, "it is given 1 s"); }
    CHECK(log_file_state() == LOG_CARD_NONE, "a card that never starts");
    C.start_polls = 0u;
}

static void test_pulled_in_flight(void)
{
    format(FM_FAT32); power_on(); run(100u);
    s_armed = 1u; run(5000u);
    C.in = 0u; run(300u);
    CHECK(log_task_pct() == 0xFFu, "seen at once");
    const uint32_t t0 = s_ms;
    run(1000u);
    CHECK(s_ms - t0 < 1100u, "no waiting without a card");
    C.in = 1u; run(6000u);
    CHECK(log_task_pct() != 0xFFu && log_is_open(), "recording again, still in flight");
    run(3000u); s_armed = 0u; run(1500u);
    CHECK(log_count() == 2u && records(log_entry(0)) > 200 && records(log_entry(1)) > 140, "both parts: %u, %d and %d", log_count(), records(log_entry(0)), records(log_entry(1)));
    s_armed = 1u; run(1000u);
    C.fail_status = 1u; run(300u); C.fail_status = 0u;
    CHECK(log_task_pct() == 0xFFu, "a write that the card reports as failed");
}

/* a card that stays busy: one wait, then no other access until it is started again */
static void test_stuck_busy(void)
{
    format(FM_FAT32); power_on(); run(100u);
    s_armed = 1u; run(1000u);
    C.sticks = 1u;
    const uint32_t t0 = s_ms;
    for (unsigned i = 0; i < 100u; ++i) step();
    CHECK(s_ms - t0 < 2000u + SD_BUSY_MS + 20u && s_ms - t0 > 2000u + SD_BUSY_MS - 20u, "lost %u ms", (unsigned)(s_ms - t0 - 2000u));
    CHECK(log_task_pct() == 0xFFu && sd_slowest_ms() >= SD_BUSY_MS, "given up");
    C.sticks = 0u; C.busy = 0u; run(6000u);
    CHECK(log_is_open(), "started again");
}

/* one read that fails while the list of logs is made: the card is not taken for an empty one */
static void test_read_error_at_start(void)
{
    format(FM_FAT32); power_on(); run(100u); fly(20000u); fly(20000u);
    const uint16_t n = log_entry(1)->nsect;
    C.reads = 0u;
    power_on(); run(100u);
    const uint32_t all = C.reads;
    for (uint32_t k = 1; k < 100u; ++k) {
        /* the file system, the list of the logs, the first headers */
        C.reads = 0u; C.read_fails_at = k < 40u ? k : k < 60u ? all - (k - 40u) : all - LOG_FILE_BYTES / LOG_SECTOR - 40u + (k - 60u);
        power_on(); step();
        CHECK(log_task_pct() == 0xFFu, "read %u of %u", (unsigned)C.read_fails_at, (unsigned)all);
        C.read_fails_at = 0u;
        run(6000u);
        CHECK(log_task_pct() != 0xFFu && log_count() == 2u && log_entry(1)->nsect == n, "read %u: pct %u, state %d, %u logs, %u sectors of %u", (unsigned)k, log_task_pct(), log_file_state(), log_count(), log_count() ? log_entry((uint8_t)(log_count() - 1u))->nsect : 0u, n);
    }
}

static void test_refused(void)
{
    format(FM_FAT32); memset(s_img, 0, 512u * BLOCKS);
    power_on(); run(100u);
    CHECK(log_file_state() == LOG_CARD_FORMAT, "no format");
    const uint32_t w = C.writes, r = C.reads;
    run(30000u);
    CHECK(C.writes == w && C.reads == r && log_file_state() == LOG_CARD_FORMAT, "not examined again, never written");

    format(FM_FAT32); pc_on(); pc_write("HOLIDAY.JPG", sizeof s_user); pc_write("FILM.MP4", 36u * 1024u * 1024u); pc_off();
    run(6000u);
    CHECK(log_file_state() == LOG_CARD_FULL && pc_size("ACWING.NEW") == 0u && pc_size("FILM.MP4") == 36u * 1024u * 1024u && user_file_ok(),
          "full: state %d", log_file_state());

    /* a copy that the PC wrote in pieces */
    format(FM_FAT32); pc_on();
    {
        static FIL f[2];
        UINT n;
        CHECK(f_open(&f[0], "ACWING.LOG", FA_WRITE | FA_CREATE_ALWAYS) == FR_OK && f_open(&f[1], "OTHER", FA_WRITE | FA_CREATE_ALWAYS) == FR_OK, "PC");
        for (unsigned i = 0; i < 40u; ++i) (void)f_write(&f[i & 1u], s_user, sizeof s_user, &n);
        CHECK(f_close(&f[0]) == FR_OK && f_close(&f[1]) == FR_OK, "PC");
    }
    pc_off();
    power_on(); run(100u);
    CHECK(log_file_state() == LOG_CARD_BAD_FILE && pc_size("ACWING.LOG") == 20u * sizeof s_user, "in pieces: state %d", log_file_state());

    format(FM_FAT32); pc_on(); pc_write("ACWING.LOG", 1000u); pc_off();
    run(6000u);
    CHECK(log_file_state() == LOG_CARD_BAD_FILE && pc_size("ACWING.LOG") == 1000u, "too small");
}

/* sectors of old logs in the free space must not come back */
static void test_old_sectors(void)
{
    format(FM_FAT32); power_on(); run(100u); fly(20000u);
    pc_on(); CHECK(f_unlink("ACWING.LOG") == FR_OK, "PC: delete"); pc_off();
    power_on(); run(100u);
    CHECK(log_file_state() == LOG_CARD_OK && log_count() == 0u, "%u logs of a deleted file", log_count());
}

/* The supply goes at any point of the making of the file. The block of the lost write keeps its old content: in half, it could
 * take the names of other files with it, as with every FAT card. It is why the file is made only once */
static void test_loss_while_making(const uint8_t *clean)
{
    memcpy(s_img, clean, 512u * BLOCKS);
    C.in = 1u; C.dies_at = 0u; C.writes = 0u; C.whole = 1u;
    power_on(); run(100u);
    const uint32_t all = C.writes;
    CHECK(all > 4096u && all < 6000u, "%u writes to make the file", (unsigned)all);
    unsigned bad = 0;
    for (uint32_t n = 1; n <= all; n += n > 45u && n < all - 20u ? 487u : 1u) {
        memcpy(s_img, clean, 512u * BLOCKS);
        C.in = 1u; C.busy = 0u; C.writes = 0u; C.dies_at = n;
        power_on(); run(100u);
        C.in = 1u; C.busy = 0u; C.dies_at = 0u;
        power_on(); run(100u);
        const log_card_t s = log_file_state();
        if (s == LOG_CARD_OK && (log_count() != 0u || pc_size("ACWING.LOG") != LOG_FILE_BYTES)) { bad++; printf("write %u: %u logs\n", (unsigned)n, log_count()); }
        if (s != LOG_CARD_OK) { printf("write %u of %u: state %d\n", (unsigned)n, (unsigned)all, s); bad++; }
        if (!user_file_ok()) { bad++; printf("write %u: file of the user\n", (unsigned)n); }
    }
    CHECK(bad == 0u, "%u bad", bad);
    C.whole = 0u;
}

/* and while a flight is recorded: the logs before it and the file system are as before */
static void test_loss_in_flight(uint8_t *work)
{
    format(FM_FAT32); pc_on(); pc_write("HOLIDAY.JPG", sizeof s_user); pc_off();
    power_on(); run(100u); fly(10000u);
    const int before = records(log_entry(0));
    memcpy(work, s_img, 512u * BLOCKS);
    for (uint32_t n = 1; n <= 60u; ++n) {
        memcpy(s_img, work, 512u * BLOCKS);
        C.in = 1u; C.busy = 0u; C.writes = 0u; C.dies_at = 0u;
        power_on(); run(100u);
        C.dies_at = C.writes + n;
        s_armed = 1u; run(12000u);
        CHECK(!C.in || log_is_open(), "it died");
        C.in = 1u; C.busy = 0u; C.dies_at = 0u;
        power_on(); run(100u);
        CHECK(log_count() >= 1u && log_count() <= 2u && records(log_find(1u)) == before, "write %u: the first flight", (unsigned)n);
        fly(2000u);
        const log_entry_t *const e = log_entry((uint8_t)(log_count() - 1u));
        CHECK(e && records(e) > 100, "write %u: the next flight is recorded", (unsigned)n);
        CHECK(user_file_ok(), "write %u: file of the user", (unsigned)n);
    }
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    s_img = malloc(512u * BLOCKS);
    uint8_t *const work = malloc(512u * BLOCKS), *const clean = malloc(512u * BLOCKS);
    if (!s_img || !work || !clean) return 2;
    for (uint32_t i = 0; i < sizeof s_user; ++i) s_user[i] = (uint8_t)(i * 7u + (i >> 8));
    C.in = 1u;
    power_on();
    if (argc > 1) {
        format(FM_FAT32);
        FILE *const f = fopen(argv[1], "wb");
        const int ok = f && fwrite(s_img, 512u, BLOCKS, f) == BLOCKS;
        free(s_img); free(work); free(clean);
        return !f || fclose(f) != 0 || !ok;
    }
    test_cards();
    test_file_is_the_ring();
    test_no_card();
    test_pulled_in_flight();
    test_stuck_busy();
    test_read_error_at_start();
    test_refused();
    test_old_sectors();
    format(FM_FAT32); pc_on(); pc_write("HOLIDAY.JPG", sizeof s_user); pc_off();
    memcpy(clean, s_img, 512u * BLOCKS);
    test_loss_while_making(clean);
    test_loss_in_flight(work);
    printf("log on the card: %d checks, %d failed\n", s_checks, s_fail);
    free(s_img); free(work); free(clean);
    return s_fail != 0;
}
