/**
 * @file  test_raw_log.c
 * @brief The raw record of the IMUs on a card in RAM: app/raw_log.c, app/card_file.c and FatFs.
 *
 * Every burst given is found again in the file, in order; a slow card loses none, a dead one is counted; the ring goes over its
 * end and over a loss of supply; the file is made only on the ground and only when it is asked for.
 *   ./raw_log_test FILE   also writes an ACWING.RAW for the test of the PC tool
 */
#include "raw_log.h"
#include "log_file.h"
#include "log_format.h"
#include "params.h"
#include "sd_card.h"
#include "diskio.h"
#include "ff.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ------------------------------------------------------------ the card */
#define BLOCKS (48u * 2048u)
static uint8_t  s_img[512u * BLOCKS];
static uint32_t s_ms, s_cyc, s_starts = 1u, s_writes, s_dies_at;
static uint8_t  s_in = 1u;
static log_card_t s_log = LOG_CARD_OK;

int32_t  sd_open(void)    { s_starts++; return s_in ? 0 : -1; }
uint32_t sd_starts(void)  { return s_starts; }
uint32_t sd_id(void)      { return 0x1234u; }
uint8_t  sd_present(void) { return s_in; }
int32_t  sd_read(uint32_t b, uint8_t *d) { if (!s_in || b >= BLOCKS) return -1; memcpy(d, &s_img[512u * b], 512u); return 0; }
int32_t  sd_write(uint32_t b, const uint8_t *d)
{
    if (!s_in || b >= BLOCKS) return -1;
    if (++s_writes == s_dies_at) { memcpy(&s_img[512u * b], d, 100u); s_in = 0u; return -1; }
    memcpy(&s_img[512u * b], d, 512u);
    return 0;
}
log_card_t log_file_state(void) { return s_log; }

DRESULT pc_ioctl(BYTE drive, BYTE c, void *d);
DRESULT pc_ioctl(BYTE drive, BYTE c, void *d)
{
    if (c == GET_SECTOR_COUNT) { *(LBA_t *)d = BLOCKS; return RES_OK; }
    if (c == GET_BLOCK_SIZE) { *(DWORD *)d = 1u; return RES_OK; }
    return disk_ioctl(drive, c, d);
}
static void format(void)
{
    static uint8_t work[4096];
    const MKFS_PARM p = { FM_FAT32, 0, 0, 0, 512u };
    memset(s_img, 0, sizeof s_img);
    s_in = 1u; s_dies_at = 0u; s_starts++;
    CHECK(f_mkfs("", &p, work, sizeof work) == FR_OK, "format");
}
/* the file as a PC copies it; its size, 0 = none */
static uint8_t s_file[RAW_FILE_BYTES];
static uint32_t pc_copy(const char *name)
{
    static FATFS fs; static FIL f;
    UINT n = 0;
    (void)f_mount(&fs, "", 1);
    if (f_open(&f, name, FA_READ) == FR_OK) { (void)f_read(&f, s_file, sizeof s_file, &n); (void)f_close(&f); }
    (void)f_mount(NULL, "", 0);
    return n;
}

/* ------------------------------------------------------------ the FC */
static uint32_t cyc(void) { return s_cyc; }
static uint32_t ms(void)  { return s_ms; }
static void power_on(void)
{
    static const raw_info_t info = { .fw = { 0, 52, 0 }, .hw_rev = 'A', .cycles_hz = 400000000u, .odr_hz = 1920u,
        .gyro_udps = { 14000u, 14000u }, .acc_ug = { 488u, 976u }, .gy_lpf1 = 2u, .xl_lpf2 = 4u,
        .map = { { 0, 1, 0, 1, 0, 0, 0, 0, -1 }, { 1, 0, 0, 0, -1, 0, 0, 0, -1 } } };
    s_in = 1u; s_dies_at = 0u; s_starts++;
    raw_log_init(&info, cyc, ms);
}
static void set_mode(float m) { uint8_t why; CHECK(params_set(122u, m, &why) == 0u, "rawLog"); }

static uint32_t s_given[2];                /* bursts put, per IMU */
static void burst(uint8_t imu, uint8_t armed_hz190)
{
    uint8_t w[28];
    const uint32_t k = s_given[imu]++;
    for (uint32_t i = 0; i < 4u; ++i) {
        w[7u * i] = (uint8_t)(((i & 1u ? 2u : 1u) << 3) | (((2u * k + i / 2u) & 3u) << 1));       /* gyro, accelerometer; counter of the sample */
        const int16_t v = (int16_t)(armed_hz190 ? (((2u * k + i / 2u) % 10u) < 5u ? 300 : -300) : 0);     /* a line at a tenth of the rate */
        const int16_t xyz[3] = { v, (int16_t)k, (int16_t)imu };
        memcpy(&w[7u * i + 1u], xyz, 6u);
    }
    raw_log_put(imu, w, 4u, s_cyc);
}
/* 1 ms steps of the ImuTask (960 bursts/s as 1 per ms), the LogTask every `every` ms */
static void run(uint32_t t, uint8_t armed, uint32_t every)
{
    for (uint32_t i = 0; i < t; ++i) {
        s_ms++; s_cyc += 400000u;
        burst(0u, armed); burst(1u, armed);
        if (s_ms % every == 0u) raw_log_step(s_ms, armed);
    }
}

/* ------------------------------------------------------------ the reader: blocks of one session in the order of n */
typedef struct { uint32_t blocks, bursts[2], infos, lost, gaps, bad; int32_t first_y, last_y; } got_t;
static got_t read_back(uint16_t session)
{
    got_t g = { .first_y = -1, .last_y = -1 };
    const uint32_t places = RAW_FILE_BYTES / RAW_BLOCK - 1u;
    raw_file_t f;
    memcpy(&f, s_file, sizeof f);
    if (f.magic != RAW_FILE_MAGIC) { g.bad++; return g; }
    uint32_t top = 0u;
    for (uint32_t i = 1; i <= places; ++i) { raw_hdr_t h; memcpy(&h, &s_file[i * 512u], sizeof h); if (h.magic == RAW_BLOCK_MAGIC && h.id == f.id && h.n >= top) top = h.n + 1u; }
    int seq = -1;
    for (uint32_t n = top > places ? top - places : 0u; n < top; ++n) {
        uint8_t *const b = &s_file[(1u + n % places) * 512u];
        raw_hdr_t h;
        memcpy(&h, b, sizeof h);
        if (h.magic != RAW_BLOCK_MAGIC || h.n != n) { g.gaps++; continue; }
        if (h.session != session) continue;
        const uint16_t c = h.crc;
        h.crc = 0u; memcpy(b, &h, sizeof h);
        if (log_crc16(b, 512u) != c || h.used > 512u - sizeof h) g.bad++;
        h.crc = c; memcpy(b, &h, sizeof h);
        g.blocks++;
        g.lost = h.lost;
        for (uint32_t at = 0; at + sizeof(raw_chunk_t) <= h.used;) {
            raw_chunk_t k;
            memcpy(&k, b + sizeof h + at, sizeof k);
            const uint8_t *const d = b + sizeof h + at + sizeof k;
            at += sizeof k + k.len;
            if (at > h.used) { g.bad++; break; }
            if (k.kind == RAW_INFO) { g.infos++; g.bad += k.len != sizeof(raw_info_t); continue; }
            if (k.kind > 1u || k.len != 28u) { g.bad++; break; }
            g.bursts[k.kind]++;
            if (k.kind) continue;
            if (seq >= 0 && k.seq != (uint8_t)(seq + 1)) g.gaps++;
            seq = k.seq;
            int16_t y; memcpy(&y, &d[3], 2);
            if (g.first_y < 0) g.first_y = (uint16_t)y;
            g.last_y = (uint16_t)y;
        }
    }
    return g;
}

/* ------------------------------------------------------------ */
static void test_flight(void)
{
    raw_state_t st;
    format(); params_defaults(); power_on();
    run(3000u, 0u, 10u);
    CHECK(pc_copy(RAW_FILE_NAME) == 0u, "off from the factory: no file");
    run(100u, 1u, 10u);
    set_mode(1.0f);
    run(3000u, 1u, 10u);
    raw_log_state(&st);
    CHECK(!st.recording && pc_copy(RAW_FILE_NAME) == 0u, "changed in flight: not before the next one");
    s_log = LOG_CARD_NONE; run(2000u, 0u, 10u);
    CHECK(pc_copy(RAW_FILE_NAME) == 0u, "the flight log starts the card");
    s_log = LOG_CARD_OK; run(2000u, 0u, 10u);
    raw_log_state(&st);
    CHECK(pc_copy(RAW_FILE_NAME) == RAW_FILE_BYTES && st.file == LOG_CARD_OK && !st.recording, "made on the ground, state %d", st.file);

    run(5000u, 1u, 10u);
    run(3000u, 0u, 10u);
    raw_log_state(&st);
    (void)pc_copy(RAW_FILE_NAME);
    const got_t g = read_back(1u);
    CHECK(st.session == 1u && !st.recording && st.lost == 0u, "session %u, lost %u", st.session, (unsigned)st.lost);
    CHECK(g.bad == 0u && g.gaps == 0u && g.lost == 0u && g.infos >= 1u, "bad %u gaps %u infos %u", (unsigned)g.bad, (unsigned)g.gaps, (unsigned)g.infos);
    CHECK(g.bursts[0] >= 5980u && g.bursts[0] <= 6020u && g.bursts[0] - g.bursts[1] <= 1u, "flight and 1 s after: %u and %u bursts", (unsigned)g.bursts[0], (unsigned)g.bursts[1]);
    CHECK((uint16_t)(g.last_y - g.first_y) + 1u == g.bursts[0], "all of them");
}

/* the card stops: 250 ms cost nothing, 3 s are counted and the recording goes on */
static void test_slow_card(void)
{
    raw_state_t st;
    run(1000u, 1u, 10u);
    run(250u, 1u, 100000u);
    run(1000u, 1u, 10u);
    raw_log_state(&st);
    CHECK(st.lost == 0u && st.ring_max > 30u && st.ring_max < RAW_RING, "250 ms: lost %u, %u blocks waiting", (unsigned)st.lost, (unsigned)st.ring_max);
    run(3000u, 1u, 100000u);
    run(1000u, 1u, 10u);
    raw_log_state(&st);
    CHECK(st.lost > 1000u && st.recording, "3 s: lost %u", (unsigned)st.lost);
    run(3000u, 0u, 10u);
    (void)pc_copy(RAW_FILE_NAME);
    const got_t g = read_back(2u);
    CHECK(g.bad == 0u && g.gaps == 1u && g.lost == st.lost, "one gap: %u, lost %u of %u", (unsigned)g.gaps, (unsigned)g.lost, (unsigned)st.lost);
}

/* over the end of the file, and on after a power cycle */
static void test_ring(void)
{
    set_mode(2.0f);
    run(60000u, 0u, 10u);                                      /* the file holds about 25 s */
    set_mode(0.0f);
    run(100u, 0u, 10u);
    (void)pc_copy(RAW_FILE_NAME);
    got_t g = read_back(3u);
    CHECK(g.blocks == RAW_FILE_BYTES / 512u - 1u && g.bad == 0u && g.gaps == 0u && g.infos >= 1u, "full: %u blocks, %u bad, %u gaps, %u infos",
          (unsigned)g.blocks, (unsigned)g.bad, (unsigned)g.gaps, (unsigned)g.infos);
    CHECK((uint16_t)(s_given[0] - 1u - (uint16_t)g.last_y) <= 101u, "the newest are there");
    const uint32_t before = g.blocks;
    power_on(); set_mode(2.0f);
    run(3000u, 0u, 10u); set_mode(0.0f); run(100u, 0u, 10u);
    (void)pc_copy(RAW_FILE_NAME);
    g = read_back(4u);
    CHECK(g.bursts[0] > 2900u && g.bad == 0u && g.gaps == 0u, "after a power cycle a new session: %u bursts", (unsigned)g.bursts[0]);
    g = read_back(3u);
    CHECK(g.blocks < before && g.blocks > before / 2u && g.bad == 0u && g.gaps == 0u, "and the oldest blocks of the one before are gone");
}

/* the number after the last block on the card */
static uint32_t newest(void)
{
    raw_file_t f;
    uint32_t top = 0u;
    (void)pc_copy(RAW_FILE_NAME);
    memcpy(&f, s_file, sizeof f);
    for (uint32_t i = 512u; i < RAW_FILE_BYTES; i += 512u) { raw_hdr_t h; memcpy(&h, &s_file[i], sizeof h); if (h.magic == RAW_BLOCK_MAGIC && h.id == f.id && h.n >= top) top = h.n + 1u; }
    return top;
}

/* supply lost at any write, the first block of a turn too: what was there stays, the next recording is found */
static void test_loss(void)
{
    const uint32_t places = RAW_FILE_BYTES / 512u - 1u;
    unsigned bad = 0, first = 0;
    for (uint32_t k = 0; k < 40u; ++k) {
        raw_state_t st;
        power_on(); set_mode(2.0f);
        run(20u, 0u, 10u);
        s_dies_at = s_writes + 1u + k * (places / 37u);
        if (k >= 38u) {                                        /* the first block of a turn */
            const uint32_t top = newest();
            s_dies_at = s_writes + places - top % places + 1u;
            first++;
        }
        run(30000u, 0u, 10u);
        CHECK(!s_in, "it died");
        raw_log_state(&st);
        const uint16_t cut = st.session;
        if (st.recording) bad++;
        power_on(); set_mode(2.0f);
        run(500u, 0u, 10u); set_mode(0.0f); run(100u, 0u, 10u);
        raw_log_state(&st);
        (void)pc_copy(RAW_FILE_NAME);
        const got_t g = read_back(st.session);
        if (g.bursts[0] < 480u || g.bad || g.gaps || (k > 1u && st.session <= cut)) { bad++; printf("write %u: session %u after %u, %u bursts, %u bad, %u gaps\n", (unsigned)k, st.session, cut, (unsigned)g.bursts[0], (unsigned)g.bad, (unsigned)g.gaps); }
    }
    CHECK(bad == 0u && first == 2u, "%u bad", bad);
}

static void test_refused(void)
{
    raw_state_t st;
    static FATFS fs; static FIL f; UINT n;
    format();
    (void)f_mount(&fs, "", 1);
    CHECK(f_open(&f, RAW_FILE_NAME, FA_WRITE | FA_CREATE_ALWAYS) == FR_OK && f_write(&f, "photo", 5u, &n) == FR_OK && f_close(&f) == FR_OK, "PC");
    (void)f_mount(NULL, "", 0);
    power_on(); set_mode(2.0f);
    run(20000u, 0u, 10u);
    raw_log_state(&st);
    CHECK(st.file == LOG_CARD_BAD_FILE && !st.recording && pc_copy(RAW_FILE_NAME) == 5u, "a file that is not ours stays: state %d", st.file);
    format(); s_starts++;
    s_writes = 0u; run(1000u, 0u, 10u);
    raw_log_state(&st);
    CHECK(st.recording, "another card: examined again");
    s_in = 0u; run(100u, 0u, 10u);
    raw_log_state(&st);
    CHECK(!st.recording, "card pulled out");
}

int main(int argc, char **argv)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    params_defaults();
    if (argc > 1) {
        format(); power_on(); set_mode(1.0f);
        run(500u, 0u, 10u); run(1500u, 1u, 10u); run(1500u, 0u, 10u);
        FILE *const o = fopen(argv[1], "wb");
        const uint32_t n = (newest() + 1u) * 512u;             /* the rest of the file is empty */
        return !o || fwrite(s_file, 1, n, o) != n || fclose(o) != 0;
    }
    test_flight();
    test_slow_card();
    test_ring();
    test_loss();
    test_refused();
    printf("raw record: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail != 0;
}
