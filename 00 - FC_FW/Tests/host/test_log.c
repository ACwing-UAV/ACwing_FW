/*
 * Host tests of the flight log on a simulated NOR memory: the
 * sector-ring store (wrap, re-mount, power loss), the record queues, the
 * LogTask recording policy and the USB download protocol.
 * Writes log_sample.bin (one downloaded log) for the PC decoder tests.
 */
#include "test_frame.h"
#include "log_store.h"
#include "log_flash_ram.h"
#include "log_queue.h"
#include "log_feed.h"
#include "log_nav.h"
#include "log_task.h"
#include "usb_link.h"
#include "proto_v2.h"
#include "telemetry.h"
#include "fc_core.h"
#include "app_link.h"
#include "params.h"
#include "app_task.h"
#include "tlm_ble.h"
#include "fc_shared.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ================================================================== simulated NOR memory (1 MB): bits go 1 -> 0, pages, sectors */
#define CHIP_SIZE (1u << 20)
static uint8_t     s_chip[CHIP_SIZE];
static int         s_misuse;          /* calls that a real chip would refuse or wrap */
static log_flash_t s_fl;

static int nor_read(void *c, uint32_t a, void *b, uint32_t n)
{
    (void)c;
    if (a > CHIP_SIZE || n > CHIP_SIZE - a) { s_misuse++; return -1; }
    memcpy(b, &s_chip[a], n);
    return 0;
}
static int nor_prog(void *c, uint32_t a, const void *b, uint32_t n)
{
    (void)c;
    if (a >= CHIP_SIZE || (a % LOG_PAGE) + n > LOG_PAGE) { s_misuse++; return -1; }
    for (uint32_t k = 0; k < n; ++k) s_chip[a + k] &= ((const uint8_t *)b)[k];
    return 0;
}
static int nor_erase(void *c, uint32_t a)
{
    (void)c;
    if (a >= CHIP_SIZE || a % LOG_SECTOR) { s_misuse++; return -1; }
    memset(&s_chip[a], 0xFF, LOG_SECTOR);
    return 0;
}

static void chip_setup(void)
{
    memset(s_chip, 0x5A, sizeof s_chip);                             /* not erased: the store must cope */
    s_fl = (log_flash_t){ .ctx = NULL, .size = CHIP_SIZE, .read = nor_read, .prog = nor_prog, .erase = nor_erase };
}

/* ================================================================== record parser (as the PC tools) */
typedef struct { int n[256]; int bad; uint32_t last_t; int t_back; uint32_t att_seq_err; log_time_t tm; uint32_t info_t0; } parse_t;

static void parse_log(const uint8_t *b, uint32_t n, parse_t *p)
{
    memset(p, 0, sizeof *p);
    uint32_t last_att = 0;
    for (uint32_t s = 0; s + LOG_SECTOR <= n; s += LOG_SECTOR) {
        log_sector_hdr_t h; memcpy(&h, b + s, sizeof h);
        if (h.magic != LOG_MAGIC || h.crc != log_crc16(b + s, LOG_HDR_SIZE - 2)) { p->bad++; continue; }
        uint32_t i = s + LOG_HDR_SIZE;
        while (i + 3 <= s + LOG_SECTOR && b[i] != 0xFF) {
            const uint8_t t = b[i], len = b[i + 1];
            if (i + 3u + len > s + LOG_SECTOR || log_crc8(b + i, 2u + len) != b[i + 2 + len]) { p->bad++; break; }
            p->n[t]++;
            if (t == LR_TIME && len == sizeof(log_time_t)) memcpy(&p->tm, b + i + 2, sizeof p->tm);
            if (t == LR_INFO && len == sizeof(log_info_t)) { log_info_t in; memcpy(&in, b + i + 2, sizeof in); p->info_t0 = in.t0_ms; }
            if (t == LR_ATT) {
                log_att_t a; memcpy(&a, b + i + 2, sizeof a);
                if (a.t_ms < last_att) p->t_back++;
                if (a.gyro[0] != (int16_t)(a.t_ms / 20u % 1000u)) p->att_seq_err++;
                last_att = a.t_ms;
            }
            i += 3u + len;
        }
    }
}

/* ================================================================== store */
static int s_append_err;
static void put_att(uint32_t t)
{
    log_att_t a; memset(&a, 0, sizeof a);
    a.t_ms = t; a.q[0] = 32767; a.gyro[0] = (int16_t)(t / 20u % 1000u);
    if (log_append(LR_ATT, &a, sizeof a) != 0) s_append_err++;
}

static uint8_t s_buf[CHIP_SIZE];

static void test_store(void)
{
    chip_setup();
    CHECK(log_mount(&s_fl) == 0 && log_count() == 0, "mount: garbage flash = no logs");
    CHECK(log_open(1000) == 0 && log_is_open(), "open");
    for (uint32_t k = 0; k < 1000; ++k) put_att(1000 + k * 20);
    CHECK(log_close() == 0 && !log_is_open(), "close");
    CHECK(log_count() == 1 && log_entry(0)->id == 1 && log_entry(0)->nsect == 7 && !log_entry(0)->truncated,
          "one log, 7 sectors (27 B x 1000 = 27 kB) -> %u", log_entry(0)->nsect);
    CHECK(s_misuse == 0, "every call inside a page, a sector, the chip (%d)", s_misuse);

    const uint32_t sz = log_size(1);
    CHECK(log_read(1, 0, s_buf, sz) == 0, "read back");
    parse_t p; parse_log(s_buf, sz, &p);
    CHECK(p.n[LR_ATT] == 1000 && p.bad == 0 && p.att_seq_err == 0, "1000 records, all CRC ok (%d, bad %d)", p.n[LR_ATT], p.bad);

    /* re-mount finds the same log, the next one gets id 2 */
    CHECK(log_mount(&s_fl) == 0 && log_count() == 1 && log_entry(0)->nsect == 7, "re-mount");
    CHECK(log_open(50000) == 0, "open 2");
    for (uint32_t k = 0; k < 100; ++k) put_att(50000 + k * 20);
    log_close();
    CHECK(log_count() == 2 && log_entry(1)->id == 2, "second log id 2");
    CHECK(log_used_pct() == ((7u + log_entry(1)->nsect) * 100u + 128u) / 256u, "used: %u %%", log_used_pct());

    /* power loss: records in the RAM page are lost, the rest is readable */
    CHECK(log_open(60000) == 0, "open 3");
    for (uint32_t k = 0; k < 300; ++k) put_att(60000 + k * 20);
    CHECK(log_mount(&s_fl) == 0 && log_count() == 3, "re-mount after power loss: 3 logs");
    log_read(3, 0, s_buf, log_size(3));
    parse_log(s_buf, log_size(3), &p);
    /* the record cut at the last programmed page fails its CRC: the reader skips it */
    CHECK(p.n[LR_ATT] >= 300 - 10 && p.n[LR_ATT] < 300 && p.bad <= 1, "lost at most one page (%d of 300, bad %d)", p.n[LR_ATT], p.bad);

    /* wrap: fill the 1 MB ring 1.5 times with 10-sector logs */
    for (int L = 0; L < 40; ++L) {
        if (log_open(100000u + (uint32_t)L) != 0) s_append_err++;
        for (uint32_t k = 0; k < 1450; ++k) put_att(k * 20);
        log_close();
    }
    CHECK(log_used_pct() == 100, "ring full: 100 %% (%u)", log_used_pct());
    const uint8_t n1 = log_count();
    const log_entry_t first = *log_entry(0), last = *log_entry(n1 - 1u);
    CHECK(last.id == 43 && last.nsect == 10, "newest log id 43 (%u)", last.id);
    CHECK(first.truncated || first.nsect == 10, "oldest log whole or truncated");
    uint32_t total = 0;
    for (uint8_t i = 0; i < n1; ++i) total += log_entry(i)->nsect;
    CHECK(total == CHIP_SIZE / LOG_SECTOR, "every sector belongs to a log (%u)", (unsigned)total);
    CHECK(log_mount(&s_fl) == 0 && log_count() == n1 && log_entry(0)->id == first.id &&
          log_entry(0)->nsect == first.nsect && log_entry(0)->truncated == first.truncated,
          "re-mount after wrap gives the same list");
    log_read(last.id, 0, s_buf, log_size(last.id));
    parse_log(s_buf, log_size(last.id), &p);
    CHECK(p.n[LR_ATT] == 1450 && p.bad == 0, "newest log intact after wrap");
    if (first.truncated) {
        log_read(first.id, 0, s_buf, log_size(first.id));
        parse_log(s_buf, log_size(first.id), &p);
        CHECK(p.bad == 0 && p.n[LR_ATT] > 0, "truncated log still decodes");
    }
    CHECK(s_misuse == 0 && s_append_err == 0, "no wrong access (%d), no append errors (%d)", s_misuse, s_append_err);

    CHECK(log_erase_all() == 0 && log_count() == 0 && log_used_pct() == 0, "erase all");
    CHECK(log_mount(&s_fl) == 0 && log_count() == 0, "empty after erase and re-mount");
    CHECK(log_open(1) == 0 && log_entry(0)->id == 1, "ids restart at 1");
    log_close();
}

/* ================================================================== queues */
static void test_queue(void)
{
    log_q_reset();
    uint8_t p[40], t;
    memset(p, 7, sizeof p);
    CHECK(log_q_put(LOG_SRC_BATT, LR_POWER, p, 19) == 0, "put");
    int ok = 0;
    for (int k = 0; k < 100; ++k) ok += (log_q_put(LOG_SRC_BATT, LR_POWER, p, 19) == 0);
    CHECK(ok == 511 / 21 - 1 && log_q_take_drops(LOG_SRC_BATT) == 100 - ok, "full ring drops whole records (%d)", ok);
    uint32_t r = log_q_get(LOG_SRC_BATT, &t, p, sizeof p);
    CHECK(r == 20 && t == LR_POWER && p[18] == 7, "get");
    CHECK(log_q_take_drops(LOG_SRC_BATT) == 0, "drops counted once");
}

/* ================================================================== LogTask + USB */
static uint8_t     s_ram[48 * 1024];
static log_flash_t s_rf;
static uint32_t    now;
static uint32_t    clock_ms(void) { return now; }

typedef struct { uint8_t type, len; uint8_t p[255]; } frm_t;
static frm_t s_f[8192];
static int   s_nf;
static uint8_t s_usb_acc[16384];
static size_t  s_usb_na;

static void pump(void)
{
    uint8_t b[512];
    uint32_t n;
    while ((n = usbl_tx_peek(b, sizeof b)) != 0) {
        usbl_tx_consume(n);
        memcpy(s_usb_acc + s_usb_na, b, n); s_usb_na += n;
    }
    size_t i = 0;
    while (s_usb_na - i >= 6) {
        if (s_usb_acc[i] != 0xA5 || s_usb_acc[i + 1] != 0x5A) { i++; continue; }
        const uint8_t len = s_usb_acc[i + 3];
        if (s_usb_na - i < (size_t)len + 6u) break;
        const uint16_t crc = tlm_crc16(&s_usb_acc[i + 2], len + 2u);
        if (crc == (uint16_t)(s_usb_acc[i + 4 + len] | s_usb_acc[i + 5 + len] << 8) && s_nf < 8192) {
            s_f[s_nf].type = s_usb_acc[i + 2]; s_f[s_nf].len = len;
            memcpy(s_f[s_nf].p, &s_usb_acc[i + 4], len); s_nf++;
        }
        i += len + 6u;
    }
    memmove(s_usb_acc, s_usb_acc + i, s_usb_na - i); s_usb_na -= i;
}

static void usb_cmd(uint8_t op, uint8_t seq, const void *a, uint8_t n)
{
    uint8_t pl[32], f[64];
    pl[0] = op; pl[1] = seq;
    if (n) memcpy(pl + 2, a, n);
    const size_t k = pv2_frame(PV2_FT_CMD, pl, (uint8_t)(n + 2), f, sizeof f);
    /* split in two USB packets on purpose */
    usbl_rx_isr(f, (uint32_t)k / 2);
    usbl_rx_isr(f + k / 2, (uint32_t)(k - k / 2));
}

static const pv2_ack_t *ack_of(int from, uint8_t op, uint8_t seq, uint8_t res_wanted)
{
    for (int i = from; i < s_nf; ++i)
        if (s_f[i].type == PV2_FT_ACK) {
            const pv2_ack_t *a = (const pv2_ack_t *)s_f[i].p;
            if (a->op == op && a->seq == seq && (res_wanted == 0xFF || a->result == res_wanted)) return a;
        }
    return NULL;
}

static void fc_tick(int armed_wanted)
{
    static uint8_t armed;
    if (armed_wanted && !armed) {
        fc_cmd_t c; memset(&c, 0, sizeof c);
        c.op = PV2_OP_ARM; c.seq = 1; c.len = 2; c.p[0] = PV2_ARM_MAGIC0; c.p[1] = PV2_ARM_MAGIC1;
        fc_post(&c); armed = 1;
    } else if (!armed_wanted && armed) {
        fc_cmd_t c; memset(&c, 0, sizeof c);
        c.op = PV2_OP_DISARM; c.seq = 2;
        fc_post(&c); armed = 0;
    }
    uint8_t hb[2] = { PV2_OP_HEARTBEAT, 0 };
    if (now % 200u == 0u) appl_on_cmd_write(hb, 2, now);
    fc_vert_t v = { 1, 1.0f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
    fc_service(now, 1, &v);
    fc_res_t r; while (fc_take_result(&r)) {}
    fc_event_t e; while (fc_take_event(&e)) {}
}

/* the ImuTask producer at 50 Hz, the BattTask at 10 Hz */
static void produce(void)
{
    if (now % 20u == 0u) {
        const float q[4] = { 1, 0, 0, 0 };
        const float w[3] = { (float)(now / 20u % 1000u) / 1000.0f, 0, 0 };
        const float a[3] = { 0, 0, 1 };
        logf_att(now, q, w, a);
        fc_vert_t v = { 1, 1.0f, 0, 0, 0, 0, 1.0f, 0xFF, 0, 0, { 0, 0 }, 0, 1.0f, { 0, 0, 0 }, 0, 0, 0, { 0, 0, 0 } };
        fc_setpoint_t sp; memset(&sp, 0, sizeof sp);
        logf_vert(now, &v, &sp, 0xFFFF, 101000);
    }
    if (now % 100u == 0u) {
        fc_state_t s; memset(&s, 0, sizeof s); fc_snapshot(&s);
        logf_flight(now, &s);
        batt_state_t b; memset(&b, 0, sizeof b); b.vbat = 3.9f; b.present = 1; b.cells = 1;
        logf_power(now, &b);
    }
}

/* BLE side: the AppTask and the frames it puts in the BLE rings */
static int     s_with_app;
static frm_t   s_b[8192];
static int     s_nb;
static uint32_t s_ble_bytes;
static void ble_drain(void)
{
    static uint8_t acc[16384];
    static size_t  na;
    uint8_t buf[244];
    uint16_t n;
    while ((n = tlm_ble_peek(buf, sizeof buf)) != 0) {
        tlm_ble_consume(n);
        memcpy(acc + na, buf, n); na += n; s_ble_bytes += n;
    }
    size_t i = 0;
    while (na - i >= 6) {
        if (acc[i] != 0xA5 || acc[i + 1] != 0x5A) { i++; continue; }
        const uint8_t len = acc[i + 3];
        if (na - i < (size_t)len + 6u) break;
        if (s_nb < 8192) { s_b[s_nb].type = acc[i + 2]; s_b[s_nb].len = len; memcpy(s_b[s_nb].p, &acc[i + 4], len); s_nb++; }
        i += len + 6u;
    }
    memmove(acc, acc + i, na - i); na -= i;
}

static void run(int ms, int armed, int log_step_every)
{
    for (int k = 0; k < ms; ++k) {
        now++;
        if (now % 4u == 0u) fc_tick(armed);
        produce();
        if (now % (uint32_t)log_step_every == 0u) log_task_step(now);
        if (s_with_app && now % 5u == 0u) { app_step(now); ble_drain(); }
    }
}

static void ble_cmd(uint8_t op, uint8_t seq, const void *a, uint8_t n)
{
    uint8_t b[20];
    b[0] = op; b[1] = seq;
    if (n) memcpy(b + 2, a, n);
    appl_on_cmd_write(b, (uint16_t)(2 + n), now);
}

static const pv2_ack_t *ble_ack(int from, uint8_t op, uint8_t seq)
{
    for (int i = from; i < s_nb; ++i)
        if (s_b[i].type == PV2_FT_ACK) {
            const pv2_ack_t *a = (const pv2_ack_t *)s_b[i].p;
            if (a->op == op && a->seq == seq) return a;
        }
    return NULL;
}

static void test_task(void)
{
    memset(s_ram, 0x00, sizeof s_ram);
    log_flash_ram_init(&s_rf, s_ram, sizeof s_ram);
    appl_reset();
    params_defaults();
    test_frame();
    { uint8_t why; (void)params_set(34, 2.0f, &why); }    /* flightArea: outdoor, this drone has no ToF */
    const fc_config_t fcc = { PV2_S_IMU, 4, 0, NULL, NULL, logf_event, 0, NULL, NULL, NULL };
    fc_init(&fcc);
    fc_set_ground_info(1, 0, 0);
    logf_set_clock(clock_ms);
    const log_task_cfg_t lc = { &s_rf, 'N', { 0, 5, 0 }, NULL, pump, NULL, NULL, NULL };
    log_task_init(&lc);
    CHECK(log_task_pct() == 0, "RAM log mounted, 0 %%");
    now = 10000;

    /* logMode 1: nothing while disarmed */
    run(1000, 0, 10);
    /* wall clock from the app: refused before 2024, then set */
    int f0 = s_nf;
    {
        uint8_t t[8]; uint32_t us = 1600000000u; uint16_t ms = 250; int16_t tz = 60;
        memcpy(t, &us, 4); memcpy(t + 4, &ms, 2); memcpy(t + 6, &tz, 2);
        usb_cmd(PV2_OP_SET_TIME, 20, t, 8);
        us = 1793000000u; memcpy(t, &us, 4);
        usb_cmd(PV2_OP_SET_TIME, 21, t, 7);
        usb_cmd(PV2_OP_SET_TIME, 22, t, 8);
    }
    uint32_t t_set = 0;
    for (int k = 0; k < 10 && !t_set; ++k) { run(1, 0, 1); uint32_t u; uint16_t m; if (log_task_wallclock(now, &u, &m) == 0) t_set = now; }
    CHECK(ack_of(f0, PV2_OP_SET_TIME, 20, PV2_ACK_INVALID) && ack_of(f0, PV2_OP_SET_TIME, 21, PV2_ACK_INVALID) &&
          ack_of(f0, PV2_OP_SET_TIME, 22, PV2_ACK_OK) && t_set, "SET_TIME: 2020 and short refused, then OK");
    run(999, 0, 10);
    CHECK(log_count() == 0, "disarmed: no log");
    {
        uint32_t u; uint16_t m;
        (void)log_task_wallclock(t_set + 1750u, &u, &m);
        CHECK(u == 1793000002u && m == 0u, "wall clock runs with the uptime (%u.%03u)", (unsigned)u, m);
    }
    /* a 6 s flight */
    run(6000, 1, 10);
    CHECK(log_count() == 1 && log_is_open(), "armed: log open");
    run(3000, 0, 10);
    CHECK(log_count() == 1 && !log_is_open(), "closed after the post-roll");

    /* USB: list */
    f0 = s_nf;
    usb_cmd(PV2_OP_LOG_LIST, 1, NULL, 0);
    run(20, 0, 10);
    CHECK(ack_of(f0, PV2_OP_LOG_LIST, 1, PV2_ACK_OK) != NULL, "LOG_LIST ack");
    pv2_log_entry_t e; memset(&e, 0, sizeof e);
    int ne = 0;
    for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_LOG_ENTRY) { memcpy(&e, s_f[i].p, sizeof e); ne++; }
    CHECK(ne == 1 && e.id == 1 && e.count == 1 && e.flags == 0 && e.bytes == e.sectors * 4096u && e.t0_ms >= 12000,
          "LOG_ENTRY id %u sectors %u t0 %u", e.id, e.sectors, (unsigned)e.t0_ms);

    /* USB: read the whole log in one command */
    f0 = s_nf;
    uint8_t a[10]; const uint16_t id = 1; const uint32_t off = 0, len = 0;
    memcpy(a, &id, 2); memcpy(a + 2, &off, 4); memcpy(a + 6, &len, 4);
    usb_cmd(PV2_OP_LOG_READ, 2, a, 10);
    run(2000, 0, 1);
    static uint8_t img[48 * 1024];
    uint32_t got = 0, holes = 0;
    for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_LOG_DATA) {
        pv2_log_data_hdr_t h; memcpy(&h, s_f[i].p, sizeof h);
        const uint32_t k = s_f[i].len - sizeof h;
        if (h.offset != got) holes++;
        memcpy(img + h.offset, s_f[i].p + sizeof h, k);
        got = h.offset + k;
    }
    const pv2_ack_t *ak = ack_of(f0, PV2_OP_LOG_READ, 2, 0xFF);
    CHECK(ak && ak->result == PV2_ACK_OK && got == e.bytes && holes == 0, "LOG_READ: %u of %u bytes, ACK after the data",
          (unsigned)got, (unsigned)e.bytes);
    parse_t p; parse_log(img, got, &p);
    CHECK(p.bad == 0 && p.n[LR_INFO] == 1, "decodes, one LR_INFO");
    CHECK(p.n[LR_ATT] >= 345 && p.n[LR_ATT] <= 360 && p.n[LR_VERT] == p.n[LR_ATT], "50 Hz for ~7 s (%d ATT)", p.n[LR_ATT]);
    CHECK(p.n[LR_FLIGHT] >= 68 && p.n[LR_POWER] >= 68 && p.n[LR_DROP] == 0, "10 Hz FLIGHT/POWER, no drops (%d, %d)",
          p.n[LR_FLIGHT], p.n[LR_POWER]);
    CHECK(p.n[LR_EVENT] == 3 && p.t_back == 0, "ARMED, FLIGHT_RECORD and DISARMED events, time monotonic (ev %d)", p.n[LR_EVENT]);
    {
        /* LR_TIME right after LR_INFO, at the log start */
        const uint32_t el = p.tm.t_ms - t_set + 250u;
        CHECK(p.n[LR_TIME] == 1 && p.tm.t_ms == p.info_t0 && p.tm.unix_s == 1793000000u + el / 1000u &&
              p.tm.ms == el % 1000u && p.tm.tz_min == 60, "LR_TIME at the start: %u.%03u tz %d",
              (unsigned)p.tm.unix_s, p.tm.ms, p.tm.tz_min);
    }
    {
        FILE *f = fopen("log_sample.bin", "wb");
        if (f) { fwrite(img, 1, got, f); fclose(f); }
    }

    /* partial read with offset */
    f0 = s_nf;
    const uint32_t off2 = 4100, len2 = 1000;
    memcpy(a + 2, &off2, 4); memcpy(a + 6, &len2, 4);
    usb_cmd(PV2_OP_LOG_READ, 3, a, 10);
    run(50, 0, 1);
    uint32_t sum = 0, first_off = 0xFFFFFFFF;
    for (int i = f0; i < s_nf; ++i) if (s_f[i].type == PV2_FT_LOG_DATA) {
        pv2_log_data_hdr_t h; memcpy(&h, s_f[i].p, sizeof h);
        if (first_off == 0xFFFFFFFF) first_off = h.offset;
        sum += s_f[i].len - sizeof h;
        if (memcmp(img + h.offset, s_f[i].p + sizeof h, s_f[i].len - sizeof h)) sum = 0xDEAD;
    }
    CHECK(first_off == 4100 && sum == 1000 && ack_of(f0, PV2_OP_LOG_READ, 3, PV2_ACK_OK), "offset read");

    /* bad id, garbage on the line, unknown command */
    f0 = s_nf;
    const uint16_t bad = 99; memcpy(a, &bad, 2);
    usb_cmd(PV2_OP_LOG_READ, 4, a, 10);
    { const uint8_t junk[7] = { 0xA5, 0x5A, 0x20, 0x02, 0x50, 0x09, 0x00 }; usbl_rx_isr(junk, 7); }   /* bad CRC */
    usb_cmd(PV2_OP_ARM, 5, NULL, 0);
    run(50, 0, 1);
    const pv2_ack_t *x = ack_of(f0, PV2_OP_LOG_READ, 4, 0xFF);
    CHECK(x && x->result == PV2_ACK_INVALID && x->reason == PV2_R_OUT_OF_RANGE, "unknown id -> INVALID/OUT_OF_RANGE");
    {
        appl_cmd_t fw; memset(&fw, 0, sizeof fw);
        const int got = log_task_usb_app_take(&fw);
        CHECK(got && fw.b[0] == PV2_OP_ARM && fw.b[1] == 5 && !ack_of(f0, PV2_OP_ARM, 5, 0xFF) && usbl_rx_errors() == 1,
              "other USB commands go to the AppTask (which refuses ARM); bad CRC dropped");
    }

    /* recording pauses while the PC talks: logMode always + USB traffic */
    { uint8_t why; params_set(70, 2.0f, &why); }
    run(1000, 0, 10);
    CHECK(log_count() == 1, "always mode, USB active: paused");
    run(6000, 0, 10);
    CHECK(log_count() == 2 && log_is_open(), "5 s after the last command: recording again");
    /* LOG_LIST over USB while a log is being written: the log is closed BEFORE the list (the PC sees it final,
     * with its full size), as logging.md says; issue #22 found it listed as "recording" */
    f0 = s_nf;
    usb_cmd(PV2_OP_LOG_LIST, 24, NULL, 0);
    run(20, 0, 10);
    {
        pv2_log_entry_t le; memset(&le, 0, sizeof le);
        int n_open = 0, n_e = 0;
        for (int i = f0; i < s_nf; ++i)
            if (s_f[i].type == PV2_FT_LOG_ENTRY) { memcpy(&le, s_f[i].p, sizeof le); n_e++; n_open += (le.flags & 2u) != 0; }
        CHECK(n_e == 2 && n_open == 0 && !log_is_open(), "USB LIST closes the open log first (%d entries, %d open)", n_e, n_open);
        CHECK(le.bytes == (uint32_t)log_size(le.id) || le.bytes == (uint32_t)le.sectors * 4096u, "listed size final");
    }
    run(6000, 0, 10);
    /* SET_TIME is not a log command: it does not pause the recording */
    CHECK(log_count() == 3 && log_is_open(), "recording again after the list");
    usb_cmd(PV2_OP_SET_TIME, 23, (const uint8_t[8]){ 0x40, 0x3B, 0xDF, 0x6A, 0, 0, 0, 0 }, 8);
    run(1000, 0, 10);
    CHECK(log_count() == 3 && log_is_open(), "SET_TIME while recording: still recording");

    /* armed: no download, no erase */
    { uint8_t why; params_set(70, 1.0f, &why); }
    run(100, 1, 10);
    f0 = s_nf;
    memcpy(a, &id, 2);
    usb_cmd(PV2_OP_LOG_READ, 6, a, 10);
    usb_cmd(PV2_OP_LOG_ERASE, 7, "WIPE", 4);
    run(50, 1, 10);
    x = ack_of(f0, PV2_OP_LOG_READ, 6, 0xFF);
    const pv2_ack_t *y = ack_of(f0, PV2_OP_LOG_ERASE, 7, 0xFF);
    CHECK(x && x->reason == PV2_R_ARMED && y && y->reason == PV2_R_ARMED, "armed: READ and ERASE refused");
    run(3000, 0, 10);

    /* erase */
    f0 = s_nf;
    usb_cmd(PV2_OP_LOG_ERASE, 8, "WIPF", 4);
    usb_cmd(PV2_OP_LOG_ERASE, 9, "WIPE", 4);
    run(50, 0, 10);
    CHECK(ack_of(f0, PV2_OP_LOG_ERASE, 8, PV2_ACK_INVALID) && ack_of(f0, PV2_OP_LOG_ERASE, 9, PV2_ACK_IN_PROGRESS) &&
          ack_of(f0, PV2_OP_LOG_ERASE, 9, PV2_ACK_OK), "ERASE: magic, IN_PROGRESS then OK");
    CHECK(log_count() == 0 && log_task_pct() == 0, "empty after ERASE");

    /* no log flash */
    const log_task_cfg_t none = { NULL, 'N', { 0, 5, 0 }, NULL, pump, NULL, NULL, NULL };
    log_task_init(&none);
    f0 = s_nf;
    usb_cmd(PV2_OP_LOG_LIST, 10, NULL, 0);
    run(20, 0, 10);
    x = ack_of(f0, PV2_OP_LOG_LIST, 10, 0xFF);
    CHECK(log_task_pct() == 0xFF && x && x->reason == PV2_R_SENSOR_MISSING, "no flash: pct 0xFF, SENSOR_MISSING");
}

/* ================================================================== BLE: last flight only */
static void test_ble(void)
{
    memset(s_ram, 0x00, sizeof s_ram);
    log_flash_ram_init(&s_rf, s_ram, sizeof s_ram);
    appl_reset();
    tlm_ble_reset();
    params_defaults();
    test_frame();
    { uint8_t why; (void)params_set(34, 2.0f, &why); }    /* flightArea: outdoor, this drone has no ToF */
    { uint8_t why; params_set(50, 0.0f, &why); }
    const fc_config_t fcc = { PV2_S_IMU, 4, 0, NULL, NULL, logf_event, 0, NULL, NULL, NULL };
    fc_init(&fcc);
    fc_set_ground_info(1, 0, 0);
    {
        fsh_est_t e; memset(&e, 0, sizeof e);
        e.imu_ok = 1; e.running = 1; e.q[0] = 1; e.flow_q = 0xFF; e.tof_mm = 0xFFFF; e.sensors = PV2_S_IMU;
        fsh_est_write(&e);
    }
    const log_task_cfg_t lc = { &s_rf, 'N', { 0, 5, 0 }, NULL, pump, NULL, NULL, NULL };
    log_task_init(&lc);
    app_task_cfg_t ac; memset(&ac, 0, sizeof ac);
    ac.hw_rev = 'N'; ac.n_motors = 4; ac.board_sensors = PV2_S_FLASH_LOG; ac.log_pct = log_task_pct;
    app_init(&ac);
    tlm_ble_set_state(TLM_BLE_CONNECTED);
    tlm_ble_set_state(TLM_BLE_STREAMING);
    appl_on_connect();
    s_with_app = 1;
    now = 500000;

    /* two flights: 3 s and 5 s */
    run(1000, 0, 10); run(3000, 1, 10); run(2000, 0, 10);
    run(5000, 1, 10); run(2000, 0, 10);
    CHECK(log_count() == 2, "two flights recorded (%u)", log_count());

    /* SET_TIME over BLE: forwarded by the AppTask to the LogTask */
    int f0 = s_nb;
    {
        uint8_t t[8]; const uint32_t us = 1793000000u; const uint16_t ms = 0; const int16_t tz = -300;
        memcpy(t, &us, 4); memcpy(t + 4, &ms, 2); memcpy(t + 6, &tz, 2);
        ble_cmd(PV2_OP_SET_TIME, 9, t, 8);
    }
    run(50, 0, 10);
    {
        const pv2_ack_t *k = ble_ack(f0, PV2_OP_SET_TIME, 9);
        uint32_t u; uint16_t m;
        CHECK(k && k->result == PV2_ACK_OK && log_task_wallclock(now, &u, &m) == 0 && u >= 1793000000u && u <= 1793000001u,
              "SET_TIME over BLE: OK, clock set");
    }

    /* LIST over BLE: the last flight only */
    f0 = s_nb;
    ble_cmd(PV2_OP_LOG_LIST, 1, NULL, 0);
    run(50, 0, 10);
    pv2_log_entry_t e; memset(&e, 0, sizeof e);
    int ne = 0, ack_at = -1, last_entry_at = -1;
    for (int i = f0; i < s_nb; ++i) {
        if (s_b[i].type == PV2_FT_LOG_ENTRY) { memcpy(&e, s_b[i].p, sizeof e); ne++; last_entry_at = i; }
        if (s_b[i].type == PV2_FT_ACK && ((const pv2_ack_t *)s_b[i].p)->op == PV2_OP_LOG_LIST) ack_at = i;
    }
    CHECK(ne == 1 && e.id == log_entry(1)->id && e.count == 1 && e.index == 0, "BLE LIST: one entry, the newest log (id %u)", e.id);
    CHECK(ack_at > last_entry_at && ble_ack(f0, PV2_OP_LOG_LIST, 1)->result == PV2_ACK_OK, "ACK after the entry");

    /* the older log is refused over BLE */
    f0 = s_nb;
    uint8_t a[10]; uint16_t id = log_entry(0)->id; uint32_t off = 0, len = 0;
    memcpy(a, &id, 2); memcpy(a + 2, &off, 4); memcpy(a + 6, &len, 4);
    ble_cmd(PV2_OP_LOG_READ, 2, a, 10);
    run(50, 0, 10);
    const pv2_ack_t *k = ble_ack(f0, PV2_OP_LOG_READ, 2);
    CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_OUT_OF_RANGE, "BLE READ of an older log refused");

    /* read the last flight over BLE */
    f0 = s_nb;
    const uint32_t b0 = s_ble_bytes;
    id = e.id; memcpy(a, &id, 2);
    ble_cmd(PV2_OP_LOG_READ, 3, a, 10);
    static uint8_t img[48 * 1024];
    memset(img, 0, sizeof img);
    uint32_t got = 0, holes = 0;
    for (int t = 0; t < 400 && !ble_ack(f0, PV2_OP_LOG_READ, 3); ++t) run(10, 0, 1);
    int data_after_ack = 0;
    const pv2_ack_t *rk = ble_ack(f0, PV2_OP_LOG_READ, 3);
    int seen_ack = 0;
    for (int i = f0; i < s_nb; ++i) {
        if (s_b[i].type == PV2_FT_ACK && ((const pv2_ack_t *)s_b[i].p)->op == PV2_OP_LOG_READ) seen_ack = 1;
        if (s_b[i].type != PV2_FT_LOG_DATA) continue;
        if (seen_ack) data_after_ack++;
        pv2_log_data_hdr_t h; memcpy(&h, s_b[i].p, sizeof h);
        const uint32_t n = s_b[i].len - sizeof h;
        if (h.offset != got) holes++;
        memcpy(img + h.offset, s_b[i].p + sizeof h, n);
        got = h.offset + n;
    }
    CHECK(rk && rk->result == PV2_ACK_OK && got == e.bytes && holes == 0 && data_after_ack == 0,
          "BLE READ: %u of %u bytes in order, ACK last", (unsigned)got, (unsigned)e.bytes);
    parse_t p; parse_log(img, got, &p);
    CHECK(p.bad == 0 && p.n[LR_ATT] >= 290 && p.n[LR_ATT] <= 310 && p.n[LR_EVENT] == 3,
          "the last flight decodes: ~6 s at 50 Hz (%d ATT), ARMED + FLIGHT_RECORD + DISARMED", p.n[LR_ATT]);
    printf("  BLE: %u bytes of frames for a %u-byte log\n", (unsigned)(s_ble_bytes - b0), (unsigned)got);

    /* ERASE is USB only; LIST is refused while armed; arming stops a download */
    f0 = s_nb;
    ble_cmd(PV2_OP_LOG_ERASE, 4, "WIPE", 4);
    run(50, 0, 10);
    k = ble_ack(f0, PV2_OP_LOG_ERASE, 4);
    CHECK(k && k->result == PV2_ACK_UNSUPPORTED && log_count() == 2, "BLE ERASE unsupported, logs kept");
    run(6000, 0, 10);                                     /* the log-command pause ends */
    f0 = s_nb;
    ble_cmd(PV2_OP_LOG_READ, 5, a, 10);
    run(30, 0, 10);
    run(200, 1, 10);                                      /* armed while downloading */
    k = ble_ack(f0, PV2_OP_LOG_READ, 5);
    CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_ARMED, "arming stops a BLE download");
    f0 = s_nb;
    ble_cmd(PV2_OP_LOG_LIST, 6, NULL, 0);
    run(50, 1, 10);
    k = ble_ack(f0, PV2_OP_LOG_LIST, 6);
    CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_ARMED, "BLE LIST refused while armed");
    run(3000, 0, 10);
    s_with_app = 0;
    tlm_ble_set_state(TLM_BLE_OFF);
}

/* record rate (issue #22: ATT logged at ~44-46 Hz instead of 50): the ImuTask calls every 4 IMU samples, i.e.
 * every 4.37 ms at the real 916 Hz of the bench IMU, in whole milliseconds */
static void test_rate(void)
{
    uint32_t next = 0, n50 = 0, n10 = 0, next10 = 0;
    double t = 12345.0;
    for (int k = 0; k < 2289; ++k, t += 4.0 / 0.916) {          /* 10 s */
        const uint32_t now = (uint32_t)t;
        n50 += logf_due(&next, now, 20u);
        n10 += logf_due(&next10, now, 100u);
    }
    CHECK(n50 >= 499 && n50 <= 501, "50 Hz records over 10 s: %u (was ~458 with last = now)", (unsigned)n50);
    CHECK(n10 >= 99 && n10 <= 101, "10 Hz records over 10 s: %u", (unsigned)n10);
    /* a gap (log paused 5 s): no burst of catch-up records, one at once then the normal rate */
    uint32_t burst = 0;
    for (int k = 0; k < 5; ++k) burst += logf_due(&next, (uint32_t)t + 5000u + (uint32_t)k, 20u);
    CHECK(burst == 1, "after a gap: one record, no catch-up burst (%u)", (unsigned)burst);
    /* uint32 wrap of the ms clock */
    next = 0xFFFFFFF0u; n50 = 0;
    for (uint32_t now = 0xFFFFFFF0u; now != 0x00000100u; ++now) n50 += logf_due(&next, now, 20u);
    CHECK(n50 == 14, "wrap of the clock: %u records over 272 ms", (unsigned)n50);
}

/* LR_MOTOR: a hexa of 20 s at 20 Hz, motor 3 stops at 10 s. The same file is the test vector of the three decoders. */
#define VECTOR "../../../02 - Tools/01 - Python/tests/data/motorlog_sample.bin"
static fc_motors_t motors_at(uint32_t k)
{
    fc_motors_t m;
    memset(&m, 0, sizeof m);
    m.n = 6u; m.known = 0x3Fu;
    for (uint8_t i = 0; i < 8u; ++i) { m.pct[i] = (uint8_t)(40u + i); m.v[i].erpm = 100000u + 1000u * i + 100u * k; m.v[i].temp_c = (int8_t)(i ? 30 + i : -5); }
    if (k < 200u) return m;
    m.suspect = 0x04u; m.v[2].erpm = 0u;
    m.missing[0] = -0.25f; m.missing[1] = 0.1234f;
    if (k >= 210u) { m.lost = 0x04u; m.known = 0x3Bu; m.pct[2] = 0u; }
    return m;
}
static void test_motors(void)
{
    static uint8_t img[6u * 4096u];
    uint8_t ty = 0u;
    log_motor_t x;
    CHECK(log_erase_all() == 0 && log_open(5000u) == 0, "log for the motors");
    const log_info_t info = { { 0, 42, 0 }, 'B', LOG_FORMAT, 5000u, PV2_S_IMU | PV2_S_ESC_TLM, "Motors" };
    (void)log_append(LR_INFO, &info, sizeof info);
    const fc_motors_t none = motors_at(0u);
    log_q_set_active(0u); logf_motors(1u, &none, 14u);
    log_q_set_active(1u);
    CHECK(log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x) == 0, "no log, no record");
    for (uint32_t k = 0; k < 400u; ++k) {
        const fc_motors_t m = motors_at(k);
        logf_motors(5000u + 50u * k, &m, 14u);
        const uint32_t len = log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x);
        CHECK(len == sizeof x + 1u && ty == LR_MOTOR, "record %u: %u bytes with the type", (unsigned)k, (unsigned)len);
        (void)log_append(ty, &x, sizeof x);
        CHECK(x.erpm[6] == LOG_NO_ERPM && x.temp[6] == LOG_NO_TEMP && x.pct[7] == 0u && x.temp[0] == -5 && x.erpm[1] == 1010u + k, "record %u: motor 7 is not there", (unsigned)k);
        CHECK(x.erpm[2] == (k < 200u ? 1020u + k : (k < 210u ? 0u : LOG_NO_ERPM)) && x.lost == (k < 210u ? 0u : 4u), "record %u: motor 3", (unsigned)k);
        CHECK(x.missing[0] == (k < 200u ? 0 : -250) && x.missing[1] == (k < 200u ? 0 : 123), "record %u: missing torque", (unsigned)k);
    }
    fc_motors_t fast = motors_at(0u); fast.v[0].erpm = 9000000u; logf_motors(1u, &fast, 14u);
    (void)log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x);
    CHECK(x.erpm[0] == LOG_NO_ERPM - 1u, "too fast for the record: not \"n/a\"");
    log_q_set_active(0u);
    const uint16_t id = log_entry((uint8_t)(log_count() - 1u))->id;
    CHECK(log_close() == 0 && log_size(id) == 5u * 4096u, "%u bytes", (unsigned)log_size(id));
    const uint32_t n = log_size(id);
    (void)log_read(id, 0u, img, n);
    FILE *f = fopen("motor_sample.bin", "wb"); if (f) { fwrite(img, 1, n, f); fclose(f); }
    static uint8_t ref[sizeof img + 1u];
    f = fopen(VECTOR, "rb"); const size_t nr = f ? fread(ref, 1, sizeof ref, f) : 0u; if (f) fclose(f);
    /* the serial of a sector depends on the logs before: from the first record on */
    uint8_t same = (uint8_t)(nr == n);
    for (uint32_t s = 0; same && s < n; s += 4096u) same = (uint8_t)!memcmp(&img[s + LOG_HDR_SIZE], &ref[s + LOG_HDR_SIZE], 4096u - LOG_HDR_SIZE);
    CHECK(same, "motorlog_sample.bin of the decoders is not what the firmware writes: copy motor_sample.bin there");
}

/* LR_NAV: 30 s at 10 Hz, 2 m/s to the north; the receiver is lost at 20 s. Test vector of the three decoders. */
#define NAV_VECTOR "../../../02 - Tools/01 - Python/tests/data/navlog_sample.bin"
static void nav_at(uint32_t k, gnss_pos_t *g, fc_vert_t *v)
{
    memset(g, 0, sizeof *g); memset(v, 0, sizeof *v);
    g->e.running = 1u; g->e.lat0 = 419000123; g->e.lon0 = -1234567890; g->e.decl = 0.07f;
    g->e.p[0] = 0.2f * (float)k; g->e.p[1] = -12.34f; g->e.v[0] = 2.0f; g->e.v[1] = -0.5f;
    g->e.z[0] = 0.2f * (float)k - 0.25f; g->e.z[1] = -12.0f; g->e.zv[0] = 1.9f; g->e.zv[1] = -0.4f;
    g->e.refused = (uint16_t)(k / 100u); g->e.good = (uint8_t)(k < 200u); g->heading_ok = 1u; g->w.bad = (uint8_t)(k >= 250u);
    v->gnss_ok = (uint8_t)(k < 215u); v->pos_sd = 0.8f;
}
static void test_nav(void)
{
    static uint8_t img[4u * 4096u], ref[sizeof img + 1u];
    uint8_t ty = 0u;
    log_nav_t x;
    gnss_pos_t g; fc_vert_t v;
    CHECK(log_erase_all() == 0 && log_open(5000u) == 0, "log for the position");
    const log_info_t info = { { 0, 48, 0 }, 'B', LOG_FORMAT, 5000u, PV2_S_IMU | PV2_S_GNSS, "Position" };
    (void)log_append(LR_INFO, &info, sizeof info);
    nav_at(0u, &g, &v);
    log_q_set_active(0u); logf_nav(1u, &g, &v);
    log_q_set_active(1u); g.e.running = 0u; logf_nav(1u, &g, &v);
    CHECK(log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x) == 0, "no log, or no position yet: no record");
    for (uint32_t k = 0; k < 300u; ++k) {
        nav_at(k, &g, &v); logf_nav(5000u + 100u * k, &g, &v);
        const uint32_t len = log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x);
        CHECK(len == sizeof x + 1u && ty == LR_NAV && x.p_cm[0] == (int32_t)(20u * k) && x.sd_cm == 80u && x.decl_cdeg == 401, "record %u", (unsigned)k);
        CHECK(x.flags == ((k < 215u ? 1u : 0u) | 2u | (k >= 250u ? 4u : 0u) | (k < 200u ? 8u : 0u)), "record %u: flags %u", (unsigned)k, x.flags);
        (void)log_append(ty, &x, sizeof x);
    }
    g.e.p[0] = 1e9f; g.e.v[0] = -1e6f; logf_nav(1u, &g, &v); (void)log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x);
    CHECK(x.p_cm[0] == 2000000000 && x.v_cms[0] == -32768, "limits");
    log_q_set_active(0u);
    const uint16_t id = log_entry((uint8_t)(log_count() - 1u))->id;
    const uint32_t n = log_close() == 0 ? log_size(id) : 0u;
    CHECK(n == sizeof img, "%u bytes", (unsigned)n);
    (void)log_read(id, 0u, img, sizeof img);
    FILE *f = fopen("nav_sample.bin", "wb"); if (f) { fwrite(img, 1, sizeof img, f); fclose(f); }
    f = fopen(NAV_VECTOR, "rb"); const size_t nr = f ? fread(ref, 1, sizeof ref, f) : 0u; if (f) fclose(f);
    uint8_t same = (uint8_t)(nr == sizeof img);
    for (uint32_t s = 0; same && s < sizeof img; s += 4096u) same = (uint8_t)!memcmp(&img[s + LOG_HDR_SIZE], &ref[s + LOG_HDR_SIZE], 4096u - LOG_HDR_SIZE);
    CHECK(same, "navlog_sample.bin of the decoders is not what the firmware writes: copy nav_sample.bin there");
}

/* LR_TEMP: 10 minutes at 1 Hz, warm-up by 20 degC with a drift of -0.3 Pa/degC and the weather at 0.01 Pa/s. Test vector of the
 * decoders and of acwing-tools baro-temp. */
#define TEMP_VECTOR "../../../02 - Tools/01 - Python/tests/data/templog_sample.bin"
static void test_temp(void)
{
    static uint8_t img[4u * 4096u], ref[sizeof img + 1u];
    uint8_t ty = 0u;
    log_temp_t x;
    btemp_t b;
    btemp_init(&b);
    CHECK(log_erase_all() == 0 && log_open(5000u) == 0, "log for the temperatures");
    const log_info_t info = { { 0, 54, 0 }, 'A', LOG_FORMAT, 5000u, PV2_S_IMU | PV2_S_BARO, "Temperature" };
    (void)log_append(LR_INFO, &info, sizeof info);
    log_q_set_active(0u); logf_temp(1u, &b);
    CHECK(log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x) == 0, "no log, no record");
    log_q_set_active(1u); logf_temp(1u, &b);
    CHECK(log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x) == sizeof x + 1u && x.imu_cc[0] == LOG_NO_CENTI && x.baro_cc == LOG_NO_CENTI && x.raw_cpa == 0u, "nothing known");
    for (uint32_t k = 0; k < 600u; ++k) {
        const float c = 25.0f + 20.0f * (1.0f - expf(-(float)k / 120.0f));
        (void)btemp_baro(&b, 100000.0f - 0.3f * (c - 25.0f) + 0.01f * (float)k, c, k < 300u ? 0.0f : -0.3f);
        btemp_imu(&b, 0u, 1u, c + 4.0f);
        btemp_imu(&b, 1u, (uint8_t)(k < 500u), c + 5.0f);
        logf_temp(5000u + 1000u * k, &b);
        const uint32_t len = log_q_get(LOG_SRC_IMU, &ty, &x, sizeof x);
        CHECK(len == sizeof x + 1u && ty == LR_TEMP && (x.imu_cc[1] == LOG_NO_CENTI) == (k >= 500u), "record %u", (unsigned)k);
        (void)log_append(ty, &x, sizeof x);
    }
    CHECK(x.corr_cpa < -40 && x.corr_cpa > -60, "correction %d", x.corr_cpa);
    log_q_set_active(0u);
    const uint16_t id = log_entry((uint8_t)(log_count() - 1u))->id;
    const uint32_t n = log_close() == 0 ? log_size(id) : 0u;
    CHECK(n > 0u && n <= sizeof img, "%u bytes", (unsigned)n);
    (void)log_read(id, 0u, img, n);
    FILE *f = fopen("temp_sample.bin", "wb"); if (f) { fwrite(img, 1, n, f); fclose(f); }
    f = fopen(TEMP_VECTOR, "rb"); const size_t nr = f ? fread(ref, 1, sizeof ref, f) : 0u; if (f) fclose(f);
    uint8_t same = (uint8_t)(nr == n);
    for (uint32_t s = 0; same && s < n; s += 4096u) same = (uint8_t)!memcmp(&img[s + LOG_HDR_SIZE], &ref[s + LOG_HDR_SIZE], 4096u - LOG_HDR_SIZE);
    CHECK(same, "templog_sample.bin of the decoders is not what the firmware writes: copy temp_sample.bin there");
}
int main(void)
{
    test_rate();
    test_store();
    test_queue();
    test_task();
    test_ble();
    test_motors();
    test_nav();
    test_temp();
    printf("log: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
