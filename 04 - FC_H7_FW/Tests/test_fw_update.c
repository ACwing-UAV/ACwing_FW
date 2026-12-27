/**
 * Host test of the firmware update (app/fw_update.c) with the slots of the bootloader (bsp/boot_slot.c, MCUboot's own checks) on
 * the simulated flash of the chip (flash_model.h) and images signed by imgtool (make_boot_images.sh). The bootloader itself is in
 * boot_test: here the end is a slot 1 that holds the image, byte by byte, and its request.
 */
#include "boot_layout.h"
#include "boot_slot.h"
#include "bootutil/bootutil_public.h"
#include "flash_h7.h"
#include "flash_model.h"
#include "fw_update.h"
#include "slot_flash.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

typedef struct { uint8_t d[MAP_IMAGE_MAX]; uint32_t n; } img_t;
static img_t v1, v2, v3, big, nucleo, noboard, badkey, reserve, im;

static void load(img_t *i, const char *name)
{
    char p[128];
    snprintf(p, sizeof p, "build/boot_img/%s.bin", name);
    FILE *f = fopen(p, "rb");
    if (!f) { printf("missing %s (make builds it)\n", p); exit(2); }
    i->n = (uint32_t)fread(i->d, 1, sizeof i->d, f);
    fclose(f);
}

/* ---- flight core and board ---- */
static uint8_t  s_armed, s_test, s_held, s_restarts, s_bad_erase, s_bad_program, s_request_fails;
static uint32_t T;
int  fc_flash_begin(void) { if (s_armed) return -1; s_held = 1u; return 0; }
void fc_flash_end(void)   { s_held = 0u; }

static int erase(uint32_t off) { return s_bad_erase ? -1 : flash_h7_erase(MAP_SLOT1_ADDR + off, NULL); }
static int program(uint32_t off, const uint32_t w[8]) { return s_bad_program ? -1 : flash_h7_program(MAP_SLOT1_ADDR + off, w); }
static int request(void) { return s_request_fails ? -1 : boot_slot_request(); }
static uint8_t confirmed(void) { return (uint8_t)!boot_slot_trial(); }
static uint8_t still(void) { return (uint8_t)(!s_armed && !s_test); }
static uint8_t cmd_max(uint8_t link) { return link == FWU_USB ? 246u : 185u; }
static void restart(void) { s_restarts++; }
static uint8_t s_ring[FWU_RING];

static void power_on(void)
{
    fwu_port_t p = { .erase = erase, .program = program, .check = boot_slot_check, .request = request, .confirmed = confirmed, .still = still,
                     .cmd_max = cmd_max, .restart = restart, .ring = s_ring };
    s_armed = s_test = s_held = s_restarts = s_bad_erase = s_bad_program = s_request_fails = 0u;
    boot_slot_init();
    boot_slot_id(p.run);
    p.board = boot_slot_board();
    fwu_init(&p);
}
static void factory(void)
{
    fm_new();
    for (uint32_t i = 0; i < v1.n; i += 32u) (void)g_slot_flash.program(ACW_SLOT0_OFF + i, &v1.d[i], 32u);
    power_on();
}
static int slot1_is(const img_t *i) { return memcmp(fm.byte[ACW_SLOT1_OFF / FLASH_WORD_BYTES], i->d, i->n) == 0; }
static int slot0_ok(void) { return memcmp(fm.byte[ACW_SLOT0_OFF / FLASH_WORD_BYTES], v1.d, v1.n) == 0; }

/* ---- the sender ---- */
static pv2_fw_t s_m;                /* last frame of the drone */
static uint8_t  s_mlink, s_why;
static uint32_t s_frames;
static uint8_t  s_loss;             /* % of blocks lost; as many arrive twice or too early */

static uint8_t begin(uint8_t link, const img_t *i)
{
    uint8_t p[12];
    memcpy(p, &i->n, 4u);
    memcpy(&p[4], &i->d[i->n - 100u], 8u);                  /* any 8 bytes: only compared */
    s_why = 0u;
    return g_fwu.cmd(link, PV2_OP_FW_BEGIN, p, sizeof p, T, &s_why);
}
static uint8_t ask(uint8_t link, uint8_t op) { s_why = 0u; return g_fwu.cmd(link, op, NULL, 0u, T, &s_why); }

static void block(uint8_t link, const img_t *i, uint32_t off, uint32_t n)
{
    uint8_t c[256] = { PV2_OP_FW_DATA, 0u };
    memcpy(&c[2], &off, 4u);
    memcpy(&c[6], &i->d[off], n);
    (link == FWU_USB ? fwu_data_usb : fwu_data_ble)(c, (uint16_t)(n + 6u));
}

static void step(uint32_t ms, unsigned work)
{
    uint8_t link;
    pv2_fw_t m;
    T += ms;
    if (g_fwu.step(T, &link, &m)) { s_m = m; s_mlink = link; s_frames++; }
    while (work-- && fwu_work()) { }
}
static void settle(void) { for (int i = 0; i < 60; ++i) step(5u, 1000u); }

/* sends from s_m.next on, up to `until`, as the app and the PC tool do: never beyond the room, back to `next` after 300 ms */
static void send(uint8_t link, const img_t *i, uint32_t until)
{
    uint32_t at = s_m.next, seen = s_m.next, seen_t = T;
    for (uint32_t guard = 0; guard < 200000u && s_m.phase <= PV2_FW_RECEIVING && s_m.next < until; ++guard) {
        if (s_m.next != seen) { seen = s_m.next; seen_t = T; }
        if (at < s_m.next || T - seen_t > 300u) { at = s_m.next; seen_t = T; }
        const uint32_t end = s_m.next + s_m.room < until ? s_m.next + s_m.room : until;
        for (int k = 0; k < 6 && at < end; ++k) {
            uint32_t n = end - at < s_m.chunk ? end - at : s_m.chunk;
            if (rand() % 100 >= s_loss) block(link, i, at, n);
            if (rand() % 100 < s_loss && at + 2u * n <= end) block(link, i, at + n, n);
            if (rand() % 100 < s_loss) block(link, i, at, n);
            at += n;
        }
        step(5u, (unsigned)(rand() % 60));
    }
}
static void start(uint8_t link, const img_t *i)
{
    CHECK(begin(link, i) == PV2_ACK_OK && g_fwu.busy() && s_held, "begin: reason %u", s_why);
    for (int k = 0; k < 20 && s_m.phase != PV2_FW_RECEIVING; ++k) step(5u, 1u);
    step(200u, 0u);
}
static uint8_t update(uint8_t link, const img_t *i) { start(link, i); send(link, i, i->n); settle(); return s_m.phase; }

/* ================================================================ */
static void test_good(const img_t *i, uint8_t link, uint8_t loss, const char *what)
{
    factory();
    s_loss = loss; s_frames = 0u;
    const uint32_t t0 = T;
    CHECK(update(link, i) == PV2_FW_READY && s_m.error == 0u && s_mlink == link, "%s: phase %u, error %u, next %u", what, s_m.phase, s_m.error, (unsigned)s_m.next);
    CHECK(slot1_is(i) && slot0_ok() && fm_violations == 0u, "%s: slot 1 holds it, no word written twice (%u)", what, (unsigned)fm_violations);
    CHECK(!s_held && !g_fwu.busy() && boot_swap_type() == BOOT_SWAP_TYPE_NONE, "%s: free to arm, nothing requested yet", what);
    CHECK(s_restarts == 0u && s_frames < (T - t0) / 5u, "%s: %u frames", what, (unsigned)s_frames);
    CHECK(begin(link, i) == PV2_ACK_OK && s_m.phase == PV2_FW_READY, "%s: the same again: nothing to do", what);
    s_armed = 1u;
    CHECK(ask(link, PV2_OP_FW_APPLY) == PV2_ACK_REJECTED && s_why == PV2_R_ARMED, "%s: not while armed", what);
    s_armed = 0u;
    CHECK(ask(link, PV2_OP_FW_APPLY) == PV2_ACK_OK && s_held, "%s: apply", what);
    for (int k = 0; k < 90; ++k) step(5u, 10u);
    CHECK(s_restarts == 0u && boot_swap_type() == BOOT_SWAP_TYPE_TEST, "%s: requested, on trial; the ACK has time to go", what);
    CHECK(ask(link, PV2_OP_FW_ABORT) == PV2_ACK_REJECTED, "%s: too late to stop", what);
    for (int k = 0; k < 20 && !s_restarts; ++k) step(5u, 10u);
    CHECK(s_restarts == 1u && s_held, "%s: restart", what);
    s_loss = 0u;
}

static void test_resume(void)
{
    factory();
    s_loss = 5u;
    start(FWU_BLE, &v3);
    send(FWU_BLE, &v3, 100000u);
    const uint32_t erases = fm.erases[ACW_SLOT1_OFF / FLASH_SECTOR_BYTES];
    for (int k = 0; k < 5000; ++k) step(5u, 10u);                     /* 25 s without the phone */
    CHECK(s_m.phase == PV2_FW_RECEIVING && s_held, "waits for the phone");
    CHECK(begin(FWU_USB, &v3) == PV2_ACK_REJECTED && s_why == PV2_R_OTHER_LINK, "another link does not take it");
    const uint32_t next = s_m.next;
    block(FWU_USB, &v3, next, 100u); step(200u, 10u);
    CHECK(s_m.next == next, "nor its data");
    CHECK(begin(FWU_BLE, &v2) == PV2_ACK_BUSY, "another image: only after an abort");
    CHECK(begin(FWU_BLE, &v3) == PV2_ACK_OK, "the same goes on");
    send(FWU_BLE, &v3, v3.n); settle();
    CHECK(s_m.phase == PV2_FW_READY && slot1_is(&v3) && fm.erases[ACW_SLOT1_OFF / FLASH_SECTOR_BYTES] == erases, "complete, not erased again");
    CHECK(ask(FWU_USB, PV2_OP_FW_APPLY) == PV2_ACK_OK, "and any link may start it");
    s_loss = 0u;
}

static void test_refused(void)
{
    uint8_t p[12] = { 0 };
    factory();
    s_armed = 1u;
    CHECK(begin(FWU_BLE, &v2) == PV2_ACK_REJECTED && s_why == PV2_R_ARMED && !g_fwu.busy(), "armed");
    s_armed = 0u; s_test = 1u;
    CHECK(begin(FWU_BLE, &v2) == PV2_ACK_REJECTED && !g_fwu.busy(), "a motor test runs");
    s_test = 0u;
    CHECK(g_fwu.cmd(FWU_BLE, PV2_OP_FW_BEGIN, p, 11u, T, &s_why) == PV2_ACK_INVALID, "short");
    static const uint32_t bad[] = { 0u, MAP_IMAGE_HEADER, MAP_IMAGE_MAX + 1u, 0xFFFFFFFFu };
    for (unsigned k = 0; k < 4u; ++k) {
        memcpy(p, &bad[k], 4u);
        CHECK(g_fwu.cmd(FWU_BLE, PV2_OP_FW_BEGIN, p, 12u, T, &s_why) == PV2_ACK_INVALID && s_why == PV2_R_OUT_OF_RANGE, "size %u", (unsigned)bad[k]);
    }
    CHECK(ask(FWU_BLE, PV2_OP_FW_APPLY) == PV2_ACK_REJECTED && ask(FWU_BLE, PV2_OP_FW_ABORT) == PV2_ACK_OK, "nothing to start or stop");
    block(FWU_BLE, &v2, 0u, 100u); step(5u, 10u);
    CHECK(fm.erases[8] == 0u && fm.state[ACW_SLOT1_OFF / 32u] == FM_BLANK, "slot 1 not touched");

    /* on trial: magic of MCUboot in slot 0 without the confirmation */
    static const uint32_t magic[8] = { ~0u, ~0u, ~0u, ~0u, 0u, 0u, 0u, 0u };
    uint32_t w[8];
    CHECK(boot_slot_request() == 0, "a request, to copy its magic");
    memcpy(w, fm.byte[(ACW_SLOT1_OFF + ACW_SLOT1_SIZE) / 32u - 1u], 32u);
    (void)magic;
    (void)g_slot_flash.program(ACW_SLOT0_OFF + ACW_SLOT0_SIZE - 32u, w, 32u);
    pv2_fw_t m; g_fwu.info(FWU_BLE, &m);
    CHECK(boot_slot_trial() && !(m.flags & PV2_FWF_CONFIRMED), "on trial");
    CHECK(begin(FWU_BLE, &v2) == PV2_ACK_REJECTED && s_why == PV2_R_FW_UNCONFIRMED, "no new update: slot 1 holds the way back");
    CHECK(boot_slot_confirm() == 0 && !boot_slot_trial() && begin(FWU_BLE, &v2) == PV2_ACK_OK, "confirmed: allowed");
    step(5u, 1u);
    CHECK(boot_swap_type() == BOOT_SWAP_TYPE_NONE, "the first erase takes an old request away");
}

static void bad_image(const img_t *i, const char *what)
{
    factory();
    CHECK(update(FWU_USB, i) == PV2_FW_FAILED && s_m.error == PV2_FWE_IMAGE, "%s: phase %u error %u", what, s_m.phase, s_m.error);
    CHECK(ask(FWU_USB, PV2_OP_FW_APPLY) == PV2_ACK_REJECTED && !s_held && boot_swap_type() == BOOT_SWAP_TYPE_NONE, "%s: cannot be started", what);
    CHECK(update(FWU_USB, &v2) == PV2_FW_READY && slot1_is(&v2), "%s: a good one afterwards", what);
}
static void test_images(void)
{
    bad_image(&badkey, "another key");
    bad_image(&nucleo, "for the NUCLEO");
    bad_image(&noboard, "without a board");
    im = v2; im.d[5000] ^= 1u;   bad_image(&im, "one bit changed");
    im = v2; im.n -= 40u;        bad_image(&im, "cut");
    im = v2; im.d[0] ^= 1u;      bad_image(&im, "no header");
    im = v2; memset(&im.d[12], 0xFF, 4u); bad_image(&im, "impossible size in the header");
    memset(im.d, 0xA5, sizeof im.d); im.n = 5000u; bad_image(&im, "not a firmware");
}

static void test_abort(void)
{
    static const uint32_t until[] = { 0u, 40000u };
    for (unsigned k = 0; k < 2u; ++k) {
        factory();
        CHECK(begin(FWU_BLE, &v3) == PV2_ACK_OK, "begin");
        step(5u, 1u);
        if (until[k]) { for (int i = 0; i < 10; ++i) step(5u, 1u); step(200u, 0u); send(FWU_BLE, &v3, until[k]); }
        CHECK(ask(FWU_BLE, PV2_OP_FW_ABORT) == PV2_ACK_OK && s_held, "abort: the flash is free only when the task has stopped");
        CHECK(begin(FWU_BLE, &v3) == PV2_ACK_BUSY, "not before");
        settle();
        CHECK(s_m.phase == PV2_FW_IDLE && !s_held && !g_fwu.busy(), "stopped, phase %u", s_m.phase);
        block(FWU_BLE, &v3, s_m.next, 100u); step(200u, 10u);
        CHECK(s_m.phase == PV2_FW_IDLE, "data ignored");
        CHECK(update(FWU_USB, &v2) == PV2_FW_READY && slot1_is(&v2) && fm_violations == 0u, "then another one, over the other link");
        CHECK(ask(FWU_USB, PV2_OP_FW_ABORT) == PV2_ACK_OK && ask(FWU_USB, PV2_OP_FW_APPLY) == PV2_ACK_REJECTED, "given up when ready");
    }
}

static void test_errors(void)
{
    factory();
    start(FWU_BLE, &v2); send(FWU_BLE, &v2, 20000u);
    for (uint32_t t = 0; t < FWU_TIMEOUT_MS - 1000u; t += 100u) step(100u, 10u);
    CHECK(s_m.phase == PV2_FW_RECEIVING, "waits 2 minutes");
    for (int k = 0; k < 30; ++k) step(100u, 10u);
    CHECK(s_m.phase == PV2_FW_FAILED && s_m.error == PV2_FWE_TIMEOUT && !s_held, "then gives the arming back: %u %u", s_m.phase, s_m.error);

    factory(); s_bad_erase = 1u;
    CHECK(begin(FWU_BLE, &v2) == PV2_ACK_OK, "begin"); settle();
    CHECK(s_m.phase == PV2_FW_FAILED && s_m.error == PV2_FWE_FLASH && !s_held, "erase fails");
    factory(); start(FWU_BLE, &v2); s_bad_program = 1u; send(FWU_BLE, &v2, v2.n); settle();
    CHECK(s_m.phase == PV2_FW_FAILED && s_m.error == PV2_FWE_FLASH && !s_held, "write fails");
    factory(); CHECK(update(FWU_BLE, &v2) == PV2_FW_READY, "ready"); s_request_fails = 1u;
    CHECK(ask(FWU_BLE, PV2_OP_FW_APPLY) == PV2_ACK_OK, "apply"); settle(); settle(); settle();
    CHECK(s_m.phase == PV2_FW_FAILED && s_restarts == 0u && !s_held, "request fails: no restart");
}

/* the power fails during the transfer: the running image is intact, nothing is requested, the next update works */
static void test_power(void)
{
    static const uint32_t at[] = { 1u, 2u, 3u, 4u, 5u, 100u, 2000u };
    for (unsigned k = 0; k < sizeof at / sizeof at[0]; ++k)
        for (unsigned kind = 0; kind < FM_CUT_KINDS; ++kind) {
            factory();
            fm_power_on();
            fm_cut_at(at[k], (fm_cut_t)kind);
            if (setjmp(fm_power_lost) == 0) { (void)update(FWU_USB, &v2); CHECK(0, "no cut at %u", (unsigned)at[k]); }
            fm_power_on();
            power_on();
            memset(&s_m, 0, sizeof s_m);
            CHECK(slot0_ok() && boot_swap_type() == BOOT_SWAP_TYPE_NONE, "cut at %u/%u: the old firmware goes on", (unsigned)at[k], kind);
            CHECK(update(FWU_USB, &v2) == PV2_FW_READY && slot1_is(&v2) && fm_violations == 0u, "cut at %u/%u: then again", (unsigned)at[k], kind);
        }
}

static void test_info(void)
{
    pv2_fw_t m;
    factory();
    g_fwu.info(FWU_BLE, &m);
    CHECK(m.phase == PV2_FW_IDLE && m.chunk == 179u && m.max == MAP_IMAGE_MAX && m.room == 0u && (m.flags & PV2_FWF_CONFIRMED), "idle");
    uint8_t found = 0u, board = 0u;
    for (uint32_t k = v1.n - 400u; k + 8u <= v1.n; ++k) {
        found |= (uint8_t)(memcmp(&v1.d[k], m.run, 8u) == 0);
        board |= (uint8_t)(memcmp(&v1.d[k], &m.board, 4u) == 0);
    }
    CHECK(found && board, "the hash of the running image and its board are in the file");
    g_fwu.info(FWU_USB, &m);
    CHECK(m.chunk == 240u, "USB: %u", m.chunk);
    fm_new(); power_on(); g_fwu.info(FWU_USB, &m);
    static const uint8_t none[8];
    CHECK(memcmp(m.run, none, 8u) == 0, "loaded without a signature: no hash");
}

int main(void)
{
    load(&v1, "v1"); load(&v2, "v2"); load(&v3, "v3"); load(&big, "big"); load(&nucleo, "nucleo"); load(&noboard, "noboard"); load(&badkey, "badkey"); load(&reserve, "reserve");
    srand(1);
    test_info();
    test_good(&v2, FWU_USB, 0u, "USB");
    test_good(&v2, FWU_BLE, 0u, "BLE");
    test_good(&v3, FWU_BLE, 15u, "BLE with losses");
    test_good(&big, FWU_USB, 2u, "the largest");
    test_good(&reserve, FWU_USB, 0u, "signed with the reserve key");
    test_resume();
    test_refused();
    test_images();
    test_abort();
    test_errors();
    test_power();
    printf("fw_update_test: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail != 0;
}
