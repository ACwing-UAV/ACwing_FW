/**
 * @file  test_link.c
 * @brief The flight end of the link (app/bridge_app.c) with the real bridge code on the other side of a simulated wire, the
 *        real protocol task (app_task.c) and the real flight core: from the write of the phone to its answer.
 */
#include "bridge_app.h"
#include "test_frame.h"
#include "bridge_tx.h"
#include "bridge_wb.h"
#include "app_link.h"
#include "app_task.h"
#include "cfg_store.h"
#include "ext_sens.h"
#include "fc_core.h"
#include "fw_update.h"
#include "log_task.h"
#include "usb_link.h"
#include "no_arm.h"
#include "rom_model.h"
#include "params.h"
#include "proto_v2.h"
#include "telemetry.h"
#include "tlm_ble.h"
#include <stdio.h>
#include <string.h>

static int s_checks, s_fail;
#define CHECK(c, ...) do { s_checks++; if (!(c)) { s_fail++; printf("FAIL %s:%d ", __func__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* ================================================================ what the board gives */
static cfg_image_t s_saved;
static uint32_t s_saved_len;
uint32_t cfg_flash_read(uint8_t id, void *dst, uint32_t cap) { (void)id; memcpy(dst, &s_saved, s_saved_len < cap ? s_saved_len : cap); return s_saved_len; }
int cfg_flash_write(uint8_t id, const void *d, uint32_t n) { (void)id; memcpy(&s_saved, d, n); s_saved_len = n; return 0; }
uint16_t ext_sensors(void) { return 0u; }
int ext_gnss_read(ext_gnss_t *g) { (void)g; return 0; }

/* ================================================================ the wire and the bridge */
static uint32_t T;                          /* ms, both clocks */
static bwb_t    B;
static uint8_t  s_alive, s_reads;           /* the bridge works; it reads (CTS) */
static bl_status_t ST;
static uint8_t  s_low;                      /* reset pin */
static uint32_t s_pulses, s_pulse_t[16], s_stops;
static const uint8_t *s_tx;
static uint16_t s_tx_n;

/* its chip: the ROM bootloader when the boot pin was high at the reset. The firmware tells the version at the end of the flash image */
#define IMG_LEN 9000u
static uint8_t s_img[IMG_LEN], s_can_load, s_is_armed, s_no_radio;
static const brl_image_t k_img = { s_img, IMG_LEN, { 0u, 1u, 2u } };
void rm_out(const uint8_t *d, uint32_t n) { ba_rx(d, n, T); }
static void p_rom(uint8_t on) { g_rm.boot0 = on; g_rm.fast = (uint8_t)!on; }
static uint8_t still(void) { return (uint8_t)!s_is_armed; }

static void p_start(const uint8_t *d, uint16_t n) { CHECK(!s_tx, "one frame at a time"); s_tx = d; s_tx_n = n; }
static void p_stop(void) { s_tx = NULL; s_stops++; }
static void p_reset(uint8_t low)
{
    if (low && !s_low && s_pulses < 16u) s_pulse_t[s_pulses++] = T;
    s_low = low;
    if (s_can_load) {
        rm_reset(low);
        s_alive = (uint8_t)(!low && !s_no_radio && !g_rm.in_rom && g_rm.flash[0] != 0xFFu);
    }
    if (low) { bwb_init(&B); memset(&ST, 0, sizeof ST); ST.ble_state = TLM_BLE_READY; ST.mtu = 23u; memcpy(ST.fw, &g_rm.flash[IMG_LEN - 3u], 3u); }     /* it starts again */
}

static uint8_t s_app_runs = 1u;
static const app_fw_t *s_fw;                /* the firmware update; NULL: a firmware without it */
static uint32_t s_est;

static void tick(void)
{
    uint8_t f[BL_WIRE_MAX];
    T++;
    if (s_tx && s_reads) {
        const uint8_t *d = s_tx;
        s_tx = NULL;
        const uint16_t n = s_tx_n;
        if (s_alive && !s_low) bwb_rx(&B, d, n);
        const uint8_t rom = (uint8_t)(s_can_load && g_rm.in_rom && !s_low);
        if (rom) { uint8_t c[BRL_FRAME_MAX]; memcpy(c, d, n); ba_tx_done(); rm_in(c, n); ba_step(T); return; }
        ba_tx_done();
    }
    if (s_alive && !s_low)
        for (int i = 0; i < 4; ++i) {
            const uint16_t n = bwb_next(&B, T, &ST, f, sizeof f);
            if (n) ba_rx(f, n, T);
        }
    ba_step(T);
    if (s_app_runs && T % 5u == 0u) app_step(T);
    if (s_fw) { log_task_step(T); for (int i = 0; i < 6 && fwu_work(); ++i) { } }
    if (T % 4u == 0u) {
        static fc_vert_t v;
        v.valid = v.tof_valid = v.tof_ground = 1u; v.cos_tilt = v.f_g = 1.0f; v.v_cell = 4.1f;
        fc_service(T, (uint8_t)s_est, &v);
    }
}

/* ================================================================ the phone */
static uint8_t  s_in[1u << 16];
static uint32_t s_in_n;
static uint8_t  s_beat;

static void write_cmd(uint8_t op, uint8_t seq, const void *p, uint8_t n)
{
    uint8_t c[BL_CMD_MAX] = { op, seq };
    if (n) memcpy(&c[2], p, n);
    bwb_on_write(&B, c, (uint16_t)(n + 2u), T);
}

static void run(uint32_t ms)
{
    uint8_t d[BL_CHUNK_MAX];
    while (ms--) {
        if (s_beat && T % 200u == 0u) write_cmd(PV2_OP_HEARTBEAT, 0u, NULL, 0u);
        tick();
        if (ST.ble_state != TLM_BLE_STREAMING) { bwb_data_discard(&B); continue; }
        const uint16_t n = bwb_data_peek(&B, d, (uint16_t)(ST.mtu - 3u));
        bwb_data_consume(&B, n);
        if (s_in_n + n <= sizeof s_in) { memcpy(&s_in[s_in_n], d, n); s_in_n += n; }
    }
}

/* the k-th frame of a type since the last clear, NULL = none; its payload */
static const uint8_t *frame(uint8_t type, unsigned k, uint8_t *first)
{
    unsigned any = 0u;
    for (uint32_t i = 0; i + 6u <= s_in_n;) {
        const uint8_t len = s_in[i + 3u];
        if (s_in[i] != 0xA5u || s_in[i + 1u] != 0x5Au || i + len + 6u > s_in_n) { i++; continue; }
        if (!any++ && first) *first = s_in[i + 2u];
        if (s_in[i + 2u] == type && !k--) return &s_in[i + 4u];
        i += len + 6u;
    }
    return NULL;
}
static const pv2_ack_t *ack_of(uint8_t op, uint8_t seq)
{
    const uint8_t *p;
    for (unsigned k = 0; (p = frame(PV2_FT_ACK, k, NULL)) != NULL; ++k)
        if (((const pv2_ack_t *)p)->op == op && ((const pv2_ack_t *)p)->seq == seq) return (const pv2_ack_t *)p;
    return NULL;
}

/* ================================================================ */
static const uint8_t MAGIC[2] = { PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
static uint8_t refusal(uint8_t op) { (void)op; return ba_healthy() ? 0u : PV2_R_NO_BRIDGE; }

static void set_up(void)
{
    const ba_port_t port = { p_start, p_stop, p_reset, s_can_load ? p_rom : NULL, still, s_can_load ? &k_img : NULL };
    static const float none[3];
    const app_task_cfg_t a = { .hw_rev = 'B', .n_motors = 4u, .fw = s_fw };
    s_saved_len = 0u;
    T = 1000u;
    s_tx = NULL; s_low = 0u; s_pulses = s_stops = 0u; s_in_n = 0u; s_beat = 0u;
    s_alive = s_reads = s_app_runs = 1u; s_est = 0u;
    appl_reset();
    tlm_ble_reset();
    (void)app_task_boot(none);
    no_arm_init(ba_kill_take, NULL);
    app_init(&a);
    ba_init(&port, T);
}

/* as set_up, with a flight core that may arm: no protocol task, dispatch() instead */
static void set_up_normal(void)
{
    uint8_t why;
    set_up();
    s_app_runs = 0u; s_est = 1u;
    const fc_config_t c = { .sensors = 0xFFFFu, .n_motors = 4u, .motors_built = 1u, .board_refusal = refusal, .kill_take = ba_kill_take };
    fc_init(&c);
    fc_set_ground_info(1u, 0u, 0u);
    (void)params_set(g_param_def[P_FLIGHT_AREA].id, 2.0f, &why);
    test_frame();
}
static void dispatch(void)
{
    appl_cmd_t a;
    while (appl_pop(&a)) {
        fc_cmd_t c;
        memset(&c, 0, sizeof c);
        c.op = a.b[0]; c.seq = a.b[1]; c.len = (uint8_t)(a.len - 2u); memcpy(c.p, &a.b[2], c.len);
        (void)fc_post(&c);
    }
}
static fc_res_t result(void) { fc_res_t r; memset(&r, 0xEE, sizeof r); dispatch(); run(8u); while (fc_take_result(&r)) { } return r; }
static uint8_t armed(void) { fc_state_t s; fc_snapshot(&s); return s.armed; }
static void connect_phone(void) { ST.mtu = 247u; ST.rssi = -50; ST.ble_state = TLM_BLE_STREAMING; s_beat = 1u; }

static void test_start(void)
{
    set_up();
    CHECK(s_low && s_pulses == 1u && !ba_healthy(), "the bridge starts in reset");
    run(9u);   CHECK(s_low, "for 10 ms");
    run(3u);   CHECK(!s_low, "then released");
    run(120u); CHECK(ba_healthy() && tlm_ble_state() == TLM_BLE_READY, "healthy after the first STATUS, state %d", tlm_ble_state());
    run(5000u);
    ba_info_t i; ba_info(&i);
    CHECK(s_pulses == 1u && i.resets == 0u && i.bad == 0u && i.lost == 0u, "no other reset: %u, bad %u lost %u", (unsigned)s_pulses, (unsigned)i.bad, (unsigned)i.lost);
}

static void test_session(void)
{
    uint8_t first = 0u;
    set_up();
    run(200u);
    connect_phone();
    run(1000u);
    CHECK(tlm_ble_state() == TLM_BLE_STREAMING && tlm_ble_mtu() == 247u, "state and MTU of the bridge");
    const pv2_caps_t *c = (const pv2_caps_t *)frame(PV2_FT_CAPS, 0u, &first);
    CHECK(c && first == PV2_FT_CAPS && c->hw_rev == 'B', "CAPS is the first frame, type %u", first);
    CHECK(frame(PV2_FT_FLIGHT, 5u, NULL) != NULL, "FLIGHT arrives");
    write_cmd(PV2_OP_ARM, 9u, MAGIC, 2u);
    run(200u);
    const pv2_ack_t *k = ack_of(PV2_OP_ARM, 9u);
    CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_MOTORS_DISABLED, "ARM: %d, %d", k ? k->result : -1, k ? k->reason : -1);
    write_cmd(PV2_OP_KILL, 10u, "KILL", 4u);
    run(200u);
    k = ack_of(PV2_OP_KILL, 10u);
    CHECK(k && k->result == PV2_ACK_OK && !ba_kill_pending() && !bwb_kill_pending(&B), "KILL acknowledged at both levels");

    ST.ble_state = TLM_BLE_READY; s_beat = 0u;
    run(150u);
    CHECK(appl_link_down() && tlm_ble_state() == TLM_BLE_READY && !tlm_ble_queued(), "the bridge says that the phone is gone");
    connect_phone(); run(500u);
    /* gone while frames wait: they are not for the next phone */
    static uint8_t f[TLM_FRAME_MAX];
    static const uint8_t st[71];
    const uint16_t len = (uint16_t)tlm_encode(TLM_TYPE_STATUS, st, sizeof st, f, sizeof f);
    s_reads = 0u; run(300u);
    while (tlm_ble_push(f, len) == 0) { }
    ST.ble_state = TLM_BLE_READY;
    uint16_t waiting = 0u;
    for (unsigned t = 0; t < 200u && tlm_ble_state() == TLM_BLE_STREAMING; ++t) { waiting = tlm_ble_queued(); run(1u); }
    CHECK(waiting > 0u && tlm_ble_queued() == 0u, "dropped: %u, then %u", waiting, tlm_ble_queued());
    s_reads = 1u; run(50u);
    connect_phone(); s_in_n = 0u;
    run(500u);
    CHECK(frame(PV2_FT_CAPS, 0u, &first) && first == PV2_FT_CAPS && !appl_link_down(), "back: CAPS first again");
}

static void test_dead_bridge(void)
{
    fc_res_t r;
    set_up_normal();
    run(3100u);                                     /* the reset at the start counts for the 3 s */
    connect_phone();
    run(300u);
    write_cmd(PV2_OP_ARM, 1u, MAGIC, 2u); run(5u);
    r = result();
    CHECK(r.result == PV2_ACK_OK && armed(), "armed with a bridge that works: %u/%u", r.result, r.reason);

    s_alive = 0u;
    const uint32_t t0 = T;
    run(380u); CHECK(ba_healthy() && s_pulses == 1u, "0.38 s of silence: nothing");
    run(170u); CHECK(!ba_healthy() && s_pulses == 2u && s_pulse_t[1] - t0 <= 520u, "reset within 0.5 s of the last STATUS");
    CHECK(tlm_ble_state() == TLM_BLE_OFF && !appl_link_down(), "the phone is not declared lost");
    run(12000u);
    for (unsigned i = 2; i < s_pulses; ++i) CHECK(s_pulse_t[i] - s_pulse_t[i - 1u] >= 3000u, "3 s between two resets: %u", (unsigned)(s_pulse_t[i] - s_pulse_t[i - 1u]));
    CHECK(s_pulses >= 5u, "it keeps trying: %u", (unsigned)s_pulses);
    CHECK(!armed(), "on the ground a silent phone disarms");

    fc_cmd_t c; memset(&c, 0, sizeof c);
    c.op = PV2_OP_ARM; c.len = 2u; memcpy(c.p, MAGIC, 2u);
    (void)fc_post(&c); run(8u);
    while (fc_take_result(&r)) { }
    CHECK(r.result == PV2_ACK_REJECTED && r.reason == PV2_R_NO_BRIDGE, "no arming: %u/%u", r.result, r.reason);

    fc_event_t e; uint32_t n = 0u, last = 0u;
    while (fc_take_event(&e)) if (e.code == PV2_E_BRIDGE_RESET) { n++; last = (uint32_t)e.arg; }
    CHECK(n == s_pulses - 1u && last == n, "one event per reset: %u, last %u", (unsigned)n, (unsigned)last);
    s_alive = 1u;
    run(3200u); connect_phone(); run(300u);
    CHECK(ba_healthy() && tlm_ble_state() == TLM_BLE_STREAMING, "back");
    write_cmd(PV2_OP_ARM, 2u, MAGIC, 2u); run(5u);
    r = result(); CHECK(r.result == PV2_ACK_OK && armed(), "and it arms again: %u/%u", r.result, r.reason);
}

static void test_kill(void)
{
    set_up_normal();
    run(200u); connect_phone(); run(300u);
    write_cmd(PV2_OP_ARM, 1u, MAGIC, 2u); run(5u);
    fc_res_t r = result(); CHECK(armed(), "armed %u/%u", r.result, r.reason);
    /* the protocol task is blocked: nobody takes the commands */
    write_cmd(PV2_OP_ARM, 2u, MAGIC, 2u); run(3u);
    write_cmd(PV2_OP_KILL, 3u, "KILL", 4u);
    run(8u);
    CHECK(!armed() && !ba_kill_pending(), "KILL executed within 8 ms without the protocol task");
    r = result();
    CHECK(!armed() && r.op == PV2_OP_KILL, "the ARM written before it does not arm; last answer: op %02x", r.op);
    run(300u); dispatch(); run(8u); CHECK(!armed(), "still disarmed");
    write_cmd(PV2_OP_ARM, 4u, MAGIC, 2u); run(5u);
    r = result(); CHECK(armed(), "a new ARM arms: %u/%u", r.result, r.reason);
}

/* the bridge does not read (RTS high), then reads again */
static void test_blocked(void)
{
    ba_info_t i;
    set_up();
    run(3100u); connect_phone(); run(500u);
    s_reads = 0u;
    run(1000u); ba_info(&i);
    CHECK(i.stuck >= 4u && s_stops == i.stuck, "frames cut: %u, %u", (unsigned)i.stuck, (unsigned)s_stops);
    CHECK(ba_healthy() && s_pulses == 1u, "its STATUS still arrive: no reset");
    s_reads = 1u; run(300u); s_in_n = 0u;
    write_cmd(PV2_OP_ARM, 7u, MAGIC, 2u);
    run(400u);
    CHECK(ack_of(PV2_OP_ARM, 7u) != NULL, "the telemetry starts again");
    /* reset in the middle of a frame */
    s_reads = 0u; s_alive = 0u; run(600u);
    CHECK(s_pulses == 2u, "reset: %u", (unsigned)s_pulses); s_reads = s_alive = 1u;
    run(300u); CHECK(ba_healthy(), "healthy after it");
}

/* the bridge with another firmware, without one, and with the right one that does not work */
static void with_firmware(const uint8_t *fw)
{
    for (uint32_t i = 0; i < IMG_LEN; ++i) s_img[i] = (uint8_t)(i * 3u + 1u);
    memcpy(&s_img[IMG_LEN - 3u], k_img.fw, 3u);
    rm_blank();
    if (fw) { memcpy(g_rm.flash, s_img, IMG_LEN); memcpy(&g_rm.flash[IMG_LEN - 3u], fw, 3u); }
    rm_power();
    s_can_load = 1u;
    s_is_armed = 0u;
    set_up();
}
static void test_firmware(void)
{
    static const uint8_t old[3] = { 0u, 1u, 1u };
    with_firmware(old); s_is_armed = 1u; run(3000u);
    CHECK(ba_healthy() && !g_rm.writes && brl_state() == BRL_NONE, "armed: the bridge is not touched");
    s_is_armed = 0u; run(150u);
    CHECK(!ba_healthy() && brl_busy() && tlm_ble_state() == TLM_BLE_OFF, "disarmed: loading, and no arming meanwhile");
    run(10000u);
    CHECK(brl_state() == BRL_DONE && ba_healthy() && !memcmp(g_rm.flash, s_img, IMG_LEN) && !g_rm.bad, "loaded and healthy, state %d", brl_state());
    const uint32_t w = g_rm.writes;
    run(20000u);
    CHECK(g_rm.writes == w && ba_healthy(), "and no more");
    ST.mtu = 247u; ST.ble_state = TLM_BLE_STREAMING; run(1000u);
    CHECK(tlm_ble_state() == TLM_BLE_STREAMING, "the phone connects");

    with_firmware(NULL); run(30000u);
    ba_info_t e; ba_info(&e);
    CHECK(brl_state() == BRL_DONE && ba_healthy(), "an empty chip, state %d", brl_state());
    CHECK(e.resets == BA_DEAD_RESETS, "the count of the resets does not start again: %u", (unsigned)e.resets);

    with_firmware(k_img.fw); run(5000u);
    CHECK(ba_healthy() && brl_state() == BRL_NONE, "the right one: nothing to do");
    s_no_radio = 1u; s_alive = 0u; run(20000u);
    CHECK(brl_state() == BRL_SAME && !g_rm.erased, "right but dead (radio stack): not written, state %d", brl_state());
    s_no_radio = 0u;

    with_firmware(old); g_rm.mute = 1u; run(30000u);
    ba_info_t i; ba_info(&i);
    CHECK(brl_state() == BRL_FAILED && ba_healthy(), "no wire on the boot pin: two attempts, then the link works as before");
    s_can_load = 0u;
}

/* ================================================================ firmware update, over the whole path */
static uint8_t  s_slot[MAP_SLOT1_BYTES], s_new[60001], s_ring[FWU_RING];
static uint32_t s_restart;
static int  f_erase(uint32_t off) { memset(&s_slot[off], 0xFF, FLASH_SECTOR_BYTES); return 0; }
static int  f_program(uint32_t off, const uint32_t w[8]) { memcpy(&s_slot[off], w, 32u); return 0; }
static int  f_ok(void) { return 0; }
static uint8_t f_yes(void) { return 1u; }
static uint8_t f_max(uint8_t link) { return link == FWU_USB ? 246u : (uint8_t)(tlm_ble_mtu() - 3u); }
static void f_restart(void) { s_restart++; }

static void write_usb(uint8_t type, const void *p, uint8_t n)
{
    uint8_t f[4u + 255u + 2u];
    const size_t k = pv2_frame(type, p, n, f, sizeof f);
    usbl_rx_isr(f, (uint32_t)k);
}
static void send_block(uint8_t link, uint32_t off, uint32_t n)
{
    uint8_t c[250] = { PV2_OP_FW_DATA, 0u };
    memcpy(&c[2], &off, 4u);
    memcpy(&c[6], &s_new[off], n);
    if (link == FWU_USB) write_usb(PV2_FT_CMD, c, (uint8_t)(n + 6u));
    else bwb_on_write(&B, c, (uint16_t)(n + 6u), T);
}
static void to(uint8_t link, uint8_t op, uint8_t seq, const void *p, uint8_t n)
{
    uint8_t c[BL_CMD_MAX] = { op, seq };
    if (n) memcpy(&c[2], p, n);
    if (link == FWU_USB) write_usb(PV2_FT_CMD, c, (uint8_t)(n + 2u));
    else bwb_on_write(&B, c, (uint16_t)(n + 2u), T);
}
/* what the PC reads goes in s_in too: only one of the two links listens */
static void pass(uint8_t link, uint32_t ms)
{
    if (link == FWU_BLE) { run(ms); return; }
    while (ms--) {
        uint8_t d[512];
        uint32_t n;
        tick();
        while ((n = usbl_tx_peek(d, sizeof d)) != 0u) { if (s_in_n + n <= sizeof s_in) { memcpy(&s_in[s_in_n], d, n); s_in_n += n; } usbl_tx_consume(n); }
    }
}
static const pv2_fw_t *last_fw(void)
{
    const uint8_t *p, *l = NULL;
    for (unsigned k = 0; (p = frame(PV2_FT_FW, k, NULL)) != NULL; ++k) l = p;
    return (const pv2_fw_t *)l;
}

static void start_update(uint8_t link)
{
    const fwu_port_t p = { .erase = f_erase, .program = f_program, .check = f_ok, .request = f_ok, .confirmed = f_yes, .still = f_yes,
                           .cmd_max = f_max, .restart = f_restart, .ring = s_ring };
    const log_task_cfg_t l = { .hw_rev = 'B' };
    uint8_t b[12] = { 0 };
    const uint32_t size = sizeof s_new;
    for (uint32_t i = 0; i < size; ++i) s_new[i] = (uint8_t)(i * 7u + (i >> 8));
    memset(s_slot, 0, sizeof s_slot);
    s_restart = 0u;
    s_fw = NULL;
    fwu_init(&p);
    s_fw = &g_fwu;
    set_up();
    log_task_init(&l);
    appl_on_bulk(fwu_data_ble);
    usbl_on_bulk(fwu_data_usb);
    run(200u);
    if (link == FWU_USB) { usbl_set_configured(1u); usbl_set_dtr(1u); } else connect_phone();
    pass(link, 400u);
    s_in_n = 0u;
    memcpy(b, &size, 4u); b[4] = 0x77u;
    to(link, PV2_OP_FW_BEGIN, 1u, b, 12u);
    pass(link, 100u);
    const pv2_ack_t *k = ack_of(PV2_OP_FW_BEGIN, 1u);
    const pv2_fw_t *m = last_fw();
    CHECK(k && k->result == PV2_ACK_OK, "begin: %d/%d", k ? k->result : -1, k ? k->reason : -1);
    CHECK(m && m->phase == PV2_FW_RECEIVING && m->room == FWU_ROOM_MAX && m->chunk == (link == FWU_USB ? 240u : 238u), "ready for the data, chunk %u", m ? m->chunk : 0u);
}

static uint32_t transfer(uint8_t link, uint32_t until)
{
    const pv2_fw_t *m = last_fw();
    const uint32_t t0 = T;
    uint32_t at = m->next;
    while (m->next < until && T - t0 < 20000u) {
        for (int i = 0; i < 3 && at < m->next + m->room && at < until; ++i) {
            const uint32_t n = until - at < m->chunk ? until - at : m->chunk;
            if (at + n > m->next + m->room) break;
            send_block(link, at, n);
            at += n;
        }
        pass(link, 2u);
        if (s_in_n > sizeof s_in / 2u) { memmove(s_in, &s_in[s_in_n - 8192u], 8192u); s_in_n = 8192u; }
        const pv2_fw_t *k = last_fw();
        if (k) m = k;
    }
    return T - t0;
}

static void test_update(uint8_t link)
{
    start_update(link);
    uint32_t ms = transfer(link, 30000u);
    /* in the middle: no arming, no saving; a KILL is answered as always */
    s_in_n = 0u;
    to(link, PV2_OP_PARAM_SAVE, 2u, NULL, 0u);
    to(link, PV2_OP_REQUEST, 3u, "\x05", 1u);
    if (link == FWU_BLE) { to(link, PV2_OP_ARM, 4u, MAGIC, 2u); pass(link, 50u); to(link, PV2_OP_KILL, 5u, "KILL", 4u); }
    pass(link, 300u);
    const pv2_ack_t *k = ack_of(PV2_OP_PARAM_SAVE, 2u);
    CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_FW_UPDATE, "PARAM_SAVE: %d/%d", k ? k->result : -1, k ? k->reason : -1);
    k = ack_of(PV2_OP_REQUEST, 3u);
    CHECK(k && k->result == PV2_ACK_OK, "the reads go on");
    if (link == FWU_BLE) {
        k = ack_of(PV2_OP_ARM, 4u);  CHECK(k && k->result == PV2_ACK_REJECTED && k->reason == PV2_R_FW_UPDATE, "ARM refused: %d", k ? k->reason : -1);
        k = ack_of(PV2_OP_KILL, 5u); CHECK(k && k->result == PV2_ACK_OK, "KILL");
    }
    ms += transfer(link, sizeof s_new);
    pass(link, 100u);
    const pv2_fw_t *m = last_fw();
    CHECK(m && m->phase == PV2_FW_READY && memcmp(s_slot, s_new, sizeof s_new) == 0, "received, phase %u next %u", m ? m->phase : 99u, m ? (unsigned)m->next : 0u);
    CHECK(ms < 1000u && B.bulk_full == 0u, "in %u ms, %u blocks lost in the bridge", (unsigned)ms, (unsigned)B.bulk_full);
    to(link, PV2_OP_FW_APPLY, 6u, NULL, 0u);
    pass(link, 200u);
    k = ack_of(PV2_OP_FW_APPLY, 6u);
    CHECK(k && k->result == PV2_ACK_OK && !s_restart, "apply: the answer before the restart");
    pass(link, 600u);
    CHECK(s_restart > 0u, "restart");
}

static void test_no_update(void)
{
    s_fw = NULL;
    set_up(); run(200u); connect_phone(); run(300u); s_in_n = 0u;
    write_cmd(PV2_OP_FW_INFO, 1u, NULL, 0u); run(100u);
    const pv2_ack_t *k = ack_of(PV2_OP_FW_INFO, 1u);
    CHECK(k && k->result == PV2_ACK_UNSUPPORTED, "a firmware without the bootloader: UNSUPPORTED");
}

int main(void)
{
    test_start();
    test_session();
    test_dead_bridge();
    test_kill();
    test_blocked();
    test_firmware();
    test_update(FWU_BLE);
    test_update(FWU_USB);
    test_no_update();
    printf("link: %d checks, %d failed\n", s_checks, s_fail);
    return s_fail ? 1 : 0;
}
