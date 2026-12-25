/**
 * The bridge application on the PC: phone -> stamp in the interrupt -> BLE thread -> ble_pipe -> bridge_tx -> a wire with
 * flow control -> bridge_fc.c of the flight MCU. The link itself (losses, damage, priorities) is tested in
 * 00 - FC_FW/Tests/host/test_bridge.c.
 */
#include "app_link.h"
#include "ble_pipe.h"
#include "bridge_fc.h"
#include "evt_time.h"
#include "bridge_tx.h"
#include "proto_v2.h"
#include "tlm_ble.h"
#include <stdio.h>
#include <string.h>

static int s_pass, s_fail;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); puts(""); } } while (0)

static uint32_t   T;                        /* ms */
static bwb_t      B;
static bfc_t      H;
static ltx_t      X;
static evt_time_t E;
static bl_status_t ST = { .fw = { 0, 1, 0 } };

/* ------------------------------------------------------------ wire: 200 bytes in a ms, stopped by CTS */
static const uint8_t *w_p;
static uint16_t w_n;
static int s_cts, s_stops, s_wakes;
static int s_healthy = 1;
static uint16_t w_next(uint32_t now, uint8_t *out, uint16_t cap) { return bwb_next(&B, now, s_healthy ? &ST : NULL, out, cap); }
static void w_start(const uint8_t *p, uint16_t n) { CHECK(w_n == 0u, "a frame starts while another is on the wire"); w_p = p; w_n = n; }
static void w_stop(void) { w_n = 0u; s_stops++; }
static void wake(void) { s_wakes++; }
static void wire_ms(void)
{
    for (int k = 0; k < 200 && s_cts; ++k) {
        if (!w_n) { ltx_step(&X, T); if (!w_n) return; }
        bfc_rx(&H, w_p++, 1u, T);
        if (--w_n == 0u) ltx_done(&X);
    }
}

/* ------------------------------------------------------------ flight MCU */
static uint32_t s_n[256], s_rc_t;
static void on_cmd(const uint8_t *c, uint16_t n, uint32_t t) { (void)n; s_n[c[0]]++; if (c[0] == PV2_OP_RC) s_rc_t = t; }
static uint8_t  s_tlm[4096];
static uint16_t s_tlm_n, s_tlm_at;
static uint16_t peek(uint8_t *d, uint16_t max)
{
    uint16_t n = (uint16_t)(s_tlm_n - s_tlm_at);
    if (n > max) n = max;
    memcpy(d, &s_tlm[s_tlm_at], n);
    return n;
}
static void consume(uint16_t n) { s_tlm_at = (uint16_t)(s_tlm_at + n); }

/* ------------------------------------------------------------ radio core and BLE thread */
typedef struct { uint8_t len, b[20]; } pkt_t;
static pkt_t s_pkt[64];
static uint32_t s_in, s_out;
static int s_blocked;                       /* the BLE thread does not run */
static void phone(const uint8_t *c, uint8_t n)
{
    pkt_t *p = &s_pkt[s_in++ % 64u];
    p->len = n; memcpy(p->b, c, n);
    et_put(&E, p, T);
}
static void ble_thread(void)
{
    while (!s_blocked && s_out != s_in) {
        pkt_t *p = &s_pkt[s_out++ % 64u];
        ble_pipe_arrival(et_take(&E, p, T));
        appl_on_cmd_write(p->b, p->len, T);
    }
}
static void run(uint32_t ms)
{
    while (ms--) { ble_thread(); ltx_step(&X, T); wire_ms(); T++; }
}

static const uint8_t KILL[6] = { PV2_OP_KILL, 1, 'K', 'I', 'L', 'L' }, LAND[2] = { PV2_OP_LAND, 2 };
static const uint8_t ARM[4] = { PV2_OP_ARM, 3, 0xA5, 0x5A }, RC[11] = { PV2_OP_RC };

static void reset(uint32_t t0)
{
    static const bfc_cfg_t cfg = { on_cmd, peek, consume };
    static const ltx_port_t port = { w_next, w_start, w_stop };
    T = t0;
    bwb_init(&B); bfc_init(&H, &cfg); ltx_init(&X, &port);
    memset(&E, 0, sizeof E); memset(s_n, 0, sizeof s_n);
    ble_pipe_init(&B, wake);
    tlm_ble_reset(); tlm_ble_set_state(TLM_BLE_STREAMING);
    w_n = 0u; s_cts = 1; s_stops = 0; s_wakes = 0; s_blocked = 0; s_in = s_out = 0u; s_tlm_n = s_tlm_at = 0u;
}

/* ------------------------------------------------------------ tests */
static void test_evt_time(void)
{
    static evt_time_t e;
    static char k[ET_SLOTS + 1u];
    for (uint32_t i = 0; i <= ET_SLOTS; ++i) et_put(&e, &k[i], 5000u + i);
    CHECK(e.full == 1u, "one event more than the slots is counted: %u", (unsigned)e.full);
    int bad = 0;
    for (uint32_t i = 0; i < ET_SLOTS; ++i) bad += et_take(&e, &k[i], 9000u) != 5000u + i;
    CHECK(!bad && !e.missing, "%d wrong times", bad);
    CHECK(et_take(&e, &k[ET_SLOTS], 9000u) == 9000u - ET_UNKNOWN_MS && e.missing == 1u, "without a stamp: old");
    et_put(&e, &k[0], 7000u);
    CHECK(et_take(&e, &k[0], 9000u) == 7000u, "the same buffer again, with its new time");
    CHECK(et_take(&e, &k[0], 9000u) == 8000u, "a stamp is used once");
}

static void test_normal(uint32_t t0)
{
    reset(t0);
    uint32_t late = 0;
    for (int i = 0; i < 250; ++i) { phone(RC, sizeof RC); run(40u); if (T - s_rc_t > 41u) late++; }
    CHECK(s_n[PV2_OP_RC] == 250u && !late, "RC at 25 Hz: %u of 250, %u late", (unsigned)s_n[PV2_OP_RC], (unsigned)late);
    CHECK(s_wakes == 250, "the sender is woken at every write: %d", s_wakes);
    CHECK(!s_stops && !E.missing && !E.full, "no frame cut");
    phone(KILL, 6u); run(1u);
    CHECK(bfc_kill_pending(&H), "KILL within 1 ms");
}

/* acceptance test 10, the part the bridge can see: frames held for 1 s behind a blocked BLE thread */
static void test_thread_blocked(void)
{
    reset(100000u);
    phone(RC, sizeof RC); run(40u);
    const uint32_t t_last = s_rc_t;
    s_blocked = 1;
    for (int i = 0; i < 25; ++i) { phone(RC, sizeof RC); run(40u); }
    phone(ARM, 4u); phone(LAND, 2u);
    run(600u);
    s_blocked = 0;
    run(20u);
    CHECK(s_n[PV2_OP_RC] == 1u && s_rc_t == t_last, "old RC dropped: %u passed", (unsigned)s_n[PV2_OP_RC] - 1u);
    CHECK(s_n[PV2_OP_ARM] == 0u && s_n[PV2_OP_LAND] == 1u, "old ARM dropped, LAND passes");
    phone(RC, sizeof RC); run(2u);
    CHECK(s_n[PV2_OP_RC] == 2u, "a new RC passes");
    s_blocked = 1; phone(KILL, 6u); run(5000u); s_blocked = 0; run(2u);
    CHECK(bfc_kill_pending(&H), "a KILL passes however old it is");
}

/* the flight MCU stops reading in the middle of a frame (CTS), for a time from 0 to 2 s */
static void test_wire_blocked(void)
{
    int old = 0, nokill = 0, cut = 0;
    for (uint32_t hold = 0; hold <= 2000u; hold += (hold < 20u ? 1u : 97u))
        for (uint32_t at = 0; at < 20u; ++at) {
            reset(100000u);
            phone(RC, sizeof RC); ble_thread();
            ltx_step(&X, T);
            for (uint32_t i = 0; i < at && w_n; ++i) bfc_rx(&H, w_p++, 1u, T), --w_n;   /* at bytes, then CTS stops */
            if (!w_n) ltx_done(&X);
            s_cts = 0;
            const uint32_t t_rc = T;
            run(hold);
            phone(KILL, 6u);
            run(3u);
            s_cts = 1;
            const uint32_t n0 = s_n[PV2_OP_RC];
            run(12u);
            old += s_n[PV2_OP_RC] != n0 && (int32_t)(s_rc_t - t_rc) > (int32_t)LTX_STUCK_MS + 1;
            nokill += !bfc_kill_pending(&H);
            cut += s_stops != 0;
        }
    CHECK(!old, "%d old RC looked fresh", old);
    CHECK(!nokill, "%d KILL not there 12 ms after the wire is free", nokill);
    CHECK(cut > 100, "the case was tested: %d cuts", cut);
}

static void test_downlink(void)
{
    reset(5000u);
    for (uint32_t i = 0; i < sizeof s_tlm; ++i) s_tlm[i] = (uint8_t)(i * 7u);
    s_tlm_n = sizeof s_tlm;
    tlm_ble_set_mtu(247u);
    uint8_t f[BL_WIRE_MAX], out[244];
    uint32_t got = 0; int bad = 0;
    for (int ms = 0; ms < 400 && got < sizeof s_tlm; ++ms) {
        const uint16_t n = bfc_next(&H, T, 244u, f, sizeof f);
        if (n) bwb_rx(&B, f, n);
        if (ms % 10 == 0)                   /* BleTxThread of ble_tlm_svc.c */
            for (uint16_t k; (k = tlm_ble_peek(out, tlm_ble_chunk_max())) != 0u; got += k) {
                for (uint16_t i = 0; i < k; ++i) bad += out[i] != s_tlm[got + i];
                tlm_ble_consume(k);
            }
        run(1u);
    }
    CHECK(got == sizeof s_tlm && !bad, "telemetry: %u of %u bytes, %d wrong", (unsigned)got, (unsigned)sizeof s_tlm, bad);
}

static void test_status(void)
{
    reset(5000u);
    tlm_ble_set_mtu(247u);
    ble_pipe_status(&ST); ST.rssi = -61;
    run(150u);
    bl_status_t s = { 0 };
    CHECK(bfc_status(&H, &s) && s.ble_state == TLM_BLE_STREAMING && s.mtu == 247u && s.rssi == -61 && s.fw[1] == 1u,
          "STATUS: state %u mtu %u rssi %d", s.ble_state, s.mtu, s.rssi);
    tlm_ble_set_state(TLM_BLE_READY); ble_pipe_status(&ST);
    CHECK(ST.ble_state == TLM_BLE_READY && ST.mtu == 23u, "disconnected: MTU 23 again");
    const uint32_t n = H.status_seq;
    s_healthy = 0;
    for (int i = 0; i < 500; ++i) { ltx_step(&X, T); while (w_n) bfc_rx(&H, w_p++, 1u, T), --w_n; ltx_done(&X); T++; }
    CHECK(H.status_seq == n, "not healthy: no STATUS");
}

int main(void)
{
    test_evt_time();
    test_normal(1000u);
    test_normal(0xFFFFF000u);               /* over the wrap of the ms counter */
    test_thread_blocked();
    test_wire_blocked();
    test_downlink();
    test_status();
    printf("bridge app: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
