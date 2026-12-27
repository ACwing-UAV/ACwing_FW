/**
 * Host tests of the flight MCU <-> BLE bridge link (ADR 0016): both ends (bridge_wb.c, bridge_fc.c), the frames
 * (bridge_link.c) and the supervision (bridge_sup.c), with the real app_link.c behind the flight end and the real
 * failsafe rule of the silence. The wire loses, corrupts and cuts frames; the two MCUs have different clocks.
 */
#include "bridge_wb.h"
#include "bridge_fc.h"
#include "bridge_sup.h"
#include "app_link.h"
#include "proto_v2.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

/* deterministic random numbers: every run is the same */
static uint32_t s_rng;
static uint32_t rnd(void) { s_rng ^= s_rng << 13; s_rng ^= s_rng >> 17; s_rng ^= s_rng << 5; return s_rng; }
static int chance(uint32_t pct) { return rnd() % 100u < pct; }

/* ------------------------------------------------------------------ the two ends and the wire */
static bwb_t   B;
static bfc_t   H;
static blive_t L;
static uint32_t T_us;                   /* true time */
static int32_t  s_ppm;                  /* bridge clock against the flight clock */
static uint32_t s_off_b;                /* offset of the bridge clock */
static uint32_t s_loss_up, s_loss_dn, s_corrupt, s_cut;     /* percent of the frames */
static int      s_hold_down;            /* downlink blocked (CTS) */
static uint32_t now_h(void) { return T_us / 1000u; }
static uint32_t now_b(void) { return s_off_b + (uint32_t)(((uint64_t)T_us * (uint64_t)(1000000 + s_ppm)) / 1000000000u); }

/* telemetry source and sink: a byte stream 0,1,2,... with a period that is not a power of 2 */
static uint32_t s_src, s_src_avail, s_nsink, s_ncmd;
static uint16_t src_peek(uint8_t *d, uint16_t max)
{
    const uint32_t have = s_src_avail - s_src;
    const uint16_t n = (uint16_t)(have < max ? have : max);
    for (uint16_t i = 0; i < n; ++i) d[i] = (uint8_t)((s_src + i) % 251u);
    return n;
}
static void src_consume(uint16_t n) { s_src += n; }

static uint8_t  s_last_op, s_last_len;
static uint32_t s_last_t, s_op_count[256];
static void sink(const uint8_t *c, uint16_t len, uint32_t t)
{
    s_ncmd++; s_last_op = c[0]; s_last_len = (uint8_t)len; s_last_t = t; s_op_count[c[0]]++;
    appl_on_cmd_write(c, len, t);
}

static const bl_status_t ST = { 3u, 1u, 247u, -60, { 1u, 2u, 3u } };

static void reset_all(void)
{
    static const bfc_cfg_t c = { sink, src_peek, src_consume };
    bwb_init(&B); bfc_init(&H, &c); blive_init(&L); appl_reset();
    s_rng = 2463534242u; T_us = 5000000u; s_ppm = 0; s_off_b = 0u;
    s_loss_up = s_loss_dn = s_corrupt = s_cut = 0u; s_hold_down = 0;
    s_src = s_src_avail = s_nsink = s_ncmd = 0u;
    memset(s_op_count, 0, sizeof s_op_count);
}

/* one frame over the wire: lost, one bit flipped, or cut */
static uint16_t wire(uint8_t *f, uint16_t n, uint32_t loss)
{
    if (chance(loss)) return 0u;
    if (chance(s_corrupt)) f[rnd() % n] ^= (uint8_t)(1u << (rnd() % 8u));
    if (chance(s_cut)) n = (uint16_t)(rnd() % n);
    return n;
}

static int up_once(const bl_status_t *st)
{
    uint8_t f[BL_WIRE_MAX];
    uint16_t n = bwb_next(&B, now_b(), st, f, sizeof f);
    if (!n) return 0;
    n = wire(f, n, s_loss_up);
    bfc_rx(&H, f, n, now_h());
    return 1;
}
static int down_once(void)
{
    uint8_t f[BL_WIRE_MAX];
    if (s_hold_down) return 0;
    uint16_t n = bfc_next(&H, now_h(), BL_CHUNK_MAX, f, sizeof f);
    if (!n) return 0;
    n = wire(f, n, s_loss_dn);
    bwb_rx(&B, f, n);
    return 1;
}
/* 1 ms: at 2 Mbaud up to 200 bytes in each direction, here up to 4 uplink frames and 1 downlink frame */
static void tick(const bl_status_t *st)
{
    for (int k = 0; k < 4 && up_once(st); ++k) { }
    (void)down_once();
    T_us += 1000u;
}
static void run(uint32_t ms, const bl_status_t *st) { while (ms--) tick(st); }

static void app(const uint8_t *c, uint16_t n) { bwb_on_write(&B, c, n, now_b()); }
static void app_rc(int16_t thr)
{
    const uint8_t c[11] = { PV2_OP_RC, 0, (uint8_t)thr, (uint8_t)((uint16_t)thr >> 8), 0, 0, 0, 0, 0, 0, 0 };
    app(c, sizeof c);
}
/* with the time of the app, whose clock starts elsewhere */
static void app_rc_at(int16_t thr, uint32_t made_ms)
{
    const uint8_t c[11] = { PV2_OP_RC, (uint8_t)((made_ms + 777u) / 10u % 255u + 1u), (uint8_t)thr, (uint8_t)((uint16_t)thr >> 8) };
    app(c, sizeof c);
}
static const uint8_t KILL[6] = { PV2_OP_KILL, 9u, 'K', 'I', 'L', 'L' };

/* ------------------------------------------------------------------ frames */
static int feed(bl_rx_t *r, const uint8_t *d, uint32_t n, bl_frame_t *f)
{
    int got = 0;
    for (uint32_t i = 0; i < n; ++i) got += bl_rx_byte(r, d[i], f);
    return got;
}

static void test_frames(void)
{
    static bl_rx_t r;
    bl_frame_t f;
    uint8_t p[BL_PAYLOAD_MAX], w[BL_WIRE_MAX];
    bl_rx_init(&r);
    int bad = 0, zero = 0;
    for (uint32_t kind = 0; kind < 4u; ++kind)          /* random, all 0, all FF, 0 at the end */
        for (uint16_t len = 0; len <= BL_PAYLOAD_MAX; ++len) {
            for (uint16_t i = 0; i < len; ++i) p[i] = kind == 0u ? (uint8_t)rnd() : (kind == 1u ? 0u : 0xFFu);
            if (kind == 3u && len) p[len - 1u] = 0u;
            const uint16_t n = bl_encode(0x02u, (uint8_t)len, len * 3u, p, len, w, sizeof w);
            for (uint16_t i = 1; i + 1u < n; ++i) zero += (w[i] == 0u);
            if (n != len + 9u || w[0] || w[n - 1u] || feed(&r, w, n, &f) != 1 || f.type != 2u ||
                f.ctr != (uint8_t)len || f.age_ms != len * 3u || f.len != len || memcmp(f.payload, p, len)) bad++;
        }
    CHECK(bad == 0, "round trip of every length: %d wrong", bad);
    CHECK(zero == 0, "%d zeros inside a frame", zero);
    CHECK(r.bad == 0u, "bad %u", (unsigned)r.bad);

    CHECK(bl_encode(1u, 0u, 0u, p, BL_PAYLOAD_MAX + 1u, w, sizeof w) == 0u, "too long a payload is refused");
    CHECK(bl_encode(1u, 0u, 0u, p, 65535u, w, sizeof w) == 0u, "hostile length");
    CHECK(bl_encode(1u, 0u, 0u, p, 20u, w, 28u) == 0u, "output one byte too small");
    CHECK(bl_encode(1u, 0u, 0u, p, 20u, w, 29u) == 29u, "output just large enough");
    CHECK(bl_encode(1u, 0u, 0u, NULL, 4u, w, sizeof w) == 0u, "no payload pointer");
    (void)bl_encode(1u, 0u, 70000u, p, 1u, w, sizeof w);
    (void)feed(&r, w, 10u, &f);
    CHECK(f.age_ms == 0xFFFFu, "a long age saturates, it does not wrap: %u", f.age_ms);
}

/* every single-bit error, every cut, and frames too long: none accepted, and the next frame always arrives */
static void test_damage(void)
{
    static bl_rx_t r;
    bl_frame_t f;
    uint8_t w[BL_WIRE_MAX], k[BL_WIRE_MAX], x[BL_WIRE_MAX];
    const uint8_t rc[11] = { PV2_OP_RC, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9 };
    const uint16_t n = bl_encode(BL_T_APP, 7u, 12u, rc, sizeof rc, w, sizeof w);
    uint8_t kp[8] = { 1, 0 };
    memcpy(&kp[2], KILL, 6u);
    const uint16_t kn = bl_encode(BL_T_KILL, 8u, 0u, kp, sizeof kp, k, sizeof k);
    CHECK(n == 20u && kn == 17u, "wire lengths RC %u KILL %u", n, kn);
    int wrong = 0, lostk = 0;
    for (uint32_t bit = 8u; bit < (n - 1u) * 8u; ++bit) {          /* the content; the limits are tested below */
        bl_rx_init(&r);
        memcpy(x, w, n);
        x[bit / 8u] ^= (uint8_t)(1u << (bit % 8u));
        wrong += feed(&r, x, n, &f);
        lostk += feed(&r, k, kn, &f) != 1 || f.type != BL_T_KILL;
    }
    CHECK(wrong == 0, "%d damaged frames accepted", wrong);
    CHECK(lostk == 0, "KILL after a damaged frame lost %d times", lostk);

    lostk = wrong = 0;
    for (uint16_t cut = 0; cut < n; ++cut) {                       /* cut frame, then the KILL */
        bl_rx_init(&r);
        const int got = feed(&r, w, cut, &f);
        wrong += got;
        /* only the last 00 missing: the content is whole, the 00 before the KILL closes it and both arrive */
        const int whole = (cut == n - 1u);
        lostk += feed(&r, k, kn, &f) != 1 + whole || f.type != BL_T_KILL || r.bad != (cut > 1u && !whole);
    }
    CHECK(wrong == 0 && lostk == 0, "cut frames: accepted %d, KILL lost %d", wrong, lostk);

    bl_rx_init(&r);                                                /* 100 000 bytes without a limit */
    int got = 0;
    for (uint32_t i = 0; i < 100000u; ++i) got += bl_rx_byte(&r, 0x55u, &f);
    got += feed(&r, k, kn, &f);
    CHECK(got == 1 && f.type == BL_T_KILL && r.bad == 1u, "KILL after an endless frame: %d bad %u", got, (unsigned)r.bad);

    bl_rx_init(&r);                                                /* noise: safe, and nothing gets through by luck */
    got = 0;
    for (uint32_t i = 0; i < 300000u; ++i) {
        uint8_t b = (uint8_t)rnd();
        if (chance(3u)) b = 0u;
        got += bl_rx_byte(&r, b, &f);
    }
    CHECK(got <= 2, "%d frames accepted out of noise (%u refused)", got, (unsigned)r.bad);
    CHECK(feed(&r, k, kn, &f) == 1, "KILL after noise");
}

static void test_counter(void)
{
    static bl_rx_t r;
    bl_frame_t f;
    uint8_t w[BL_WIRE_MAX];
    bl_rx_init(&r);
    for (uint32_t i = 250u; i < 520u; ++i) {                       /* over the wrap, 3 frames missing at it */
        if (i == 255u || i == 256u || i == 257u) continue;
        const uint16_t n = bl_encode(1u, (uint8_t)i, 0u, NULL, 0u, w, sizeof w);
        (void)feed(&r, w, n, &f);
    }
    CHECK(r.lost == 3u && r.frames == 267u, "lost %u frames %u", (unsigned)r.lost, (unsigned)r.frames);
}

/* good CRC, wrong content: from a bug or an attacker on the wire */
static void raw_to_h(uint8_t type, uint32_t age, const void *p, uint16_t n)
{
    uint8_t w[BL_WIRE_MAX];
    const uint16_t k = bl_encode(type, 0u, age, p, n, w, sizeof w);
    bfc_rx(&H, w, k, now_h());
}
static void raw_to_b(uint8_t type, const void *p, uint16_t n)
{
    uint8_t w[BL_WIRE_MAX];
    const uint16_t k = bl_encode(type, 0u, 0u, p, n, w, sizeof w);
    bwb_rx(&B, w, k);
}
static void test_hostile(void)
{
    reset_all();
    uint8_t p[BL_PAYLOAD_MAX];
    memset(p, 0x41, sizeof p);
    for (uint32_t t = 0; t < 256u; ++t)
        for (uint32_t n = 0; n <= BL_PAYLOAD_MAX; n += (n < 30u ? 1u : 27u)) {
            raw_to_h((uint8_t)t, 0u, p, (uint16_t)n);
            raw_to_b((uint8_t)t, p, (uint16_t)n);
        }
    CHECK(!bfc_kill_pending(&H), "a KILL frame without the magic does nothing");
    CHECK(s_ncmd == BL_CMD_MAX, "only commands of 1..20 bytes reach the sink: %u", (unsigned)s_ncmd);
    CHECK(H.bad_len > 0u, "counted");
    CHECK(B.head - B.tail <= BWB_RING, "downlink ring within its size");
    CHECK(bfc_credit(&H) == 0u || bfc_credit(&H) <= BFC_WINDOW_MAX, "credit");

    /* app writes of any length */
    reset_all();
    for (uint16_t n = 0; n <= sizeof p; ++n) app(p, n);
    app(NULL, 5u);
    const uint8_t shortkill[5] = { PV2_OP_KILL, 1, 'K', 'I', 'L' };
    app(shortkill, 5u);
    CHECK(!bwb_kill_pending(&B), "a short KILL is a normal command (answered INVALID)");
    CHECK(B.cmd_full == sizeof p + 1u - BWB_CMDQ, "queue full counted: %u", (unsigned)B.cmd_full);
    run(5u, &ST);
    CHECK(s_ncmd == BWB_CMDQ && s_last_len == 8u, "the first %u, whole: last %u B", (unsigned)s_ncmd, s_last_len);
    app(p, sizeof p);
    run(1u, &ST);
    CHECK(s_ncmd == BWB_CMDQ + 1u && s_last_len == BL_CMD_MAX, "a write of %u B is cut to %u", (unsigned)sizeof p, s_last_len);

    uint8_t out[BL_WIRE_MAX];
    app(KILL, 6u);
    CHECK(bwb_next(&B, now_b(), &ST, out, BL_WIRE_MAX - 1u) == 0u && bwb_kill_pending(&B), "small buffer: nothing lost");
    CHECK(bfc_next(&H, now_h(), 244u, out, BL_WIRE_MAX - 1u) == 0u, "small buffer, downlink");
}

/* ------------------------------------------------------------------ priorities */
static uint8_t next_type_op(uint8_t *op)
{
    uint8_t w[BL_WIRE_MAX];
    static bl_rx_t r;
    bl_frame_t f = { 0, 0, 0, NULL, 0 };
    bl_rx_init(&r);
    const uint16_t n = bwb_next(&B, now_b(), &ST, w, sizeof w);
    if (!n || feed(&r, w, n, &f) != 1) return 0u;
    *op = f.type == BL_T_APP ? f.payload[0] : 0u;
    return f.type;
}
static void test_priority(void)
{
    reset_all();
    uint8_t op = 0;
    const uint8_t hb[2] = { PV2_OP_HEARTBEAT, 0 }, arm[4] = { PV2_OP_ARM, 1, 0xA5, 0x5A }, ps[7] = { PV2_OP_PARAM_SET, 3 };
    app(hb, 2u);
    for (int i = 0; i < 20; ++i) app(ps, 7u);                      /* the queue is full */
    app_rc(100); app_rc(200);
    app(KILL, 6u);                                                 /* last to arrive */
    CHECK(next_type_op(&op) == BL_T_KILL, "KILL first, the queue is full");
    CHECK(next_type_op(&op) == BL_T_APP && op == PV2_OP_RC, "then RC (KILL waits for its ACK)");
    for (unsigned i = 0; i < BWB_CMDQ; ++i) CHECK(next_type_op(&op) == BL_T_APP && op == PV2_OP_PARAM_SET, "command %u", i);
    CHECK(next_type_op(&op) == BL_T_APP && op == PV2_OP_HEARTBEAT, "HEARTBEAT, and only one RC was kept");
    CHECK(next_type_op(&op) == BL_T_STATUS, "STATUS last");
    CHECK(next_type_op(&op) == 0u, "nothing more: RC and HEARTBEAT are never repeated");
    T_us += 5000u;
    CHECK(next_type_op(&op) == BL_T_KILL, "KILL again after 5 ms without ACK");
    T_us += 60000000u;
    CHECK(next_type_op(&op) == BL_T_KILL, "KILL still there after a minute");

    /* KILL overtakes the queue: a start command written before it must not come after it */
    const uint8_t start[5] = { PV2_OP_ARM, PV2_OP_TAKEOFF, PV2_OP_LAUNCH, PV2_OP_FLIP, PV2_OP_MOTOR_TEST };
    const uint8_t land[2] = { PV2_OP_LAND, 1u };
    reset_all();
    for (int i = 0; i < 5; ++i) { const uint8_t c[4] = { start[i], 1u, 0u, 0u }; app(c, 4u); }
    app(land, 2u);
    app(KILL, 6u);
    run(20u, &ST);
    CHECK(s_ncmd == 2u && s_op_count[PV2_OP_KILL] == 1u && s_op_count[PV2_OP_LAND] == 1u && B.killed == 5u,
          "after a KILL: %u commands, %u dropped", (unsigned)s_ncmd, (unsigned)B.killed);
    app(arm, 4u);
    run(1u, &ST);
    CHECK(s_op_count[PV2_OP_ARM] == 1u, "an ARM written after the KILL passes");

    /* the newest RC wins */
    reset_all();
    app_rc(-300); app_rc(777);
    run(1u, &ST);
    appl_rc_t rc; uint32_t t;
    CHECK(appl_rc_read(&rc, &t) && rc.thr == 777 && s_op_count[PV2_OP_RC] == 1u, "RC replaced: thr %d, %u frames", rc.thr, (unsigned)s_op_count[PV2_OP_RC]);
}

/* ------------------------------------------------------------------ KILL */
/* ms from the app write to the latch */
static uint32_t kill_time(uint32_t limit)
{
    const uint32_t t0 = T_us;
    app(KILL, 6u);
    while (!bfc_kill_pending(&H) && T_us - t0 < limit * 1000u) tick(&ST);
    return (T_us - t0) / 1000u;
}
/* KILL_ACK lost: the repetitions of a KILL already taken must not stop a drone armed again */
static void test_kill_repeated(void)
{
    const uint8_t arm[4] = { PV2_OP_ARM, 7u, 0xA5u, 0x5Au };
    reset_all();
    s_hold_down = 1;
    (void)kill_time(100u);
    run(20u, &ST);
    CHECK(bfc_kill_take(&H) == 1u, "taken");
    const uint32_t n = H.kills, cmds = s_op_count[PV2_OP_KILL];
    app(arm, 4u);
    run(300u, &ST);
    CHECK(H.kills > n + 50u && s_op_count[PV2_OP_ARM] == 1u, "repeated, with an ARM on the way");
    CHECK(!bfc_kill_pending(&H) && s_op_count[PV2_OP_KILL] == cmds, "a repetition is not a new KILL");
    s_hold_down = 0;
    run(8u, &ST);
    CHECK(!bwb_kill_pending(&B), "acknowledged all the same");
    CHECK(kill_time(100u) <= 1u && bfc_kill_pending(&H), "a new KILL latches at once");
    (void)bfc_kill_take(&H);

    /* bridge restarted: its first KILL has a generation already seen */
    reset_all();
    (void)kill_time(100u);
    run(3u, &ST);
    (void)bfc_kill_take(&H);
    bwb_init(&B);
    run(BFC_KILL_SAME_MS, &ST);
    CHECK(kill_time(100u) <= 1u && H.ack_gen == 1u, "same generation from a new bridge: a new KILL");
}
static void test_kill(void)
{
    reset_all();
    run(200u, &ST);
    CHECK(!bfc_kill_pending(&H), "no latch before");
    CHECK(kill_time(100u) <= 1u, "clean link");
    run(3u, &ST);
    CHECK(!bwb_kill_pending(&B), "acknowledged");
    const uint32_t n = H.kills;
    run(500u, &ST);
    CHECK(H.kills == n && n == 1u, "not repeated after the ACK: %u", (unsigned)H.kills);
    CHECK(bfc_kill_take(&H) == 1u && !bfc_kill_pending(&H) && bfc_kill_take(&H) == 0u, "latch taken once");
    CHECK(s_op_count[PV2_OP_KILL] == 1u, "the command reached the AppTask queue for ACK and EVENT");

    /* a full command queue on both sides, RC running, telemetry at the limit of the window (no credits left:
     * the BLE side takes nothing) */
    reset_all();
    s_src_avail = 100000u;
    const uint8_t ps[7] = { PV2_OP_PARAM_SET, 3 };
    run(300u, &ST);
    CHECK(bfc_credit(&H) == 0u, "no credit: %u", bfc_credit(&H));
    for (int i = 0; i < 40; ++i) app(ps, 7u);
    app_rc(0);
    CHECK(kill_time(100u) <= 1u, "KILL with full queue and no credits");
    run(3u, &ST);
    CHECK(!bwb_kill_pending(&B), "KILL_ACK does not need a credit");

    /* the ACK direction is blocked: repeated until it opens */
    reset_all();
    s_hold_down = 1;
    CHECK(kill_time(100u) <= 1u, "downlink blocked");
    run(2000u, &ST);
    CHECK(bwb_kill_pending(&B) && H.kills >= 390u && H.kills <= 402u, "repeated every 5 ms: %u in 2 s", (unsigned)H.kills);
    s_hold_down = 0;
    run(3u, &ST);
    CHECK(!bwb_kill_pending(&B), "acknowledged once it opens");

    /* old when it leaves (UART blocked for 3 s): still delivered */
    reset_all();
    app(KILL, 6u);
    T_us += 3000000u;
    run(1u, &ST);
    CHECK(bfc_kill_pending(&H), "never dropped for age");

    /* heavy damage: 30 % lost, 20 % corrupted, 10 % cut, both ways; every KILL arrives */
    reset_all();
    s_loss_up = s_loss_dn = 30u; s_corrupt = 20u; s_cut = 10u;
    uint32_t worst = 0, sum = 0;
    int unacked = 0;
    for (int i = 0; i < 500; ++i) {
        const uint32_t d = kill_time(1000u);
        if (d > worst) worst = d;
        sum += d;
        run(200u, &ST);
        unacked += bwb_kill_pending(&B);
        (void)bfc_kill_take(&H);
        for (int k = 0; k < 7; ++k) tick(&ST);
        (void)bfc_kill_take(&H);
    }
    printf("  KILL, 500 times with about half of the frames destroyed: mean %.1f ms, worst %u ms\n", sum / 500.0, (unsigned)worst);
    CHECK(worst <= 100u, "worst %u ms", (unsigned)worst);
    CHECK(unacked == 0, "%d without ACK after 200 ms", unacked);

    /* bridge restarted: an old ACK must not cancel a new KILL (the generations start again) */
    reset_all();
    for (int i = 0; i < 3; ++i) { app(KILL, 6u); run(3u, &ST); }
    bwb_init(&B);
    (void)bfc_kill_take(&H);
    const uint8_t stale_ack[2] = { 1u, 0u };
    raw_to_b(BL_T_KILL_ACK, stale_ack, 2u);
    app(KILL, 6u);
    CHECK(bwb_kill_pending(&B), "pending in spite of the old ACK");
    run(2u, &ST);
    CHECK(bfc_kill_pending(&H), "delivered");
    test_kill_repeated();
}

/* ------------------------------------------------------------------ age, two clocks, F1 */
static uint32_t silence(void) { return appl_silence_ms(now_h(), 0u); }

static void test_age(void)
{
    /* clocks: the bridge 100 ppm fast or slow and 40 days ahead, over the wrap of its counter; 100 s of RC */
    for (int32_t ppm = -100; ppm <= 100; ppm += 200) {
        reset_all();
        s_ppm = ppm;
        s_off_b = 0xFFFFFFFFu - 50000u;
        uint32_t worst = 0;
        for (uint32_t ms = 0; ms < 100000u; ++ms) {
            if (ms % 40u == 0u) app_rc((int16_t)(ms % 1000u));
            tick(&ST);
            if (silence() > worst) worst = silence();
        }
        CHECK(s_op_count[PV2_OP_RC] == 2500u && B.stale == 0u && H.stale == 0u, "%d ppm: %u RC, stale %u/%u", (int)ppm,
              (unsigned)s_op_count[PV2_OP_RC], (unsigned)B.stale, (unsigned)H.stale);
        CHECK(worst <= 42u, "%d ppm: silence at most %u ms", (int)ppm, (unsigned)worst);
    }

    /* the age is subtracted: an RC that waited 60 ms in the bridge */
    reset_all();
    app_rc(5);
    T_us += 60000u;
    run(1u, &ST);
    CHECK(silence() == 61u, "F1 counts the wait in the bridge: %u", (unsigned)silence());

    /* limits, exactly */
    reset_all();
    app_rc(5); T_us += 100000u; run(1u, &ST);
    CHECK(s_ncmd == 1u, "RC at 100 ms accepted");
    app_rc(5); T_us += 101000u; run(1u, &ST);
    CHECK(s_ncmd == 1u && B.stale == 1u, "RC at 101 ms dropped in the bridge");
    const uint8_t rc[11] = { PV2_OP_RC };
    raw_to_h(BL_T_APP, 101u, rc, sizeof rc);
    CHECK(s_ncmd == 1u && H.stale == 1u, "and in the flight MCU, whatever the bridge does");
    const uint8_t start[5] = { PV2_OP_ARM, PV2_OP_TAKEOFF, PV2_OP_LAUNCH, PV2_OP_FLIP, PV2_OP_MOTOR_TEST };
    for (int i = 0; i < 5; ++i) {
        const uint8_t c[4] = { start[i], 1u, 0u, 0u };
        reset_all();
        app(c, 4u); T_us += 500000u; run(1u, &ST);
        CHECK(s_ncmd == 1u, "op %02X at 500 ms accepted", start[i]);
        app(c, 4u); T_us += 501000u; run(1u, &ST);
        CHECK(s_ncmd == 1u, "op %02X at 501 ms expired", start[i]);
        raw_to_h(BL_T_APP, 501u, c, 4u);
        CHECK(s_ncmd == 1u, "op %02X expired in the flight MCU", start[i]);
    }
    const uint8_t land[2] = { PV2_OP_LAND, 1u };
    reset_all();
    app(land, 2u); T_us += 2000000u; run(1u, &ST);
    CHECK(s_ncmd == 1u && s_last_op == PV2_OP_LAND, "LAND is executed however late");
    CHECK(silence() == 2001u, "but the phone was heard 2 s ago, not now: %u", (unsigned)silence());

    /* a late command after a fresh RC must not make the silence jump back */
    reset_all();
    app_rc(5); run(1u, &ST);
    raw_to_h(BL_T_APP, 1500u, land, 2u);
    CHECK(silence() <= 2u, "silence %u after a late LAND", (unsigned)silence());
}

/* the bridge alive, the phone gone: STATUS and telemetry must not hide it */
/* the writer interrupts the sender after it has read 'now': the arrival is a little newer, the command is fresh */
static void test_arrival_after_now(void)
{
    static bwb_t w;
    uint8_t out[BL_WIRE_MAX];
    const uint8_t rc[11] = { PV2_OP_RC, 0 }, hb[2] = { PV2_OP_HEARTBEAT, 0 };
    bwb_init(&w);
    bwb_on_write(&w, rc, sizeof rc, 1001u);
    CHECK(bwb_next(&w, 1000u, NULL, out, sizeof out) != 0u && w.stale == 0u, "RC arrived 1 ms after 'now' is sent");
    bwb_on_write(&w, hb, sizeof hb, 0u);
    CHECK(bwb_next(&w, 0xFFFFFFFFu, NULL, out, sizeof out) != 0u && w.stale == 0u, "the same over the wrap of the clock");
    bwb_on_write(&w, rc, sizeof rc, 1000u + BWB_AHEAD_MAX_MS + 1u);
    CHECK(bwb_next(&w, 1000u, NULL, out, sizeof out) == 0u && w.stale == 1u, "far in the future: another clock, dropped");
}

static void test_f1(void)
{
    reset_all();
    s_src_avail = 1000000u;
    for (uint32_t ms = 0; ms < 1000u; ++ms) { if (ms % 40u == 0u) app_rc(0); tick(&ST); }
    const uint32_t t0 = now_h();
    run(3000u, &ST);
    CHECK(silence() >= now_h() - t0 && silence() <= now_h() - t0 + 41u, "silence %u after 3 s", (unsigned)silence());
    CHECK(H.status_seq >= 39u, "STATUS went on: %u", (unsigned)H.status_seq);
}

/* Test 10 of HANDOVER_INDOOR: frames held for 1 s, then released.
 *  a) held after their time was taken (thread, queue, UART): all dropped, F1 not restarted;
 *  b) held BEFORE the bridge can take their time (phone, radio core): they look fresh to the link, the time that the
 *     app writes in them shows it (app_time.c). */
static void test_hold(void)
{
    reset_all();
    for (uint32_t ms = 0; ms < 400u; ++ms) { if (ms % 40u == 0u) app_rc(100); tick(&ST); }
    appl_rc_t rc; uint32_t t;
    CHECK(appl_rc_read(&rc, &t) && rc.thr == 100, "flying");
    const uint32_t n0 = s_op_count[PV2_OP_RC];
    const uint32_t stamp = now_b();                                /* taken by the interrupt */
    T_us += 1000000u;
    const uint8_t old[11] = { PV2_OP_RC, 0, 0x20, 0x03 };          /* thr 800 */
    const uint8_t hb[2] = { PV2_OP_HEARTBEAT, 0 };
    for (int i = 0; i < 25; ++i) { bwb_on_write(&B, old, 11u, stamp + (uint32_t)i); up_once(&ST); }
    bwb_on_write(&B, hb, 2u, stamp);
    run(5u, &ST);
    CHECK(s_op_count[PV2_OP_RC] == n0 && s_op_count[PV2_OP_HEARTBEAT] == 0u, "held frames dropped");
    CHECK(silence() > 1000u, "F1 not restarted: %u", (unsigned)silence());
    app_rc(50); run(1u, &ST);
    CHECK(appl_rc_read(&rc, &t) && rc.thr == 50 && silence() <= 1u, "a new frame is accepted at once");

    reset_all();                                                   /* b) */
    for (uint32_t ms = 0; ms < 400u; ++ms) { if (ms % 40u == 0u) app_rc_at(100, now_b()); tick(&ST); }
    const uint32_t made = now_b();
    T_us += 1000000u;
    app_rc_at(800, made);
    run(5u, &ST);
    CHECK(s_op_count[PV2_OP_RC] == 11u && appl_old() == 1u, "the link lets it pass, the flight MCU drops it");
    CHECK(appl_rc_read(&rc, &t) && rc.thr == 100 && silence() > 1000u, "thr %d, silence %u", rc.thr, (unsigned)silence());
    app_rc_at(50, now_b()); run(1u, &ST);
    CHECK(appl_rc_read(&rc, &t) && rc.thr == 50 && silence() <= 12u, "a new frame is accepted at once: %u", (unsigned)silence());
}

/* ------------------------------------------------------------------ downlink */
/* the BLE side takes up to 244 B every 'every' ms; the stream is checked. Returns the bytes received */
static uint32_t s_gaps;
static uint32_t downlink(uint32_t ms, uint32_t every)
{
    static uint8_t d[BL_CHUNK_MAX];
    uint32_t total = 0, last = 0xFFFFu;
    s_gaps = 0u;
    for (uint32_t k = 0; k < ms; ++k) {
        tick(&ST);
        if (k % every) continue;
        const uint16_t n = bwb_data_peek(&B, d, sizeof d);
        for (uint16_t i = 0; i < n; ++i) {
            if (last != 0xFFFFu && d[i] != (last + 1u) % 251u) s_gaps++;
            last = d[i];
        }
        bwb_data_consume(&B, n);
        total += n;
    }
    return total;
}
static void test_downlink(void)
{
    reset_all();
    s_src_avail = 0xFFFFFFFu;
    CHECK(bfc_next(&H, now_h(), 244u, (uint8_t[BL_WIRE_MAX]){ 0 }, BL_WIRE_MAX) == 0u, "no DATA before the first window");
    uint32_t n = downlink(10000u, 30u);
    printf("  downlink, 244 B every 30 ms on the radio: %.1f kB/s, at most %u B waiting in the bridge\n", n / 10000.0, BWB_RING);
    CHECK(n > 7900u * 10u && s_gaps == 0u && B.data_drop == 0u, "%u B, gaps %u, drops %u", (unsigned)n, (unsigned)s_gaps, (unsigned)B.data_drop);
    CHECK(s_src - n <= BWB_RING, "the rest waits in the flight MCU: %u B ahead", (unsigned)(s_src - n));

    /* radio stopped: bounded; discard opens the window again */
    run(2000u, &ST);
    CHECK(B.head - B.tail <= BWB_RING && bfc_credit(&H) == 0u && B.data_drop == 0u, "stopped");
    bwb_data_discard(&B);
    run(2u, &ST);
    CHECK(bfc_credit(&H) > 0u, "credit after discard");

    /* lost frames in both directions cost data, never the flow */
    s_loss_up = s_loss_dn = 25u; s_corrupt = 10u;
    const uint32_t a = downlink(20000u, 30u);
    CHECK(a > 20000u && B.data_drop == 0u, "with losses: %u B in 20 s", (unsigned)a);
    s_loss_dn = 100u;                                              /* every DATA lost until the window is used up */
    run(3000u, &ST);
    s_loss_up = s_loss_dn = s_corrupt = 0u;
    run(200u, &ST);
    n = downlink(3000u, 30u);
    CHECK(n > 20000u, "recovers from a window lost whole: %u B", (unsigned)n);

    /* bridge restarted: its offsets start from 0 */
    bwb_init(&B);
    run(300u, &ST);
    n = downlink(3000u, 30u);
    CHECK(n > 20000u && B.data_drop == 0u, "after a restart of the bridge: %u B", (unsigned)n);

    bl_status_t s;
    CHECK(bfc_status(&H, &s) && s.mtu == 247u && s.rssi == -60 && s.fw[2] == 3u && s.ble_state == 3u, "STATUS content");
}

/* ------------------------------------------------------------------ supervision */
static void test_supervision(void)
{
    bsup_t s;
    for (uint32_t base = 0u; ; base = 0xFFFFFFFFu - 6000u) {       /* also over the wrap of the ms counter */
        uint32_t seq = 0u, edges[8], ne = 0u, low = 0u;
        uint8_t was = 1u;
        bsup_init(&s, base);
        CHECK(!bsup_healthy(&s, base), "not healthy in reset");
        /* STATUS from 1000 to 2000 ms, then silence */
        for (uint32_t t = 0; t < 12000u; ++t) {
            if (t >= 1000u && t <= 2000u && t % 100u == 0u) seq++;
            const uint8_t r = bsup_step(&s, seq, base + t);
            low += r;
            if (r && !was && ne < 8u) edges[ne++] = t;
            was = r;
            if (t == 1500u) CHECK(bsup_healthy(&s, base + t), "healthy with STATUS");
            if (t == 2499u) CHECK(bsup_healthy(&s, base + t), "0.5 s of tolerance");
            if (t == 2502u) CHECK(!bsup_healthy(&s, base + t), "lost after 0.5 s");
        }
        CHECK(ne == 3u && edges[0] == 3000u && edges[1] == 6000u && edges[2] == 9000u,
              "resets at 3, 6, 9 s: %u (%u %u %u)", (unsigned)ne, (unsigned)edges[0], (unsigned)edges[1], (unsigned)edges[2]);
        CHECK(low == 4u * BSUP_PULSE_MS, "pulses of 10 ms, start included: %u", (unsigned)low);
        CHECK(s.resets == 3u, "count %u", s.resets);
        if (base) break;
    }
    /* lost long after the last reset: at once after 0.5 s; a STATUS received during the pulse does not count */
    uint32_t seq = 0u, t = 0u, first = 0u;
    bsup_init(&s, 0u);
    for (; t < 10000u; ++t) { if (t % 100u == 0u) seq++; (void)bsup_step(&s, seq, t); }
    CHECK(s.resets == 0u, "never with a healthy bridge");
    for (; t < 11000u && !first; ++t) if (bsup_step(&s, seq, t)) first = t;
    CHECK(first >= 10400u && first <= 10402u, "reset 0.5 s after the last STATUS (9900): %u", (unsigned)first);
    seq++;
    for (; t < 10500u; ++t) (void)bsup_step(&s, seq, t);
    CHECK(!bsup_healthy(&s, t), "a STATUS from before the reset");

    /* bridge: a blocked BLE thread or radio core stops STATUS, and the flight MCU sees it (test 9) */
    for (int who = 0; who < 2; ++who) {
        reset_all();
        bsup_init(&s, now_h());
        uint32_t t_block = 0u, t_reset = 0u;
        for (uint32_t ms = 0; ms < 8000u && !t_reset; ++ms) {
            const int blocked = ms >= 5000u;
            if (ms == 5000u) t_block = now_h();
            if (ms % 50u == 0u) {
                if (!(blocked && who == 0)) blive_ble(&L, now_b());
                if (!(blocked && who == 1)) blive_cpu2(&L, now_b());
            }
            tick(blive_ok(&L, now_b()) ? &ST : NULL);
            if (bsup_step(&s, H.status_seq, now_h()) && ms > 100u) t_reset = now_h();
        }
        CHECK(t_reset - t_block > 500u && t_reset - t_block <= 860u, "%s blocked: reset after %u ms",
              who ? "radio core" : "BLE thread", (unsigned)(t_reset - t_block));
    }
    blive_init(&L);
    blive_ble(&L, 10u);
    CHECK(!blive_ok(&L, 10u), "not healthy before the radio core has answered");
}

/* ------------------------------------------------------------------ FW_DATA */
static void test_bulk(void)
{
    uint8_t p[BL_CHUNK_MAX + 1u];
    const uint8_t arm[4] = { PV2_OP_ARM, 1u, PV2_ARM_MAGIC0, PV2_ARM_MAGIC1 };
    memset(p, 0x11, sizeof p);
    p[0] = PV2_OP_FW_DATA;
    reset_all();
    for (uint32_t i = 0; i < BWB_BULKQ + 2u; ++i) app(p, BL_CHUNK_MAX);
    CHECK(B.bulk_full == 2u && B.cmd_full == 0u, "queue full: dropped and counted %u", (unsigned)B.bulk_full);
    app(p, BL_CHUNK_MAX + 1u);
    CHECK(B.bulk_full == 3u, "longer than a frame: dropped, not cut");
    app(arm, 4u);
    app(KILL, 6u);
    (void)up_once(&ST);
    CHECK(s_op_count[PV2_OP_KILL] == 1u && s_op_count[PV2_OP_FW_DATA] == 0u, "a KILL goes before all of them");
    app_rc(100); app(arm, 4u);
    while (s_op_count[PV2_OP_ARM] == 0u && up_once(&ST)) { }
    CHECK(s_op_count[PV2_OP_RC] == 1u && s_op_count[PV2_OP_ARM] == 1u && s_op_count[PV2_OP_FW_DATA] == 0u, "RC and commands too");
    run(5u, &ST);
    CHECK(s_op_count[PV2_OP_FW_DATA] == BWB_BULKQ && s_last_len == BL_CHUNK_MAX, "then all, whole: %u, %u B", (unsigned)s_op_count[PV2_OP_FW_DATA], s_last_len);
    /* the long frame carries nothing else: no command around the queue of the bridge */
    uint8_t f[BL_WIRE_MAX];
    const uint32_t bad = H.bad_len;
    const uint16_t n = bl_encode(BL_T_BULK, 0u, 0u, KILL, 6u, f, sizeof f);
    bfc_rx(&H, f, n, now_h());
    CHECK(H.bad_len == bad + 1u && s_op_count[PV2_OP_KILL] == 1u, "another command in a long frame: refused");
}

int main(void)
{
    s_rng = 2463534242u;
    test_frames();
    test_damage();
    test_counter();
    test_hostile();
    test_priority();
    test_kill();
    test_age();
    test_arrival_after_now();
    test_f1();
    test_hold();
    test_downlink();
    test_supervision();
    test_bulk();
    printf("bridge link: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
