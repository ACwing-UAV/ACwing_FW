/** @file test_alarm.c  Red LED and buzzer: patterns, priority, no alarm in a normal start. */
#include "alarm.h"
#include "proto_v2.h"
#include <stdio.h>
#include <string.h>

static unsigned s_ok, s_bad;
#define CHECK(c, ...) do { if (c) s_ok++; else { s_bad++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static alarm_t A;

/* 2 s of a pattern as bits, from its first slot */
static void show(const alarm_in_t *in, unsigned *red, unsigned *buz)
{
    *red = *buz = 0u;
    for (unsigned i = 0; i < ALARM_SLOTS; ++i) {
        const alarm_out_t o = alarm_step(&A, in);
        *red |= (unsigned)o.red << i; *buz |= (unsigned)o.buzzer << i;
    }
}
static void expect(alarm_in_t in, alarm_id_t id, unsigned red, unsigned buz, const char *what)
{
    unsigned r, b;
    memset(&A, 0, sizeof A);
    A.id = ALARM_NONE;
    show(&in, &r, &b);
    CHECK(A.id == id && r == red && b == buz, "%s: alarm %d, red %04X, buzzer %04X", what, (int)A.id, r, b);
    show(&in, &r, &b);
    CHECK(r == red && b == buz, "%s: it repeats", what);
}

int main(void)
{
    expect((alarm_in_t){ .est_running = 1 }, ALARM_NONE, 0, 0, "all good");
    expect((alarm_in_t){ .est_running = 1, .batt_level = PV2_BATT_LOW }, ALARM_BATT_LOW, 0x0F0F, 0x0005, "battery low");
    expect((alarm_in_t){ .est_running = 1, .batt_level = PV2_BATT_CRITICAL }, ALARM_BATT_EMPTY, 0x5555, 0x5555, "critical");
    expect((alarm_in_t){ .est_running = 1, .batt_level = PV2_BATT_EMERGENCY, .motor_lost = 1, .board_bad = 1, .fault_restart = 1 },
           ALARM_BATT_EMPTY, 0x5555, 0x5555, "the battery before all");
    expect((alarm_in_t){ .est_running = 1, .motor_lost = 1, .batt_level = PV2_BATT_LOW }, ALARM_MOTOR, 0x5555, 0x000F, "motor lost");
    expect((alarm_in_t){ .est_running = 1, .board_bad = 1 }, ALARM_BROKEN, 0xFFFF, 0, "self-test: silent");
    expect((alarm_in_t){ .est_running = 1, .fault_restart = 1 }, ALARM_RESTARTED, 0x0005, 0, "restarted by a fault: silent");

    /* a start: no estimate for some seconds is normal, for 15 s it is not; a calibration starts the count again */
    const alarm_in_t none = { 0 }, run = { .est_running = 1 };
    memset(&A, 0, sizeof A);
    unsigned n = 0;
    while (alarm_step(&A, &none).red == 0u && n < 1000u) n++;
    CHECK((n + 1u) * ALARM_SLOT_MS == ALARM_NO_EST_MS, "red after %u ms", (n + 1u) * ALARM_SLOT_MS);
    CHECK(alarm_step(&A, &run).red == 0u && A.id == ALARM_NONE, "the estimate is there: off");
    CHECK(alarm_step(&A, &none).red == 0u, "and the count starts again");

    /* a new alarm starts from its first slot, whatever ran before */
    const alarm_in_t low = { .est_running = 1, .batt_level = PV2_BATT_LOW }, empty = { .est_running = 1, .batt_level = PV2_BATT_CRITICAL };
    for (unsigned i = 0; i < 5u; ++i) (void)alarm_step(&A, &low);
    const alarm_out_t o = alarm_step(&A, &empty);
    CHECK(o.red && o.buzzer, "critical: at once");
    printf("alarm: %u checks, %u failed\n", s_ok + s_bad, s_bad);
    return s_bad ? 1 : 0;
}
