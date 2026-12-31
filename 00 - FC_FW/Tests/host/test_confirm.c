/**
 * When the application confirms a new image (app/boot_confirm.c): 60 s healthy, disarmed, retry after a failed write.
 * The bootloader itself is tested in 04 - FC_H7_FW/Tests/test_boot.c, on the flash map of the board.
 */
#include "boot_confirm.h"
#include <stdio.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

int main(void)
{
    bc_t b; bc_init(&b);
    bc_in_t ok = { 1, 1, 0 }, sick = { 1, 0, 0 }, armed = { 1, 1, 1 };
    uint32_t t = 1000;
    CHECK(!bc_step(&b, &ok, t), "not at once");
    CHECK(!bc_step(&b, &ok, t + BC_HEALTHY_MS - 1), "not before 60 s");
    CHECK(!bc_step(&b, &sick, t + 30000), "estimate lost: the minute starts again");
    CHECK(!bc_step(&b, &ok, t + 31000) && !bc_step(&b, &ok, t + 31000 + BC_HEALTHY_MS - 1), "restart counted from the recovery");
    CHECK(!bc_step(&b, &armed, t + 31000 + BC_HEALTHY_MS), "armed: deferred (no flash write in flight)");
    uint32_t now = t + 31000 + BC_HEALTHY_MS + 10;
    CHECK(bc_step(&b, &ok, now), "healthy 60 s, disarmed: confirm");
    bc_result(&b, -1, now);
    CHECK(!bc_step(&b, &ok, now + BC_RETRY_MS - 1) && bc_step(&b, &ok, now + BC_RETRY_MS), "failed write: retried after 5 s");
    bc_result(&b, 0, now + BC_RETRY_MS);
    CHECK(!bc_step(&b, &ok, now + 100000), "done once per boot");
    /* the clock wraps during the minute */
    bc_init(&b);
    CHECK(!bc_step(&b, &ok, 0xFFFFF000u) && bc_step(&b, &ok, 0xFFFFF000u + BC_HEALTHY_MS), "uint32 wrap of the ms clock");
    printf("confirmation: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
