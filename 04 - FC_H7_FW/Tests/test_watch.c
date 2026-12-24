/** Host test of app/watch.c: the watchdog is fed only when every task has reported in time. */
#include "watch.h"
#include <stdio.h>

static int s_fail, s_pass;
#define CHECK(c, ...) do { if (c) s_pass++; else { s_fail++; printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void run_from(uint32_t t0)
{
    watch_t w;
    watch_init(&w);
    CHECK(!watch_ok(&w, t0), "no task registered: never fed");
    const int a = watch_add(&w, 100u, t0), b = watch_add(&w, 500u, t0);
    CHECK(a == 0 && b == 1, "identifiers");
    CHECK(watch_ok(&w, t0 + 100u), "at the limit");
    CHECK(!watch_ok(&w, t0 + 101u), "one late");
    watch_report(&w, a, t0 + 101u);
    CHECK(watch_ok(&w, t0 + 101u), "back in time");
    CHECK(watch_ok(&w, t0 + 99u), "reported after the time was read");
    for (uint32_t t = t0 + 101u; t != t0 + 2000u; ++t) watch_report(&w, a, t);
    CHECK(!watch_ok(&w, t0 + 2000u), "one task alive does not hide the other");
    watch_report(&w, b, t0 + 2000u);
    CHECK(watch_ok(&w, t0 + 2000u), "both");
    watch_report(&w, -1, 0u);
    watch_report(&w, 7, 0u);
    CHECK(watch_ok(&w, t0 + 2000u), "unknown identifiers ignored");
}

int main(void)
{
    run_from(0u);
    run_from(0xFFFFFFFFu - 1000u);                       /* over the wrap of the ms counter */
    watch_t w;
    watch_init(&w);
    for (unsigned i = 0; i < WATCH_MAX; ++i) CHECK(watch_add(&w, 1u, 0u) == (int)i, "add %u", i);
    CHECK(watch_add(&w, 1u, 0u) == -1, "full");
    printf("watch: %d passed, %d failed\n", s_pass, s_fail);
    return s_fail ? 1 : 0;
}
