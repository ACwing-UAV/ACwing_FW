/**
 * @file  sitl_main.c
 * @brief The simulator as a program: real time, commands from the keyboard or from a file, telemetry on a virtual serial port.
 *
 *   ./sitl [--port /tmp/acwing-sim] [--speed 1] [--script file] [--pilot 3]
 *
 * The port carries the frames of the USB link, so that the PC tools and the ROS 2 bridge read it as a drone. One difference: the
 * firmware does not know of it, or it would refuse to arm (ADR 0009). The orders of a program go in through sitl_gateway.c.
 * A script has one command per line with its time in seconds before it: "5.0 takeoff 1.5". It ends with "quit".
 */
#define _GNU_SOURCE
#include "sitl.h"
#include <errno.h>
#include <fcntl.h>
#include <pty.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

static const char *s_port = "/tmp/acwing-sim";
static double      s_speed = 1.0;
static FILE       *s_script;
static int         s_master = -1;

static void stop(int code) { if (s_master >= 0) (void)unlink(s_port); exit(code); }

/* ------------------------------------------------------------ serial port */
static void open_port(void)
{
    int slave;
    char name[128], old[128];
    struct termios t;
    if (openpty(&s_master, &slave, name, NULL, NULL) != 0) { perror("virtual port"); exit(1); }
    (void)tcgetattr(slave, &t);
    cfmakeraw(&t);
    (void)tcsetattr(slave, TCSANOW, &t);             /* slave stays open: the port survives the programs that read it */
    (void)fcntl(s_master, F_SETFL, O_NONBLOCK);
    if (readlink(s_port, old, sizeof old) >= 0) (void)unlink(s_port);          /* a link of an earlier run, nothing else */
    if (symlink(name, s_port) != 0) { fprintf(stderr, "%s: %s\n", s_port, strerror(errno)); exit(1); }
}

/* whole frames only: with nobody reading, the port fills and the next ones are lost, as on a real one */
static uint8_t s_part[512];
static size_t  s_part_n;
void sitl_frame(const uint8_t *f, size_t n)
{
    if (s_part_n) {
        const ssize_t w = write(s_master, s_part, s_part_n);
        if (w <= 0) return;
        s_part_n -= (size_t)w;
        memmove(s_part, s_part + w, s_part_n);
        if (s_part_n) return;
    }
    const ssize_t w = write(s_master, f, n);
    if (w <= 0 || (size_t)w == n || n - (size_t)w > sizeof s_part) return;
    s_part_n = n - (size_t)w;
    memcpy(s_part, f + w, s_part_n);
}
static void read_port(void)
{
    uint8_t b[256];
    for (ssize_t n; (n = read(s_master, b, sizeof b)) > 0; ) gateway_bytes(b, (size_t)n);
}

/* ------------------------------------------------------------ commands */
static void command(char *line)
{
    line[strcspn(line, "\r\n")] = 0;
    if (!strcmp(line, "quit")) stop(0);
    if (!strcmp(line, "help")) { fputs(phone_help(), stdout); return; }
    if (phone_command(line) != 0) printf("? %s\n%s", line, phone_help());
    fflush(stdout);
}
static void keyboard(void)
{
    static char line[128];
    static size_t n;
    char c;
    while (read(STDIN_FILENO, &c, 1) == 1) {
        if (c != '\n') { if (n < sizeof line - 1u) line[n++] = c; continue; }
        line[n] = 0; n = 0;
        command(line);
    }
}
static void script(uint32_t ms)
{
    static char line[128];
    static double at = -1.0;
    for (;;) {
        if (at < 0.0) {
            if (!fgets(line, sizeof line, s_script)) { fclose(s_script); s_script = NULL; return; }
            if (line[0] == '#' || line[0] == '\n') continue;
            at = atof(line);
        }
        if (ms * 1e-3 < at) return;
        at = -1.0;
        char *c = strchr(line, ' ');
        if (c) { printf("%8.2f  > %s", ms * 1e-3, c + 1); command(c + 1); }
    }
}

/* ------------------------------------------------------------ real time */
static double wall(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}
static void pace(uint32_t ms)
{
    static double t0 = -1.0;
    if (s_speed <= 0.0) return;
    if (t0 < 0.0) t0 = wall() - ms * 1e-3 / s_speed;
    const double ahead = t0 + ms * 1e-3 / s_speed - wall();
    if (ahead > 0.002) { const struct timespec t = { 0, (long)(fmin(ahead, 0.5) * 1e9) }; nanosleep(&t, NULL); }
    if (ahead < -0.5) t0 = -1.0;                      /* the PC was busy: no race to catch up */
}

void sitl_every_ms(uint32_t ms)
{
    if (ms == 1u) g_phone.verbose = 1u;
    if (s_script) script(ms);
    if (ms % 20u == 0u) { keyboard(); read_port(); }
    pilot_step(ms);
    if (ms % 1000u == 0u && !g_world.ground)
        printf("%8.2f  north %+.2f west %+.2f up %.2f m, tilt %.1f deg, %.2f V per cell\n", ms * 1e-3, (double)g_world.p.p[0],
               (double)g_world.p.p[1], (double)g_world.p.p[2], (double)sw_tilt_deg(), (double)g_world.vcell);
    fflush(stdout);
    pace(ms);
}

static int usage(void)
{
    fputs("sitl [--port link] [--speed factor, 0 = as fast as it can] [--script file]\n"
          "     [--pilot metres: arms, takes off and lets a program fly so far, again and again]\n", stderr);
    return 2;
}
int main(int argc, char **argv)
{
    for (int i = 1; i < argc; i += 2) {
        if (i + 1 >= argc) return usage();
        if (!strcmp(argv[i], "--port")) s_port = argv[i + 1];
        else if (!strcmp(argv[i], "--speed")) s_speed = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--script")) { if (!(s_script = fopen(argv[i + 1], "r"))) { perror(argv[i + 1]); return 1; } }
        else if (!strcmp(argv[i], "--pilot") && atoi(argv[i + 1]) > 0) pilot_start((unsigned)atoi(argv[i + 1]));
        else return usage();
    }
    open_port();
    (void)fcntl(STDIN_FILENO, F_SETFL, fcntl(STDIN_FILENO, F_GETFL) | O_NONBLOCK);
    printf("simulated Mech B1 on %s. Ready to arm after about 4 s.\n%s", s_port, phone_help());
    sitl_run();
}
