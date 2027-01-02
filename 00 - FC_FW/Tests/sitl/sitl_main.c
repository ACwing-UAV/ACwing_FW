/**
 * @file  sitl_main.c
 * @brief The simulator as a program: real time, commands from the keyboard or from a file, telemetry on a TCP port of this PC.
 *
 *   ./sitl [--port 5770] [--speed 1] [--script file] [--pilot 3]
 *
 * The port carries the frames of the USB link: the PC tools and the ROS 2 bridge read "tcp:127.0.0.1:5770" as a drone. One difference: the
 * firmware does not know of it, or it would refuse to arm (ADR 0009). The orders of a program go in through sitl_gateway.c.
 * A script has one command per line with its time in seconds before it: "5.0 takeoff 1.5". It ends with "quit".
 */
#include "sitl.h"
#include "sitl_os.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PORT 5770

static double  s_speed = 1.0;
static FILE   *s_script;

static void from_program(unsigned who, const uint8_t *b, size_t n) { gateway_bytes(who, b, n); }
void sitl_frame(const uint8_t *f, size_t n) { net_send(f, n); }

/* ------------------------------------------------------------ commands */
static void command(char *line)
{
    line[strcspn(line, "\r\n")] = 0;                 /* of a script */
    if (!strcmp(line, "quit")) exit(0);
    if (!strcmp(line, "help")) { fputs(phone_help(), stdout); return; }
    if (phone_command(line) != 0) printf("? %s\n%s", line, phone_help());
    fflush(stdout);
}
static void keyboard(void)
{
    char line[128];
    if (os_line(line, sizeof line)) command(line);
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
static void pace(uint32_t ms)
{
    static double t0 = -1.0;
    if (s_speed <= 0.0) return;
    if (t0 < 0.0) t0 = os_now() - ms * 1e-3 / s_speed;
    const double ahead = t0 + ms * 1e-3 / s_speed - os_now();
    if (ahead > 0.002) os_sleep(fmin(ahead, 0.5));
    if (ahead < -0.5) t0 = -1.0;                      /* the PC was busy: no race to catch up */
}

void sitl_every_ms(uint32_t ms)
{
    if (ms == 1u) g_phone.verbose = 1u;
    if (s_script) script(ms);
    if (ms % 20u == 0u) { keyboard(); net_poll(from_program); }
    pilot_step(ms);
    if (ms % 1000u == 0u && !g_world.ground)
        printf("%8.2f  north %+.2f west %+.2f up %.2f m, tilt %.1f deg, %.2f V per cell\n", ms * 1e-3, (double)g_world.p.p[0],
               (double)g_world.p.p[1], (double)g_world.p.p[2], (double)sw_tilt_deg(), (double)g_world.vcell);
    fflush(stdout);
    pace(ms);
}

static int usage(void)
{
    fputs("sitl [--port number] [--speed factor, 0 = as fast as it can] [--script file]\n"
          "     [--pilot metres: arms, takes off and lets a program fly so far, again and again]\n", stderr);
    return 2;
}
int main(int argc, char **argv)
{
    int port = PORT;
    for (int i = 1; i < argc; i += 2) {
        if (i + 1 >= argc) return usage();
        if (!strcmp(argv[i], "--port")) port = atoi(argv[i + 1]);
        else if (!strcmp(argv[i], "--speed")) s_speed = atof(argv[i + 1]);
        else if (!strcmp(argv[i], "--script")) { if (!(s_script = fopen(argv[i + 1], "r"))) { perror(argv[i + 1]); return 1; } }
        else if (!strcmp(argv[i], "--pilot") && atoi(argv[i + 1]) > 0) pilot_start((unsigned)atoi(argv[i + 1]));
        else return usage();
    }
    if (port < 1 || port > 65535) return usage();
    if (net_open((uint16_t)port) != 0) { fprintf(stderr, "port %d is not free: is another simulator running?\n", port); return 1; }
    printf("simulated Mech B1 on tcp:127.0.0.1:%d. Ready to arm after about 4 s.\n%s", port, phone_help());
    sitl_run();
}
