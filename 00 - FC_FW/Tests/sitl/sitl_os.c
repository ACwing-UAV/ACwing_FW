/**
 * @file  sitl_os.c
 * @brief Time, keyboard and TCP port (see sitl_os.h).
 */
#define _GNU_SOURCE
#include "sitl_os.h"
#include <stdio.h>
#include <string.h>

#ifdef _WIN32
#include <winsock2.h>
#include <windows.h>
typedef SOCKET sock_t;
#define BAD INVALID_SOCKET
#define QUIET 0
#define close_sock closesocket
static int would_wait(void) { return WSAGetLastError() == WSAEWOULDBLOCK; }
static void no_wait(sock_t s) { u_long on = 1; (void)ioctlsocket(s, FIONBIO, &on); }
#else
#include <arpa/inet.h>
#include <errno.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
typedef int sock_t;
#define BAD (-1)
#define QUIET MSG_NOSIGNAL
#define close_sock close
static int would_wait(void) { return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR; }
static void no_wait(sock_t s) { (void)fcntl(s, F_SETFL, O_NONBLOCK); }
#endif

/* ------------------------------------------------------------ time */
#ifdef _WIN32
double os_now(void)
{
    LARGE_INTEGER f, t;
    QueryPerformanceFrequency(&f); QueryPerformanceCounter(&t);
    return (double)t.QuadPart / (double)f.QuadPart;
}
void os_sleep(double s) { Sleep((DWORD)(s * 1e3)); }
#else
double os_now(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}
void os_sleep(double s) { const struct timespec t = { (time_t)s, (long)((s - (double)(time_t)s) * 1e9) }; nanosleep(&t, NULL); }
#endif

/* ------------------------------------------------------------ keyboard: a thread waits for a line, the simulator never does */
static char         s_line[128];
static volatile int s_full;                              /* written by one side, emptied by the other */

static void read_lines(void)
{
    char l[sizeof s_line];
    while (fgets(l, sizeof l, stdin)) {
        l[strcspn(l, "\r\n")] = 0;
        while (__atomic_load_n(&s_full, __ATOMIC_ACQUIRE)) os_sleep(0.005);
        memcpy(s_line, l, sizeof l);
        __atomic_store_n(&s_full, 1, __ATOMIC_RELEASE);
    }
}
#ifdef _WIN32
static DWORD WINAPI reader(LPVOID p) { (void)p; read_lines(); return 0; }
static void start_reader(void) { (void)CreateThread(NULL, 0, reader, NULL, 0, NULL); }
#else
static void *reader(void *p) { read_lines(); return p; }
static void start_reader(void) { pthread_t t; if (pthread_create(&t, NULL, reader, NULL) == 0) (void)pthread_detach(t); }
#endif

int os_line(char *line, size_t size)
{
    static int started;
    if (!started) { started = 1; start_reader(); }
    if (!__atomic_load_n(&s_full, __ATOMIC_ACQUIRE)) return 0;
    (void)snprintf(line, size, "%s", s_line);
    __atomic_store_n(&s_full, 0, __ATOMIC_RELEASE);
    return 1;
}

/* ------------------------------------------------------------ TCP */
static sock_t s_door = BAD;
static struct { sock_t s; uint8_t open, rest[512]; size_t n; } s_to[NET_CLIENTS];      /* rest: the end of a frame that did not fit */

int net_open(uint16_t port)
{
#ifdef _WIN32
    WSADATA w;
    if (WSAStartup(MAKEWORD(2, 2), &w) != 0) return -1;
    const BOOL on = TRUE;
    const int only = SO_EXCLUSIVEADDRUSE;                /* there SO_REUSEADDR lets two simulators share a port */
#else
    const int on = 1, only = SO_REUSEADDR;
#endif
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    s_door = socket(AF_INET, SOCK_STREAM, 0);
    if (s_door == BAD) return -1;
    (void)setsockopt(s_door, SOL_SOCKET, only, (const char *)&on, sizeof on);
    if (bind(s_door, (const struct sockaddr *)&a, sizeof a) != 0 || listen(s_door, NET_CLIENTS) != 0) { close_sock(s_door); s_door = BAD; return -1; }
    no_wait(s_door);
    return 0;
}

static void leave(unsigned i) { close_sock(s_to[i].s); s_to[i].open = 0u; }

/* how many bytes went; the connection is closed when it is broken */
static size_t give(unsigned i, const uint8_t *b, size_t n)
{
    const int w = (int)send(s_to[i].s, (const char *)b, n, QUIET);
    if (w >= 0) return (size_t)w;
    if (!would_wait()) leave(i);
    return 0u;
}

void net_send(const uint8_t *f, size_t n)
{
    for (unsigned i = 0; i < NET_CLIENTS; ++i) {
        if (!s_to[i].open) continue;
        if (s_to[i].n) {
            const size_t w = give(i, s_to[i].rest, s_to[i].n);
            s_to[i].n -= w;
            memmove(s_to[i].rest, s_to[i].rest + w, s_to[i].n);
            if (s_to[i].n || !s_to[i].open) continue;
        }
        const size_t w = give(i, f, n);
        if (w && w < n && n - w <= sizeof s_to[i].rest) { s_to[i].n = n - w; memcpy(s_to[i].rest, f + w, n - w); }
    }
}

static void welcome(void)
{
    const sock_t s = accept(s_door, NULL, NULL);
    if (s == BAD) return;
    for (unsigned i = 0; i < NET_CLIENTS; ++i) {
        if (s_to[i].open) continue;
        const int on = 1;
        no_wait(s);
        (void)setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&on, sizeof on);
        s_to[i].s = s; s_to[i].open = 1u; s_to[i].n = 0u;
        return;
    }
    close_sock(s);
}

void net_poll(void (*got)(unsigned, const uint8_t *, size_t))
{
    uint8_t b[256];
    if (s_door == BAD) return;
    welcome();
    for (unsigned i = 0; i < NET_CLIENTS; ++i) {
        while (s_to[i].open) {
            const int n = (int)recv(s_to[i].s, (char *)b, sizeof b, 0);
            if (n > 0) { got(i, b, (size_t)n); continue; }
            if (n == 0 || !would_wait()) leave(i);
            break;
        }
    }
}
