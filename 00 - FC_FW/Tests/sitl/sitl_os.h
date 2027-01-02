/**
 * @file  sitl_os.h
 * @brief What the simulator needs of the PC, the same on Linux and on Windows: time, lines of the keyboard, a TCP port.
 */
#ifndef SITL_OS_H
#define SITL_OS_H

#include <stddef.h>
#include <stdint.h>

double os_now(void);                                     /**< s, never goes back */
void   os_sleep(double s);
/** the next line of the standard input, without its end; 0 = none yet. Does not wait */
int    os_line(char *line, size_t size);

/** Opens 127.0.0.1:port. Only programs of this PC can connect, up to NET_CLIENTS together. 0 = done */
#define NET_CLIENTS 4
int    net_open(uint16_t port);
/** to every program. One that does not read loses whole frames, as on a real port */
void   net_send(const uint8_t *frame, size_t n);
/** gives `got` what each program wrote, and accepts new ones. who: 0 to NET_CLIENTS - 1 */
void   net_poll(void (*got)(unsigned who, const uint8_t *b, size_t n));

#endif /* SITL_OS_H */
