/**
 * @file  nmea.h
 * @brief NMEA 0183 text: sentences from a stream of bytes, their fields as integers, commands. No HAL, no RTOS: host-tested.
 */
#ifndef NMEA_H
#define NMEA_H

#include <stdint.h>

#define NMEA_MAX 128u               /**< between '$' and '*'. PSTMPVRAW is longer than the 82 of the standard */

typedef struct {
    char     s[NMEA_MAX + 1u];      /**< the sentence: "GNGGA,120000.000,..." */
    uint8_t  n, state, sum, got;
    uint32_t bad;                   /**< wrong checksums, sentences too long */
} nmea_t;

/** Feeds one byte; 1 = a whole sentence with the right checksum is in p->s */
int nmea_byte(nmea_t *p, uint8_t b);

/** The field k (0 = the name), up to the next comma; "" if there are fewer */
const char *nmea_field(const char *s, uint8_t k);
/** 1 = the field is `name`, the whole of it */
uint8_t nmea_is(const char *field, const char *name);
/** Decimal number (also 2.0E-01) times 10^decimals, rounded, in *v. 0 = done, -1 = empty field, not a number, or out of 32 bits */
int nmea_num(const char *field, uint8_t decimals, int32_t *v);
/** Hexadecimal, with or without 0x */
int nmea_hex(const char *field, uint32_t *v);

/** "$" body "*CS\r\n" into out; its length, 0 = it does not fit */
uint16_t nmea_command(const char *body, char *out, uint16_t cap);

#endif /* NMEA_H */
