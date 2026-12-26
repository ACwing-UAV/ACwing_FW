/**
 * @file  teseo.h
 * @brief ST Teseo-LIV4F GNSS receiver on I2C (7-bit address 0x3A): NMEA out, $PSTM commands in.
 *
 * On the wire there are no registers: a read gives the next bytes of the text, 0xFF when there are none, and a command is
 * written as it is. On sensor_bus_t the read is `recv`; the first byte of a command goes as the "register", as in m10.h.
 *
 * Configuration (UM3009). The module keeps it in its flash, and uses a new one only after a save and a restart. So
 * teseo_poll() first reads the four values from the flash:
 *   CDB 231, 232  messages on I2C: GGA, GSA, RMC, PSTMKFCOV; PSTMPVRAW
 *   CDB 303       period of the solutions, TESEO_PERIOD_MS
 *   CDB 200       "stop detection" and "walking mode" off: they hold or smooth the position of a drone that hovers
 * All right: nothing is written. Else they are set, saved, the module restarts and they are read again. This happens at most
 * TESEO_SAVES times for each start of the firmware, and only when teseo_init() allows it: the restart takes the position away.
 * Without an answer, or with a value refused, the receiver runs as it is (from the factory GGA, GSA and RMC once a second):
 * `configured` stays 0.
 *
 * Read in blocks of 16 bytes, as in the driver of ST, at most TESEO_POLL_MAX for each call. Portable: sensor_bus_t only.
 */
#ifndef TESEO_H
#define TESEO_H

#include <stdint.h>
#include "sensor_bus.h"
#include "nmea.h"
#include "teseo_pvt.h"

#define TESEO_ADDR_7BIT    0x3Au
#define TESEO_CHUNK        16u
#define TESEO_POLL_MAX     128u
#define TESEO_PERIOD_MS    200u     /**< 5 Hz, as the M10; the module can do 10 */
#define TESEO_IDLE_MS      20u      /**< after a read without text */
#define TESEO_ERROR_MS     100u     /**< after a read without an answer */
#define TESEO_ERRORS       30u      /**< that many without a good transfer, 3 s: lost. It covers the restart of the module */
#define TESEO_REPLY_MS     1000u
#define TESEO_SAVE_MS      10000u
#define TESEO_BOOT_MS      1500u
#define TESEO_TRIES        3u
#define TESEO_SAVES        2u

enum { TESEO_OFF = 0, TESEO_CHECK, TESEO_SET, TESEO_SAVE, TESEO_BOOT, TESEO_RUN };
/** teseo_poll() results */
#define TESEO_NEW_PVT   1
#define TESEO_NONE      0
#define TESEO_E_BUS    (-1)
#define TESEO_E_LOST   (-2)

typedef struct {
    sensor_bus_t bus;
    nmea_t       rx;
    teseo_pvt_t  pvt;
    uint8_t      state;             /**< TESEO_* */
    uint8_t      item, tries, waiting, differ, may_save, errors;
    uint8_t      saves;             /**< since the start of the firmware: teseo_init() keeps it */
    uint8_t      configured;        /**< 1 = the four values are in the module */
    uint32_t     app_onoff;         /**< CDB 200 as read */
    uint32_t     sent_ms, wait_from, wait_ms;
} teseo_t;

/** 0 = the device answered, <0 not there. *t is all zeros at the first call.
 *  may_save = 0: the module is not restarted, whatever its configuration (in flight) */
int32_t teseo_init(teseo_t *t, const sensor_bus_t *bus, uint32_t now_ms, uint8_t may_save);
/** Reads the text; TESEO_NEW_PVT with *pvt filled (the last one if several), TESEO_NONE, or an error; after TESEO_E_LOST it must be
 *  probed again */
int32_t teseo_poll(teseo_t *t, uint32_t now_ms, gnss_pvt_t *pvt);

#endif /* TESEO_H */
