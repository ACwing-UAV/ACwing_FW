/**
 * @file  teseo_model.h
 * @brief A Teseo-LIV4F on I2C for the host tests: text out, $PSTM commands in, flash, restart. Written from UM3009 and not from
 *        the driver; what the real module does is checked on the bench (issue 190).
 */
#ifndef TESEO_MODEL_H
#define TESEO_MODEL_H

#include <stdint.h>

typedef struct { uint32_t low, high, app, period_ms; } tm_cfg_t;

typedef struct {
    /* the module */
    uint8_t  present, fix;                       /* fix: 0, 2, 3 */
    tm_cfg_t flash, ram, used;                   /* used: what it started with */
    uint32_t ready_ms, next_ms, boot_ms;
    /* faults */
    uint8_t  no_raw;                             /* firmware without PSTMPVRAW */
    uint8_t  mute;                               /* no reply to commands */
    uint8_t  no_save;                            /* the flash cannot be written */
    uint8_t  save_error;
    uint8_t  decimal_form;                       /* 1: 2.000000E-01, hexadecimal with 0x */
    uint16_t refuse;                             /* CDB refused */
    uint16_t get_error;                          /* CDB that cannot be read */
    /* truth */
    int32_t  lat_e7, lon_e7, alt_mm, ned_mms[3];
    uint32_t day_ms;
    /* counters */
    uint32_t commands, sets, saves, restarts, bad_commands, reads, dropped;
} tm_t;
extern tm_t g_tm;

void tm_factory(void);                           /* powered now, factory configuration */
void tm_advance(uint32_t now_ms);                /* the text of the solutions up to now */
void tm_text(const char *body);                  /* one sentence more, checksum added here */
void tm_power_cycle(uint32_t now_ms);
int32_t tm_recv(uint8_t *d, uint16_t n);         /* 0 = it answered */
int32_t tm_send(const uint8_t *d, uint16_t n);
extern const tm_cfg_t TM_FACTORY, TM_RIGHT;

#endif /* TESEO_MODEL_H */
