/**
 * @file  qwiic.h
 * @brief The two Qwiic ports: supply, and on which port each device is. Below the drivers of App/ (app/ext_sens.h).
 *
 * No hardware and no RTOS: host-tested (Tests/test_qwiic.c). Any device on any port: the ToF and the flow of the ACwing Flow,
 * the compass of the GPS board, its receiver (Teseo-LIV4F or u-blox M10). Every second, while one of them is missing, each port is set up again and the
 * six addresses are called (0x64: the flow bridge in its bootloader); of the two receivers one is enough.
 *
 * Supply: on at the start. "Power good" low and no answer on that port = short circuit or no supply: off, and on again after
 * 5 s. With an answer the port stays on, whatever that signal says: it can be the broken part.
 * Battery low on 2S (specification of the FC, section 4): a port where no device was ever found goes off, until the battery is
 * good again. A port with a device never does, not even while that device does not answer: in flight it can be the ToF.
 */
#ifndef QWIIC_H
#define QWIIC_H

#include <stdint.h>
#include "ext_sens.h"

#define QW_PORTS      2u
#define QW_START_MS   10u          /**< supply on to the first call */
#define QW_OFF_ROUNDS 5u           /**< searches with the supply off, after a fault */
#define QW_LEARN_MS   5000u        /**< a port is on for this long before it can be called unused: a GNSS starts slowly */
#define QW_NO_PORT    0xFFu

typedef struct {
    int32_t (*read)(uint8_t port, uint8_t addr7, uint16_t reg, uint8_t reg_size, uint8_t *d, uint16_t len);   /**< 0 = done; reg_size 0: no register */
    int32_t (*write)(uint8_t port, uint8_t addr7, uint16_t reg, uint8_t reg_size, const uint8_t *d, uint16_t len);
    int32_t (*ping)(uint8_t port, uint8_t addr7);               /**< 0 = it answers  */
    void    (*reset)(uint8_t port);                             /**< bus from scratch */
    void    (*power)(uint8_t port, uint8_t on);
    uint8_t (*power_good)(uint8_t port);                        /**< always 1 without a switch */
    void    (*delay_ms)(uint32_t ms);
    uint8_t (*supply_short)(void);                              /**< 1 = the battery is low and the input current high. NULL = never */
} qw_hw_t;

/* the order of the calls. The compass last: see Tests/renode/sensor.repl */
enum { QW_TOF = 0, QW_FLOW, QW_GNSS, QW_TESEO, QW_FLOW_ROM, QW_MAG, QW_DEVS };

/** for the console and the debugger */
typedef struct {
    uint8_t  on[QW_PORTS];
    uint8_t  saving[QW_PORTS];     /**< off because of the battery */
    uint32_t faults[QW_PORTS];     /**< times that the supply was switched off */
    uint8_t  port[QW_DEVS];        /**< where it was last seen, QW_NO_PORT = never */
} qw_info_t;

/** Ports off, nothing found; fills the buses for ext_init() */
void qw_init(const qw_hw_t *hw, ext_buses_t *b);
void qw_info(qw_info_t *out);

#endif /* QWIIC_H */
