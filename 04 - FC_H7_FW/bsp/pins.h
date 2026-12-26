/**
 * @file  pins.h
 * @brief Pin table of the board: identifiers, safe states, alternate functions.
 */
#ifndef PINS_H
#define PINS_H

#include <stdint.h>
#include "board_pins.h"

/** State given by pins_safe(). KEEP: not touched (reset state: analog, or the debug port). OPEN: open drain, released. */
typedef enum { PIN_SAFE_KEEP = 0, PIN_SAFE_LOW, PIN_SAFE_HIGH, PIN_SAFE_OPEN, PIN_SAFE_PULLDOWN } pin_safe_t;

/** PIN_<net> for each line of the table of the board */
typedef enum {
#define X(net, port, pin, fn, af, safe) PIN_##net,
    BOARD_PINS(X)
#undef X
    PIN_COUNT
} pin_t;

/** Motor outputs low, chip selects high, supplies of the external ports off. First thing at start-up, and in the fault
 * handler: registers only, no RAM needed besides the stack. */
void pins_safe(void);
/** Hands a pin to its peripheral. The peripheral must be configured first. */
void pin_to_peripheral(pin_t p);
void pin_write(pin_t p, uint8_t high);
typedef enum { PIN_PULL_NONE = 0, PIN_PULL_UP = 1, PIN_PULL_DOWN = 2 } pin_pull_t;
/** Level that a signal takes when nothing drives it */
void pin_pull(pin_t p, pin_pull_t pull);
/** Drives a pin by hand as open drain, to free an I2C bus: released (high through the pull-up) or low. It stays open drain
 *  when pin_to_peripheral() gives it back. */
void pin_open_drain(pin_t p, uint8_t released);
void pin_input(pin_t p);
uint8_t pin_read(pin_t p);
/** Input with an interrupt on the rising edge. Returns its line, 0..15 (the vector is up to the caller). */
unsigned pin_irq_rising(pin_t p);
/** 1 = every motor pin is still as pins_safe() left it: output at 0, or input with a pull-down. Read from the registers. */
uint8_t pins_motors_off(void);

#endif /* PINS_H */
