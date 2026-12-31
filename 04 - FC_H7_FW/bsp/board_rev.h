/**
 * @file  board_rev.h
 * @brief Revision of the board, read from three pins that the board leaves open or ties to ground (BOARD_REV_PORT, _PIN).
 *
 * With the pull-ups of the chip, open = 1: the code 7 is rev A, 6 is B, 5 is C ... 0 is H. An image built for one revision
 * can meet another one: it still starts, tells the app the letter of the board (CAPS hwRev, so that the app offers the right
 * firmware) and does not start the motor outputs. A board without these pins (NUCLEO) has the letter of its board_pins.h.
 */
#ifndef BOARD_REV_H
#define BOARD_REV_H

#include <stdint.h>

/** once, after pins_safe() and before the other two */
void    board_rev_read(void);
/** letter of the board */
char    board_rev(void);
/** 1 = the board is the one this image was built for */
uint8_t board_rev_ok(void);

#endif /* BOARD_REV_H */
