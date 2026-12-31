/**
 * @file  ext_i2c.h
 * @brief Binding of the expansion (Qwiic) devices to the buses of the board.
 *
 * Code in 04 - FC_H7_FW/app/qwiic_board.c: two ports.
 */
#ifndef EXT_I2C_H
#define EXT_I2C_H

#include "ext_sens.h"

void ext_i2c_buses(ext_buses_t *b);      /**< fills every member; comes in as zeros */

#endif /* EXT_I2C_H */
