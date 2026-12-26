/**
 * @file  usb_board.h
 * @brief USB port of this board: the device of App/bsp/usb_cdc.h, started and served by the LogTask, and its line on the console.
 *
 * It carries telemetry, parameters, calibrations and the flight log, and never flies the drone (ADR 0009, usb_link.h).
 */
#ifndef USB_BOARD_H
#define USB_BOARD_H

/** usb_pump of log_task_cfg_t. The first call starts the device: ST's driver needs the tick of FreeRTOS. */
void usb_board_pump(void);
void usb_board_report(void);

#endif /* USB_BOARD_H */
