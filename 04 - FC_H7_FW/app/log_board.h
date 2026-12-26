/**
 * @file  log_board.h
 * @brief The LogTask of App/ on the microSD card of this board, and its line on the console. Not in the watchdog.
 */
#ifndef LOG_BOARD_H
#define LOG_BOARD_H

#include "cmsis_os2.h"

void log_board_start(osThreadId_t *id);
void log_report(void);

#endif /* LOG_BOARD_H */
