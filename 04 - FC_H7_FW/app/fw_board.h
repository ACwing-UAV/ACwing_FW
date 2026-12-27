/**
 * @file  fw_board.h
 * @brief The firmware update (fw_update.h) on this board: slots of the bootloader, both links, its task.
 */
#ifndef FW_BOARD_H
#define FW_BOARD_H

#include "app_task.h"

/** For app_task_cfg_t.fw. Before the scheduler starts */
const app_fw_t *fw_board_start(void);
/** Console: state, and the stack of the task that was never used */
void fw_board_report(void);

#endif /* FW_BOARD_H */
