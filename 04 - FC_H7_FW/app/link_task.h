/**
 * @file  link_task.h
 * @brief The task of the link to the BLE bridge (bridge_app.h): every ms, and at the end of every frame.
 */
#ifndef LINK_TASK_H
#define LINK_TASK_H

#include "cmsis_os2.h"

#define LINK_TASK_STACK 1024u
#define LINK_TASK_LIMIT 100u       /**< ms between two reports to the watchdog, at most */

/** Before the scheduler starts: the bridge is in reset from here */
void link_task_start(osThreadId_t *id, void (*alive)(void));
/** One line on the console */
void link_report(void);

#endif /* LINK_TASK_H */
