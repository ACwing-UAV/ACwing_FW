/**
 * @file  restart_why.h
 * @brief How the previous run ended, for EVENT 52 of the app: from the record of the fault handler and the flags of the reset.
 *        No hardware: host-tested (Tests/test_restart.c).
 */
#ifndef RESTART_WHY_H
#define RESTART_WHY_H

#include <stdint.h>
#include "fault.h"

/** Argument of EVENT 52 (App/app/restart.h), 0 = it ended well. rsr = RCC_RSR of this start */
uint32_t restart_why(const fault_record_t *last, uint32_t rsr);

#endif /* RESTART_WHY_H */
