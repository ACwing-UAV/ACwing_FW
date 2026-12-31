/**
 * @file  alarm.h
 * @brief What the red LED and the buzzer say: faults and battery level, for who has no app in the hand.
 *
 * One alarm at a time, the most urgent. A pattern is ALARM_SLOTS slots of ALARM_SLOT_MS, repeated (table in alarm.c and in
 * 03 - Docs/firmware/h7.md). No hardware and no RTOS: host-tested (Tests/test_alarm.c). The pins are driven by led_task (main.c).
 */
#ifndef ALARM_H
#define ALARM_H

#include <stdint.h>

#define ALARM_SLOT_MS   125u
#define ALARM_SLOTS     16u       /**< a pattern lasts 2 s */
#define ALARM_NO_EST_MS 15000u    /**< no attitude estimate for this long: more than a normal start or a calibration */

/** most urgent first */
typedef enum { ALARM_BATT_EMPTY = 0, ALARM_MOTOR, ALARM_BROKEN, ALARM_BATT_LOW, ALARM_RESTARTED, ALARM_NONE } alarm_id_t;

typedef struct {
    uint8_t batt_level;           /**< PV2_BATT_*; OK when there is no battery                      */
    uint8_t motor_lost;           /**< an ESC or a motor stopped in flight: no arming until a restart */
    uint8_t board_bad;            /**< clock or self-test                                           */
    uint8_t est_running;          /**< attitude estimate                                            */
    uint8_t fault_restart;        /**< this start comes from a fault                                */
} alarm_in_t;

typedef struct { uint8_t slot; uint32_t no_est_ms; alarm_id_t id; } alarm_t;
typedef struct { uint8_t red, buzzer; } alarm_out_t;

/** all zeros to start. One call every ALARM_SLOT_MS */
alarm_out_t alarm_step(alarm_t *a, const alarm_in_t *in);

#endif /* ALARM_H */
