/**
 * @file  motor_select.h
 * @brief The motor layout and the outputs chosen by the user (parameters `motorLayout`, `motorOut1..8`).
 *
 * Read once at boot: a change needs a restart, and until then the drone does not arm. Tables: motor_layout.h.
 */
#ifndef MOTOR_SELECT_H
#define MOTOR_SELECT_H

#include "motor_layout.h"

/** what CHECKS item 13 carries when the layout does not allow to arm (0 is "no frame profile") */
enum { ML_OK = 0, ML_BAD = -1, ML_RESTART = -2, ML_ESC_LOST = -3, ML_MOTOR_LOST = -4 };

typedef struct {
    const ml_layout_t *layout;     /**< never NULL                                                  */
    uint8_t out[ML_MOTORS_MAX];    /**< output 1..8 of each motor                                   */
    uint8_t ok;                    /**< 0: more motors than outputs, or an output missing or used twice */
} ml_now_t;

/** reads the parameters: once, before the control starts. outputs = motor outputs of this board */
const ml_now_t *ml_boot(uint8_t outputs);
/** the layout in use (quad X before ml_boot()) */
const ml_now_t *ml_now(void);
/** ML_OK, or why the drone must not arm */
int8_t  ml_state(void);

/** duty of motor 1..n -> duty of output 1..outputs. The outputs without a motor, and all of them with a bad map: 0 */
void    ml_route(const ml_now_t *m, const float *duty, float *by_output, uint8_t outputs);
/** output of motor 1..n; 0 = none */
uint8_t ml_output(const ml_now_t *m, uint8_t motor);

/* ---- motors lost in flight (flight-control context). It is for good: no arming until the next restart ---- */
/** 1 = the drone can fly without that ESC (0 = A, 1 = B): the only case in which its loss is looked for */
uint8_t ml_can_lose(uint8_t esc);
/** the mixer goes on with the motors of the other ESC, if it can */
void    ml_lose(uint8_t esc);
/** motor 1..n is gone: the mixer goes on with the others. 1 = done, 0 = they cannot keep the drone level: nothing changes */
uint8_t ml_lose_motor(uint8_t motor);
/** the motors left, NULL = all of them */
const ml_left_t *ml_left(void);
/** motors lost one by one: bit i = motor i + 1 */
uint8_t ml_lost_motors(void);
/** 0 = the motors left do not control the heading */
uint8_t ml_yaw(void);
/** highest collective now / the one of the whole layout */
float   ml_share(void);

#endif /* MOTOR_SELECT_H */
