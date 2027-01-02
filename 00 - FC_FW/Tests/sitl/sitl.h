/**
 * @file  sitl.h
 * @brief The flight code on the PC, in closed loop with a simulated Mech B1.
 *
 *   sitl_world.c  the drone: rigid body, motors, floor, battery. No firmware inside
 *   sitl_board.c  the hardware seen by the flight loop: samples of the sensors, motor outputs, time, the other tasks
 *   sitl_phone.c  the phone of the pilot: heartbeat, sticks, commands as text, answers of the drone
 *   sitl_gateway.c  the orders of a program on the port, as the phone will pass them on
 *   sitl_pilot.c  a pilot who works alone: arms, takes off, allows the program
 *   sitl_main.c   the program: real time, commands, port for the PC tools and for ROS 2
 *   sitl_os.c     time, keyboard and TCP port of Linux and Windows
 *   test_sitl.c   flights that must go well, and flights with a failure
 *
 * World: x magnetic north, y west, z up, metres. Body: x forward, y left, z up. Everything about the drone is calculated or
 * ASSUMED (03 - Docs/theory/vehicle-model.md): a flight that works here is not a proof that the drone flies.
 */
#ifndef SITL_H
#define SITL_H

#include <stddef.h>
#include <stdint.h>
#include "ext_sens.h"
#include "plant6.h"
#include "proto_v2.h"

#define SITL_MOTORS 4u

/** what a flight can change; set by sw_init(), then free to write */
typedef struct {
    float   wind[2];                 /**< m/s, north and west                                        */
    float   thrust[SITL_MOTORS];     /**< 1 = healthy, 0 = stopped                                   */
    float   cell_v;                  /**< V per cell at rest; goes down with the charge              */
    uint8_t tof, flow, compass;      /**< 1 = it answers                                             */
} sitl_faults_t;

/* ---- the drone (sitl_world.c) ---- */
typedef struct {
    plant_t p;                       /**< q body -> world, w rad/s, p m, v m/s                        */
    float   f_b[3];                  /**< specific force, body axes, g: what an accelerometer feels   */
    float   amps, vcell;             /**< battery: current, voltage per cell under load               */
    float   hit;                     /**< m/s, hardest contact with the floor                         */
    uint8_t ground;
} sitl_world_t;
extern sitl_world_t  g_world;
extern sitl_faults_t g_faults;

void  sw_init(void);
void  sw_step(const float duty[SITL_MOTORS], float dt);
void  sw_to_body(const float w[3], float b[3]);
float sw_tilt_deg(void);

/* ---- the board (sitl_board.c) ---- */
void     sitl_run(void);                                /**< starts the firmware; never returns: sitl_every_ms() ends the program */
uint32_t sitl_ms(void);                                 /**< simulated time */
double   sitl_gauss(void);

/* ---- the phone (sitl_phone.c) ---- */
void phone_init(void);
void phone_step(uint32_t ms);                            /**< every ms */
/** one line, as "takeoff 1.5"; 0 = understood. phone_help() lists them */
int  phone_command(const char *line);
const char *phone_help(void);
uint8_t phone_send(uint8_t op, const void *p, uint8_t n);  /**< a command; gives its number */
void phone_frame(const uint8_t *frame, size_t n);        /**< a frame that the drone sent to the phone */
typedef struct {
    uint16_t events[80];                                 /**< how many of each PV2_E_ */
    uint8_t  ack_op, ack_result, ack_reason;
    uint8_t  verbose;                                    /**< prints answers and events */
} phone_log_t;
extern phone_log_t g_phone;

/* ---- a program on the port (sitl_gateway.c), a pilot alone (sitl_pilot.c) ---- */
void gateway_bytes(unsigned who, const uint8_t *b, size_t n);  /**< what one of four programs wrote */
void gateway_ack(const pv2_ack_t *a);                    /**< an answer of the drone to the phone */
void pilot_start(unsigned radius_m);                     /**< how far the program may go from the take-off point */
void pilot_step(uint32_t ms);                            /**< every ms */

/* ---- given by the program or by the test ---- */
void sitl_every_ms(uint32_t ms);
void sitl_frame(const uint8_t *frame, size_t n);         /**< every frame that a PC would read on the USB port */

/** frame only of the simulator: the true state. No decoder of the drone knows it, so each one skips it */
#define SITL_FT_TRUTH 0x7Eu
typedef struct __attribute__((packed)) { uint32_t t_ms; float p[3], v[3], q[4]; } sitl_truth_t;

#endif /* SITL_H */
