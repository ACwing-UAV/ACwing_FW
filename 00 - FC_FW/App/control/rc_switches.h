/**
 * @file  rc_switches.h
 * @brief RC radio switches (HANDOVER_FW §6): arm switch on AUX1, flight-mode switch on AUX2, KILL switch on AUX3 or AUX4.
 *
 * KILL switch (rcKillSw: 0 off, 1 AUX3, 2 AUX4): to high = KILL, one movement, WHOEVER FLIES, as long as the link is up.
 *   - RSW_KILL_FRAMES frames in a row: one damaged frame of a protocol without a checksum (SBUS) stops nothing.
 *   - Moved while the link was down: it acts when the link is back. High since the first frame (a radio switched on in
 *     flight): nothing, until it has been seen low.
 *   - While it is high the drone does not arm.
 *
 * Arm and mode switches: edges, not levels. They are tracked whenever the radio link is up, and they act only while the
 * radio has control (input_arb.h). The arm switch on takes it, so off -> on -> off also stops a drone flown by the app,
 * but in two movements and with the throttle of the radio in between:
 *   - AUX1 off -> on: ARM, only if the switch was seen off before (a switch left on at power-up never arms).
 *   - AUX1 on -> off, armed: DISARM on the ground; in the air KILL if rcArmSwKill = 1 (as Betaflight), otherwise
 *     DISARM (refused in the air by the flight core).
 *   - AUX2 position change, or the radio taking control: SET_MODE from the map (rcModeMap):
 *       map 0: off (default)   map 1: low ANGLE, mid ALT_HOLD, high POS_HOLD   map 2: low ACRO, mid ANGLE, high ALT_HOLD
 *     A two-position switch gives low and high. Off by default because receivers send 1500 us (mid) on the
 *     channels without a switch: a map always on would change the mode whenever the radio takes control.
 * Levels are never acted on: a radio taking control with the arm switch off does not disarm a drone the app
 * armed. After a link loss the first valid frame sets the positions again without an edge.
 *
 * Positions: low < 1300 us, mid, high > 1700 us; below 800 us no signal (channel not used).
 * Pure logic, flight-control context. Host-testable.
 */
#ifndef RC_SWITCHES_H
#define RC_SWITCHES_H

#include <stdint.h>

#define RSW_KILL_FRAMES 3u     /**< 30 ms with SBUS, 60 ms at 50 Hz */

enum { RSW_NONE = 0, RSW_ARM = 1, RSW_DISARM = 2, RSW_KILL = 3 };

typedef struct {
    uint8_t  link;            /**< radio frames valid (rc_state_t.valid)         */
    uint8_t  radio_ctrl;      /**< the radio has control                         */
    uint8_t  took_control;    /**< it took control on this step                  */
    uint16_t aux_arm_us;      /**< AUX1                                          */
    uint16_t aux_mode_us;     /**< AUX2                                          */
    uint8_t  armed, in_air;
    uint8_t  kill_in_air;     /**< param rcArmSwKill                             */
    uint8_t  mode_map;        /**< param rcModeMap: 0 off, 1, 2                  */
    uint16_t aux_kill_us;     /**< channel of the KILL switch, 0 = none (rsw_kill_us()) */
    uint32_t frames;          /**< valid frames since power-on                   */
} rsw_in_t;

typedef struct {
    uint8_t action;           /**< RSW_NONE / ARM / DISARM / KILL                */
    int8_t  mode;             /**< PV2_MODE_* to set, -1 none                    */
    uint8_t kill_on;          /**< the KILL switch is high now: no arming        */
} rsw_out_t;

void rsw_init(void);
void rsw_step(const rsw_in_t *in, rsw_out_t *out);
/** switch position of a channel: 0 low, 1 mid, 2 high, -1 no signal */
int  rsw_position(uint16_t us);
/** flight mode of a mode-switch position for a map (PV2_MODE_*), -1 none (map 0 = off) */
int  rsw_mode_of(int position, uint8_t map);
/** the channel chosen by rcKillSw among AUX1..AUX4, 0 = off */
uint16_t rsw_kill_us(const uint16_t aux_us[4], uint8_t kill_sw);

#endif /* RC_SWITCHES_H */
