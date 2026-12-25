/**
 * @file  alt_ctrl.h
 * @brief Vertical control: height -> climb rate -> collective thrust.
 *
 *   vz_sp  = clamp(kp_h * (h_sp - h), -vz_dn, +vz_up)     (or from the stick)
 *   thrust = (hover + kp_v * (vz_sp - vz) + I) / cos(tilt), I += ki_v * e * dt
 *
 * The integrator covers the error of the hover thrust. Output 0..1 (collective), clamped.
 * kp_v, ki_v, the integrator limit and the minimum collective are fractions of the hover thrust: a thrust of k x
 * hover is an acceleration of (k - 1) g on every frame, so the loop behaves the same at a hover of 0.51 (1S bench
 * vehicle, where the numbers come from) and at 0.2 (thrust-to-weight 5). Only thr_max is absolute, the limit of
 * the motors.
 * Host-testable.
 */
#ifndef ALT_CTRL_H
#define ALT_CTRL_H

#define AC_KP_V_K      0.490f   /**< x hover per m/s: 0.25 at 0.51                    */
#define AC_KI_V_K      0.294f   /**< x hover per m: 0.15 at 0.51                      */
#define AC_I_LIM_K     0.294f   /**< x hover: 0.15 at 0.51                            */
#define AC_THR_MIN_K   0.098f   /**< x hover: 0.05 at 0.51                            */
#define AC_THR_MAX     0.95f

typedef struct {
    float hover;            /**< hover thrust in use (0..1), may change at every step */
    float kp_h;             /**< 1/s                                              */
    float thr_max;
    float integ;            /**< collective                                       */
} alt_ctrl_t;

void  alt_ctrl_init(alt_ctrl_t *c, float hover);
void  alt_ctrl_reset(alt_ctrl_t *c, float integ);
float alt_ctrl_thr_min(const alt_ctrl_t *c);
float alt_ctrl_vz_sp(const alt_ctrl_t *c, float h_sp, float h, float vz_up, float vz_dn);
float alt_ctrl_step(alt_ctrl_t *c, float vz_sp, float vz, float cos_tilt, float dt);

#endif /* ALT_CTRL_H */
