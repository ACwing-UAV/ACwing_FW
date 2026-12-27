/**
 * @file  heading_watch.h
 * @brief Does the heading agree with the way the drone moves? With a wrong compass a position hold pushes in the wrong
 *        direction: the drone flies in wider and wider circles.
 *
 * Over about one second the change of velocity that the accelerometer gives, turned with the heading, must be the one of
 * the GNSS. The angle between the two is the error of the heading. Only changes of speed say something: in a still hover
 * there is nothing to compare, and nothing goes wrong either. No HAL.
 */
#ifndef HEADING_WATCH_H
#define HEADING_WATCH_H

#include <stdint.h>

#define HW_STEPS    5u        /**< solutions between the two velocities compared (1 s at 5 Hz)            */
#define HW_FADE     0.96f     /**< per solution: memory of about 5 s                                      */
#define HW_ENOUGH   12.0f     /**< (m/s)^2 seen before it says anything                                   */
#define HW_LIMIT    0.7f      /**< rad (40 deg): the position loop still works with less                  */
#define HW_ALIKE    0.6f      /**< 0..1: how much the two motions have the same shape, whatever the angle */

typedef struct {
    float    z[HW_STEPS][2], u[HW_STEPS][2];
    uint8_t  n, at;
    float    c, s, zz, uu;    /**< sums, fading                                                           */
    uint8_t  bad;             /**< stays until hw_reset()                                                 */
} heading_watch_t;

void    hw_reset(heading_watch_t *w);
/** at every solution: velocity of the GNSS, and the integral of the acceleration at the same moment (m/s, any origin) */
uint8_t hw_step(heading_watch_t *w, const float z[2], const float u[2]);
/** rad, + = the heading in use is too far to the left. 0 while there is not enough */
float   hw_error(const heading_watch_t *w);

#endif /* HEADING_WATCH_H */
