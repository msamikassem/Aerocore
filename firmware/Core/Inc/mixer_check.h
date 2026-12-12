/**
 * @file mixer_check.h
 * @brief Bench check: does the controller push back when you tilt the drone?
 *
 * PROPS OFF. Arm in ANGLE mode, throttle above 5 %, then tilt or twist the
 * drone by hand. A USB line tells you what the drone thinks you did and
 * whether the motors push back the right way, for example:
 *
 *   CHECK ROLL : right side down 18 deg -> right motors up (M1 M2) = RESISTS
 *   CHECK PITCH: nose up 15 deg -> front motors up (M2 M4) = WRONG SIGN
 *   CHECK YAW  : nose turning right 40 dps -> no motor change = NO RESPONSE (YAW_KP 0?)
 *
 * Compare the first part with what you really did (catches IMU orientation
 * errors), and the motors named with the motors that really speed up
 * (catches motor wiring order errors).
 */
#ifndef MIXER_CHECK_H
#define MIXER_CHECK_H

#include <stdint.h>

/**
 * @brief One line describing the strongest tilt/twist and the motor response
 *
 * @param out       output text buffer (at least 100 bytes)
 * @param size      size of out
 * @param armed     ctrl.armed
 * @param throttle  raw throttle channel (172..1811)
 * @param mode      raw mode channel (above SWITCH_HIGH = acro)
 * @param roll_rad  roll angle from the attitude estimator
 * @param pitch_rad pitch angle from the attitude estimator
 * @param rates     body rates p, q, r (rad/s)
 * @param motor     the 4 motor values M1..M4 (0..1) sent to the ESCs
 */
void mixer_check_text(char *out, unsigned size, uint8_t armed,
                      uint16_t throttle, uint16_t mode,
                      float roll_rad, float pitch_rad,
                      const float rates[3], const float motor[4]);

#endif /* MIXER_CHECK_H */
