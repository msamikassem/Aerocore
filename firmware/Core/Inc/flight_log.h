/**
 * @file flight_log.h
 * @brief Flight recorder: the last 30 s of flight, kept in RAM, sent over USB
 *
 * While the drone is armed and the throttle has been above 20 %, 50 times a
 * second it stores what the flight controller saw and did: the attitude
 * estimate, gyro rates, sticks, motor outputs, the I terms and the autotune
 * state. Recording stops when you disarm, so after landing (or a crash) the
 * last 30 seconds of that flight are still there.
 *
 * Getting the log:
 *   1. Land and disarm. Leave the battery in (the log is lost at power-off).
 *   2. Plug in USB and open your serial monitor.
 *   3. Type   log   and press Enter.
 *   4. Copy everything from "# Aerocore flight log" to "# end" into a .txt
 *      file. The normal debug prints pause for 60 s so it is easy to copy
 *      (press Enter to bring them back sooner).
 *
 * Arming again starts a new recording only once the throttle goes above
 * 20 %, so arming on the bench to check something does not erase the log.
 *
 * Memory: 1500 samples x 40 bytes = 60 KB of RAM. No heap, no extra task.
 */
#ifndef FLIGHT_LOG_H
#define FLIGHT_LOG_H

#include <stdint.h>
#include "control.h"

#define FL_RATE_HZ      50U         /* samples per second                     */
#define FL_SAMPLES      1500U       /* 1500 / 50 Hz = the last 30 s           */
#define FL_START_THR    0.20f       /* a new recording starts above this      */

/** Call once at start-up. */
void flight_log_init(void);

/**
 * @brief Call every flight loop, after autotune_post() (so the motor values
 *        are the ones really sent to the ESCs).
 */
void flight_log_record(const Control *c, const uint16_t rc[16], const float rates[3],
                       float roll_rad, float pitch_rad, const float motor[4], float dt);

/**
 * @brief Call from debug_task (lowest priority). Reads USB commands:
 *          log   print the recording
 *        Any other line resumes the normal debug prints.
 */
void flight_log_usb_poll(void);

/** 1 = the normal debug prints should stay quiet (just after a dump). */
uint8_t flight_log_quiet(void);

/** Print the recording (used by flight_log_usb_poll and by the PC tests). */
void flight_log_dump(void);

#endif /* FLIGHT_LOG_H */
