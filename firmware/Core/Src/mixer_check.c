/**
 * @file mixer_check.c
 * @brief Bench check: does the controller push back when you tilt the drone?
 *
 * See mixer_check.h. This only reads values, it never changes anything.
 *
 * Motor layout (control.h):        FRONT
 *                             M4 (CW)  M2 (CCW)
 *                             M3 (CCW) M1 (CW)
 *                                  REAR
 *
 * To resist:
 *   right side down (+roll)  -> right motors M1 M2 faster
 *   nose up (+pitch)         -> front motors M2 M4 slower, rear M1 M3 faster
 *   nose turning right (+yaw)-> CW motors M1 M4 faster (their drag turns the
 *                               frame left), CCW motors M2 M3 slower
 */
#include "mixer_check.h"
#include "control.h"

#include <math.h>
#include <stdio.h>

#define TILT_MIN_RAD   0.15f    /* ~9 deg: smaller tilts are ignored          */
#define TWIST_MIN_RADS 0.50f    /* ~29 deg/s                                  */
#define RESP_MIN       0.02f    /* motor difference that counts as a response */

#define RAD2DEG_F      57.2957795f

static const char *verdict(float push)
{
    if (push >  RESP_MIN) return "RESISTS";
    if (push < -RESP_MIN) return "WRONG SIGN";
    return "NO RESPONSE";
}

void mixer_check_text(char *out, unsigned size, uint8_t armed,
                      uint16_t throttle, uint16_t mode,
                      float roll_rad, float pitch_rad,
                      const float rates[3], const float motor[4])
{
    float thr = ((float)throttle - CRSF_MIN) / (CRSF_MAX - CRSF_MIN);

    if (!armed)
    {
        snprintf(out, size, "CHECK: PROPS OFF, arm in ANGLE mode, throttle above 5%%\r\n");
        return;
    }
    if (thr < THROTTLE_MIN)
    {
        snprintf(out, size, "CHECK: raise throttle above 5%% (below it stabilisation is OFF)\r\n");
        return;
    }

    /* Which disturbance is biggest? Tilts compared in rad, twist scaled so
     * ~0.5 rad/s counts like ~0.15 rad of tilt.                             */
    float a_roll  = fabsf(roll_rad);
    float a_pitch = fabsf(pitch_rad);
    float a_yaw   = fabsf(rates[2]) * (TILT_MIN_RAD / TWIST_MIN_RADS);

    float right = motor[0] + motor[1];      /* M1 M2 */
    float left  = motor[2] + motor[3];      /* M3 M4 */
    float front = motor[1] + motor[3];      /* M2 M4 */
    float rear  = motor[0] + motor[2];      /* M1 M3 */
    float cw    = motor[0] + motor[3];      /* M1 M4 */
    float ccw   = motor[1] + motor[2];      /* M2 M3 */

    uint8_t acro = (uint8_t)(mode > SWITCH_HIGH);

    if (a_yaw >= a_roll && a_yaw >= a_pitch && fabsf(rates[2]) >= TWIST_MIN_RADS)
    {
        /* resisting nose-right needs the CW motors faster */
        float push = (rates[2] > 0.0f) ? (cw - ccw) : (ccw - cw);
        float diff = cw - ccw;
        const char *v = verdict(push);
        snprintf(out, size, "CHECK YAW  : nose turning %s %.0f dps -> %s = %s%s\r\n",
                 rates[2] > 0.0f ? "right" : "left",
                 (double)(fabsf(rates[2]) * RAD2DEG_F),
                 diff >  RESP_MIN ? "CW motors up (M1 M4)" :
                 diff < -RESP_MIN ? "CCW motors up (M2 M3)" : "no motor change",
                 v, (push > -RESP_MIN && push < RESP_MIN) ? " (YAW_KP 0? yaw in mixer?)" : "");
        return;
    }

    if (acro)
    {
        snprintf(out, size, "CHECK: switch to ANGLE mode to test roll/pitch (acro does not level)\r\n");
        return;
    }

    if (a_roll >= a_pitch && a_roll >= TILT_MIN_RAD)
    {
        float push = (roll_rad > 0.0f) ? (right - left) : (left - right);
        float diff = right - left;
        snprintf(out, size, "CHECK ROLL : %s side down %.0f deg -> %s = %s\r\n",
                 roll_rad > 0.0f ? "right" : "left",
                 (double)(a_roll * RAD2DEG_F),
                 diff >  RESP_MIN ? "right motors up (M1 M2)" :
                 diff < -RESP_MIN ? "left motors up (M3 M4)" : "no motor change",
                 verdict(push));
        return;
    }

    if (a_pitch >= TILT_MIN_RAD)
    {
        /* resisting nose-up needs the rear motors faster */
        float push = (pitch_rad > 0.0f) ? (rear - front) : (front - rear);
        float diff = front - rear;
        snprintf(out, size, "CHECK PITCH: nose %s %.0f deg -> %s = %s%s\r\n",
                 pitch_rad > 0.0f ? "up" : "down",
                 (double)(a_pitch * RAD2DEG_F),
                 diff >  RESP_MIN ? "front motors up (M2 M4)" :
                 diff < -RESP_MIN ? "rear motors up (M1 M3)" : "no motor change",
                 verdict(push),
                 (push > -RESP_MIN && push < RESP_MIN) ? " (pitch in mixer?)" : "");
        return;
    }

    snprintf(out, size, "CHECK: level. Tilt right side down, nose down, or twist it\r\n");
}
