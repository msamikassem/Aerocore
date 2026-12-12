#ifndef MANUAL_TUNE_H
#define MANUAL_TUNE_H

#include <stdint.h>
#include "control.h"  // Must define Control

/**
 * @file manual_tune.h
 * @brief Manual PID tuning with one momentary button and one slider
 *
 *   Button (MT_CH_BUTTON, default CH9)
 *       tap          next gain: P -> I -> D -> P
 *       hold 1 s     manual tuning ON / OFF
 *
 *   Slider (MT_CH_SLIDER, default CH10)
 *       sets the selected gain while manual tuning is ON
 *
 *   OFF (default at power-up): the drone flies the gains from control.h.
 *   ON : the slider sets the selected gain for roll and pitch. A newly
 *        selected gain keeps its value until the slider is moved through it
 *        ("pickup"), so switching gains never makes a gain jump.
 *
 *   Radio display: "P: 0.050" when OFF, "TUNE P: 0.050" when ON, with
 *   " ^" or " v" added while the slider has to be moved up or down to pick
 *   the gain up.
 */

#ifndef MT_CH_BUTTON
#define MT_CH_BUTTON    9       // momentary button channel
#endif
#ifndef MT_CH_SLIDER
#define MT_CH_SLIDER    10      // slider channel
#endif
#define MT_HOLD_S       1.0f    // hold this long to switch manual tuning on/off

/**
 * @brief PID gain selection
 *
 * P selects the proportional gain, I selects the integral gain,
 * and D selects the derivative gain.
 */
typedef enum
{
    PID_SEL_P = 0,
    PID_SEL_I = 1,
    PID_SEL_D = 2
} pid_sel_t;

/**
 * @brief Runs the manual tuning (call once every flight loop)
 *
 * @param button Raw value of the button channel (rc[MT_CH_BUTTON - 1])
 * @param slider Raw value of the slider channel (rc[MT_CH_SLIDER - 1])
 * @param dt     Loop time step in seconds (for the long-press timer)
 * @param c      Pointer to the PID control structure
 * @return Selected PID gain (P, I, or D)
 */
pid_sel_t tune_pid(uint16_t button, uint16_t slider, float dt, Control *c);

/**
 * @brief Back to the power-up state (manual OFF, P selected). Used by tests.
 */
void manual_tune_reset(void);

/**
 * @brief 1 if manual tuning is ON, 0 if the control.h gains are flying
 */
uint8_t manual_tune_active(void);

/**
 * @brief Text for the radio: "P: 0.050" (OFF) or "TUNE P: 0.050 ^" (ON)
 *
 * @param out  Output buffer
 * @param size Size of the output buffer
 * @param sel  Selected PID gain
 * @param c    Pointer to the PID control structure
 */
void manual_tune_text(char *out, unsigned int size, pid_sel_t sel, const Control *c);

/**
 * @brief Format the selected PID gain as text (in crsf.c)
 */
void CRSF_pid_text(char *out, unsigned int size, pid_sel_t sel, const Control *c);

/**
 * @brief Build a CRSF flight mode telemetry frame (in crsf.c)
 *
 * @param packet Output buffer for the packet
 * @param text Flight mode text to send
 * @return Number of bytes in the packet
 */
uint8_t CRSF_build_fm_frame(uint8_t *packet, const char *text);

#endif
