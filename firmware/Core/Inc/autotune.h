/******************************************************************************
 * Aerocore self-tuning rate controller ("autotune")
 *
 * This module is an ADD-ON. It does not replace pid.c / control.c / the mixer.
 * It measures how your drone responds, works out what PID gains that response
 * can support, and writes them into your existing roll/pitch rate PIDs.
 *
 * HOW IT WORKS (3 steps, all automatic once the switch is flipped)
 *
 *   1. LISTEN   1.5 s of hovering with no test signal. Measures gyro noise and
 *               the true loop rate.
 *
 *   2. MEASURE  A small, smooth "wiggle" (16 sine waves from 1.5 to 39.5 Hz)
 *               is added to the roll motor commands, measured in 2-second
 *               windows (4 windows, more only if the data is noisy). The module records
 *               what the gyro does in response, one frequency at a time. That
 *               gives the drone's frequency response (a Bode plot).
 *
 *               If you push a stick past 35 %, leave the 20-80 % throttle range
 *               or a motor hits its limit, the run PAUSES (radio: "AT PAUSE")
 *               and continues by itself 0.3 s after things are back to normal.
 *               Each window only needs about 3 s of calm.
 *               Only disarming, tilting past 30 deg or the switch abort it.
 *
 *   3. DESIGN   Three numbers are fitted to the response:
 *                 b    how hard the drone accelerates per unit of roll command
 *                 tau  motor + propeller lag
 *                 T    total delay (loop, PWM, ESC, gyro filter)
 *               Then it searches Kp, Ki, Kd for the HIGHEST bandwidth that
 *               keeps the closed loop robust (peak sensitivity Ms <= 1.45, i.e.
 *               ~10 dB gain margin / 40 deg phase margin), limits overshoot
 *               (closed-loop peak Mt <= 1.25) and keeps motor noise below a limit.
 *
 *   4. VERIFY   The new gains are applied and step 2 is repeated. If the drone
 *               still behaves as predicted, the gains are kept. If not, the
 *               original gains are restored.
 *
 *   A run without pauses takes about 25 s.
 *
 * HOW TO USE (see README.md for the full procedure)
 *
 *   SWITCH on AT_CH_SWITCH (default CH7, 2- or 3-position):
 *       LOW   autotune off. Your normal gains / manual tuning apply.
 *       MID   use the auto-tuned gains (after a successful run).
 *       HIGH  run autotune (needs: armed, hovering, sticks centered),
 *             then keep the tuned gains while it stays HIGH.
 *       LOW at any time aborts and restores your gains.
 *
 *   or a momentary BUTTON (AT_CH_IS_BUTTON 1):
 *       hold 1 s           start
 *       press during run   abort, your gains come back instantly
 *       tap afterwards     toggle tuned gains <-> your original gains
 *
 * @note  Everything here is static memory. No heap, no new RTOS tasks.
 *        Per-sample cost is < ~1500 cycles; heavy maths is time-sliced.
 *****************************************************************************/
#ifndef AUTOTUNE_H
#define AUTOTUNE_H

#include <stdint.h>
#include "control.h"

/* ========================================================================= */
/*  SETTINGS  (override with -D flags or edit here)                           */
/* ========================================================================= */

/* ---- Radio ---------------------------------------------------------------*/
#ifndef AT_CH_SWITCH
#define AT_CH_SWITCH            7       /* radio channel (1-12 on ExpressLRS)   */
#endif
#ifndef AT_CH_IS_BUTTON
#define AT_CH_IS_BUTTON         0       /* 0 = switch, 1 = momentary button     */
#endif
#define AT_BTN_HOLD_S           1.0f    /* button: hold this long to start       */

/* ---- What to tune --------------------------------------------------------*/
#ifndef AT_AXIS
#define AT_AXIS                 0       /* 0 = roll, 1 = pitch                 */
#endif
#ifndef AT_COPY_TO_OTHER_AXIS
#define AT_COPY_TO_OTHER_AXIS   1       /* 1 = give roll AND pitch the result  */
#endif

/* ---- Start / abort conditions -------------------------------------------*/
#define AT_THR_MIN              0.20f   /* throttle stick range allowed (0..1)  */
#define AT_THR_MAX              0.80f
#define AT_STICK_TOL            0.35f   /* roll/pitch/yaw sticks within +-35 %  */
#define AT_ANGLE_ABORT_RAD      0.52f   /* abort if tilt exceeds 30 degrees     */
#define AT_READY_S              1.0f    /* conditions must hold this long       */

/* ---- Test signal ---------------------------------------------------------*/
#define AT_NOISE_S              1.5f    /* listening time                       */
#define AT_PERIOD_S             2.0f    /* one period = one measuring window    */
#define AT_RAMP_S               2.0f    /* test signal grows over this time     */
#define AT_SETTLE_S             0.6f    /* settle this long before a window     */
#define AT_ID_WINDOWS           4U      /* windows before the first fit...      */
#define AT_ID_WINDOWS_MAX       12U     /* ...up to this many if data is noisy  */
#define AT_VERIFY_WINDOWS       4U
#define AT_VERIFY_WINDOWS_MAX   8U
#define AT_REPEAT_GOOD          0.15f   /* window-to-window error: no extra needed*/
#define AT_LOOP_GAIN_MAX        3.0f    /* tones with a higher loop gain are not */
                                        /* used (feedback swamps the signal)     */
#define AT_CMD_RMS_MAX          0.030f  /* test signal never exceeds this RMS   */
#define AT_CMD_RMS_MIN          0.0020f /* ramp starts here                     */
#define AT_RATE_RMS_TARGET      0.08f   /* stop ramping at this gyro RMS (rad/s)*/
#define AT_HEADROOM             0.02f   /* keep motors this far from 0/idle/1   */

/* ---- Pausing -------------------------------------------------------------*/
#define AT_RESUME_S             0.3f    /* back to normal this long -> continue */
#define AT_FADE_S               0.3f    /* test signal fades back in            */
#define AT_TIMEOUT_S            90.0f   /* give up if a run takes longer        */

/* ---- Design targets ------------------------------------------------------*/
#define AT_MS_TARGET            1.45f   /* peak sensitivity. 1.3 safe, 1.6 snappy*/
#define AT_MT_TARGET            1.25f   /* peak of closed loop: limits overshoot */
#define AT_KI_RATIO             25.0f   /* I corner = bandwidth / this. Lower = */
                                        /* stiffer hold, more overshoot          */
#define AT_NOISE_U_MAX          0.015f  /* max motor-command noise (RMS, 0..1)  */
#define AT_KP_MAX               0.40f

/* ---- Safety --------------------------------------------------------------*/
#define AT_RATE_RMS_ABORT       1.0f    /* rad/s RMS (HP filtered) => oscillating*/
#define AT_CMD_RMS_ABORT        0.10f   /* motor cmd RMS => oscillating          */
#define AT_FIT_RMS_MAX          0.35f   /* worst accepted model-fit error        */
#define AT_REPEAT_MAX           0.35f   /* worst accepted period-to-period error */
#define AT_VERIFY_MS_MAX        1.90f   /* worst Ms accepted after verification  */

/* ========================================================================= */
/*  STATUS                                                                    */
/* ========================================================================= */

typedef enum
{
    AT_IDLE = 0,    /* switch low, nothing happening                           */
    AT_WAIT,        /* switch high, waiting for hover conditions                */
    AT_NOISE,       /* listening                                               */
    AT_RAMP,        /* test signal fading in                                   */
    AT_MEASURE,     /* recording                                               */
    AT_FIT,         /* fitting model (time-sliced)                             */
    AT_DESIGN,      /* searching gains (time-sliced)                           */
    AT_APPLY,       /* blending to new gains                                   */
    AT_WARM2,       /* verification: settle                                    */
    AT_MEAS2,       /* verification: recording                                 */
    AT_CHECK,       /* verification: judging (time-sliced)                     */
    AT_DONE,        /* success: tuned gains are active                         */
    AT_FAILED       /* aborted: original gains restored                        */
} at_state_t;

typedef enum
{
    AT_OK = 0,
    AT_ERR_NONE_YET,        /*  1 waiting                                      */
    AT_ERR_ARM,             /*  2 not armed / disarmed during run              */
    AT_ERR_THROTTLE,        /*  3 throttle outside AT_THR_MIN..MAX             */
    AT_ERR_STICKS,          /*  4 roll/pitch/yaw stick moved                   */
    AT_ERR_ANGLE,           /*  5 tilted too far                               */
    AT_ERR_SWITCH,          /*  6 switch lowered by pilot                      */
    AT_ERR_GAP,             /*  7 radio/IMU gap (data not continuous)          */
    AT_ERR_RATE,            /*  8 loop rate outside 150..1600 Hz               */
    AT_ERR_TIMING,          /*  9 loop timing too irregular                    */
    AT_ERR_NOT_STEADY,      /* 10 drone not steady during listening            */
    AT_ERR_SATURATION,      /* 11 motors too close to limits (change throttle) */
    AT_ERR_OSCILLATION,     /* 12 oscillation detected, gains restored         */
    AT_ERR_NOISY,           /* 13 repeat measurements disagree (vibration?)    */
    AT_ERR_SIGN,            /* 14 axis sign wrong (check mixer signs)          */
    AT_ERR_FIT,             /* 15 model does not fit the data                  */
    AT_ERR_DESIGN,          /* 16 no gains met the robustness target           */
    AT_ERR_VERIFY,          /* 17 verification run disagreed, gains restored   */
    AT_ERR_TIMEOUT          /* 18 run took over AT_TIMEOUT_S (too many pauses) */
} at_err_t;

typedef struct
{
    at_state_t state;
    at_err_t   err;
    uint8_t    progress;            /* 0..100 within the whole procedure        */
    uint8_t    tuned_valid;         /* 1 = a successful result is stored        */

    float loop_hz;                  /* measured loop rate                       */
    float noise_rate_rms;           /* gyro noise, rad/s                        */

    float base_kp, base_ki, base_kd;    /* gains before autotune                */
    float kp, ki, kd;                   /* tuned gains                          */

    float model_b;                  /* rad/s^2 per unit command                 */
    float model_tau_ms;             /* motor lag                                */
    float model_delay_ms;           /* total delay                              */
    float fit_error;                /* 0 = perfect; < 0.15 good                 */

    float pred_crossover_hz;        /* predicted loop bandwidth                 */
    float pred_ms;                  /* predicted peak sensitivity               */
    float pred_pm_deg;              /* predicted phase margin                   */
    float pred_noise_u;             /* predicted motor noise RMS                */
    float verify_ms;                /* Ms re-measured on the verification run   */

    uint8_t  paused;                /* 1 = run is paused (see pause_why)        */
    uint8_t  pauses;                /* how many times this run paused           */
    at_err_t pause_why;             /* AT_ERR_STICKS / _THROTTLE / _SATURATION  */
    uint8_t  windows;               /* measuring windows completed this pass    */

    /* diagnostics, also filled when a run fails at the measuring/fit stage */
    uint8_t fail_pass;              /* 1 = identification, 2 = verification    */
    uint8_t valid_tones;            /* test frequencies that were usable (/16)  */
    uint8_t fail_has_model;         /* 1 = model numbers below are from the fit */
    uint8_t fail_lag_edge;          /* 1 = motor lag hit the 2 / 150 ms limit   */
    float   repeat_err;             /* period-to-period disagreement (0 = none) */
} at_status_t;

/* ========================================================================= */
/*  API  (3 calls in flight_task + 1 in debug_task, see integration patch)    */
/* ========================================================================= */

/** Call once after control_init(). */
void autotune_init(Control *c);

/** Call every loop AFTER tune_pid() and BEFORE control_update().
 *  Writes the autotune's gains into the PIDs (needed because tune_pid()
 *  rewrites a gain every loop). Does nothing while the switch is LOW. */
void autotune_pre(Control *c, const uint16_t rc[16]);

/** Call every loop AFTER control_update(), only when the radio link is OK.
 *  Runs the state machine, may ADD the test signal to motor[] and records the
 *  response.
 *
 *  @param rate_rad  body rates p,q,r from attitude_get_rates() (rad/s)
 *  @param roll_rad  roll angle, @param pitch_rad pitch angle
 *  @param dt        this loop's time step (s)
 *  @param motor     the 4 motor values just computed (0..1). May be modified. */
void autotune_post(Control *c, const uint16_t rc[16], const float rate_rad[3],
                   float roll_rad, float pitch_rad, float dt, float motor[4]);

/** Current status (read-only; safe to read from any task for display). */
const at_status_t *autotune_status(void);

/** Call from the LOWEST priority task (debug_task). Prints progress and
 *  results over USB when something new has happened. Never call from the
 *  flight task: USB printing can block for up to 20 ms. */
void autotune_report_poll(void);

/** Short text for the radio's flight-mode display, e.g. "AT RAMP 35%".
 *  Returns number of characters written (0 when autotune is idle). */
unsigned autotune_radio_text(char *out, unsigned size);

#ifdef AT_HOST_BUILD
/* PC simulation only: the test harness supplies a millisecond clock. */
extern uint32_t at_host_millis(void);
#endif

#endif /* AUTOTUNE_H */
