/******************************************************************************
 * Aerocore self-tuning rate controller. See autotune.h for the overview.
 *
 * File map
 *   1. constants + tables
 *   2. state
 *   3. small helpers (complex maths, gains in/out, events)
 *   4. fitting   : frequency response -> (b, tau, T)
 *   5. design    : (b, tau, T) -> Kp, Ki, Kd  (and robustness check)
 *   6. state machine (autotune_post)
 *   7. public API / reporting
 *
 * Maths summary
 *   Plant seen by the rate loop (command -> gyro rate):
 *                         b * exp(-s*T)
 *        G(s) = -------------------------------
 *                      s * (tau*s + 1)
 *   Controller exactly as implemented in pid.c (D on measurement, filtered):
 *        C(z) = Kp + Ki*dt/(1 - z^-1) + Kd*alpha*(1-z^-1)/(dt*(1-(1-alpha)z^-1))
 *   Loop L = G*C,  sensitivity S = 1/(1+L).  We keep max|S| <= AT_MS_TARGET.
 *****************************************************************************/
#include "autotune.h"

#include <math.h>
#include <string.h>

#ifdef AT_HOST_BUILD
  #include <stdio.h>
  #define AT_PRINT(...)   printf(__VA_ARGS__)
  #define AT_NOW_MS()     at_host_millis()
#else
  #include "stm32f4xx_hal.h"
  #include "usb_comm.h"
  #define AT_PRINT(...)   usb_printf(__VA_ARGS__)
  #define AT_NOW_MS()     HAL_GetTick()
#endif

/* ========================================================================= */
/* 1. CONSTANTS                                                               */
/* ========================================================================= */

#define PI_F            3.14159265f
#define TWO_PI_F        6.28318531f
#define HALF_PI_F       1.57079633f

#define NT              16          /* number of test tones                    */
#define NW              80          /* points on the design frequency grid     */
#define NSHAPE          10          /* controller shapes tried                 */

#define BLOCK_S         0.25f       /* statistics block length                 */
#define HP_HZ           1.0f        /* high-pass corner for noise statistics   */
#define APPLY_S         0.5f        /* time to blend into the new gains        */
#define GAP_MS          50U         /* max gap between calls during a run      */

#define CMD_RMS_FACTOR  1.3977f     /* rms of the unit test signal = sqrt(sum(a^2)/2) */

/* Limits for plausible models */
#define TAU_MIN         0.002f
#define TAU_MAX         0.150f
#define T_MAX           0.040f
#define B_MIN           20.0f
#define B_MAX           200000.0f
#define LOOP_HZ_MIN     150.0f
#define LOOP_HZ_MAX     1600.0f

/* Work per call (keeps the flight loop fast) */
/* Sized so that no single call costs more than ~15k instructions even at -O0
 * (measured on a Cortex-M4 emulator; the 800 Hz loop has 120k cycles).      */
#define FIT_ROWS_PER_CALL   1
#define FIT_TONES_PER_CALL  4
#define DSG_PTS_PER_CALL    5
#define EVAL_PTS_PER_CALL   20          /* one gain candidate = NW/20 = 4 calls  */
#define KP_COARSE           1.15f       /* Kp search: coarse step...             */
#define KP_FINE             1.03f       /* ...then fine step near the limit      */

#define NCOARSE         96
#define NFINE           24

/* Test tones: prime multiples of the base frequency (1/window). Primes mean no
 * tone is a harmonic of another, so nonlinear distortion does not land on a
 * neighbouring tone. With a 2 s window they are 1.5 ... 39.5 Hz.             */
static const uint16_t tone_m[NT] =
{ 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 43, 53, 61, 71, 79 };

/* Amplitude grows with frequency (a = m/79). Reason: the drone's response
 * falls roughly as 1/frequency^2, so a flat command would leave the high
 * tones buried in noise while the low tones swing the drone around.          */
static const float tone_amp[NT] =
{
    0.0380f, 0.0633f, 0.0886f, 0.1392f, 0.1646f, 0.2152f, 0.2405f, 0.2911f,
    0.3671f, 0.3924f, 0.4684f, 0.5443f, 0.6709f, 0.7722f, 0.8987f, 1.0000f
};

/* Starting phases (found offline by random search: crest factor 1.92) */
static const float tone_phase[NT] =
{
    1.4578f, 3.3988f, 2.0186f, 4.2299f, 3.2999f, 1.9288f, 3.2508f, 5.6104f,
    0.5020f, 4.6851f, 4.6605f, 2.0752f, 1.9122f, 0.9301f, 3.7767f, 5.6178f
};

/* Which way each motor moves for a positive command on each axis.
 * Row 0 = roll (matches control.c). Row 1 = pitch (matches the table in
 * control.h; if your pitch mixer differs the autotune reports AT_ERR_SIGN). */
static const float mix_sign[2][4] =
{
    { -1.0f, -1.0f, +1.0f, +1.0f },
    { -1.0f, +1.0f, -1.0f, +1.0f }
};

/* Controller shapes searched: Kd = Kp * kd_factor * tau     (cancels motor lag)
 *                             Ki = Kp * (Kp*b) / AT_KI_RATIO (I corner well below
 * crossover: a quad is an integrator, so a big I term always overshoots)      */
static const float shape_kd[NSHAPE] = { 0.20f, 0.30f, 0.40f, 0.50f, 0.60f,
                                       0.70f, 0.80f, 0.90f, 1.05f, 1.20f };

/* ========================================================================= */
/* 2. STATE                                                                   */
/* ========================================================================= */

typedef struct { float re, im; } cf_t;

typedef struct
{
    float b, tau, T;        /* the model                                       */
    float err;              /* rms fit error (nepers/rad mix)                  */
    float repeat;           /* median period-to-period disagreement            */
    uint8_t valid;
} model_t;

enum { EV_WAIT = 1, EV_START, EV_NOISE, EV_FIT1, EV_DESIGN, EV_FIT2, EV_DONE,
       EV_FAIL, EV_CANCEL, EV_PAUSE, EV_RESUME, EV_MORE, EV_RELISTEN };

static at_status_t st;

static struct
{
    /* flow */
    uint8_t  seen_low;      /* switch has been LOW since boot (blocks auto-start) */

    /* momentary-button input (AT_CH_IS_BUTTON) */
    uint8_t  vmode;         /* virtual switch position made from button presses */
    uint8_t  btn_init, btn_idle_high, btn_down, btn_used, pending_start;
    float    btn_t;         /* how long the button has been held (s)          */
    uint8_t  override;      /* 1 = we are driving the gains during a run       */
    uint8_t  pass;          /* 1 = identify, 2 = verify                        */
    uint32_t last_ms;
    float    t_phase;       /* seconds in current phase                        */
    uint16_t stage;         /* sub-step for time-sliced states                 */
    float    ready_t;
    float    d_tau;         /* D-filter time constant of the real PID          */
    uint8_t  tuned_applied; /* 1 = tuned gains currently written into the PIDs */
    uint8_t  filt_init;     /* 1 = seed the filters with the next sample       */

    /* gains */
    float base[3], tuned[3], cur[3];

    /* timing */
    float    dt_sum;
    uint32_t dt_cnt, dt_bad;
    float    dt;            /* nominal loop period                              */

    /* filters and statistics */
    float y_prev, y_hp, u_prev, u_hp, d_f;
    float blk_t, blk_y2, blk_u2;
    uint32_t blk_n;
    float noise_y2, noise_d2;   /* sums during the listening phase              */
    uint32_t noise_n;
    float sig_y, sig_d;         /* measured: gyro noise, D-filter noise          */

    /* test signal */
    uint32_t Np;            /* samples per window (one signal period)        */
    cf_t     z[NT], W[NT];
    float    s, s_max, g;
    uint8_t  frozen;
    uint8_t  frz_cnt;       /* consecutive blocks with a clear response      */
    float    fade;          /* 0..1, test signal fades in after a pause      */
    uint32_t ramp_n, ramp_len;
    struct { float ur, ui, yr, yi; } acc[2][NT];   /* even / odd windows     */
    struct { float ur, ui, yr, yi; } tmp[NT];      /* the window in progress */
    uint32_t win_k;         /* samples in the window in progress            */
    uint32_t settle_left;   /* samples to wait before a window may start     */
    uint32_t settle_n;
    uint8_t  nwin;          /* completed windows this pass                   */
    uint8_t  need_win;      /* windows needed before the next fit attempt    */

    /* pausing */
    uint8_t  paused;
    float    resume_t;      /* how long conditions have been fine again      */
    float    run_t;         /* time since the run started                    */

    /* maths done per call (doubled when the loop is slow) */
    uint8_t  rpc, tpc, gpc, epc;

    /* fit working data */
    float f_w[NT], f_om[NT], f_lnm[NT], f_lnom[NT], f_ph[NT];
    float f_sumw, f_best_cost, f_best_tau, f_centre;
    float f_erel[NT], f_psi[NT];
    uint8_t f_valid[NT], f_tone;
    uint8_t f_edge;
    uint8_t f_refit;        /* 1 = tones with high loop gain already dropped */
    uint8_t f_fin, f_lchk, f_drop;  /* finish stage bookkeeping              */
    model_t model[2];           /* [0] = identification, [1] = verification     */

    /* design grid */
    float om[NW];
    cf_t  G[NW], Dd[NW], Ii[NW];
    float d_best_score, d_best[3], d_best_ms, d_best_pm, d_best_noise;
    uint8_t d_shape;
    float   d_kp, d_kp_good;
    uint8_t d_fine;             /* 0 = coarse steps, 1 = fine steps          */
    uint8_t d_have;
    uint8_t d_busy;             /* 1 = a candidate is being evaluated        */
    float   d_ki, d_kd, d_noise;

    /* candidate evaluation in slices */
    struct
    {
        float kp, ki, kd;
        float s2max, t2max, wc, lre, lim, l2prev;
        uint8_t j;
    } cand;

    /* event ring buffer (flight task -> debug task) */
    volatile uint8_t ev_head, ev_tail;
    uint8_t ev[8];
} cx;

/* ========================================================================= */
/* 3. HELPERS                                                                 */
/* ========================================================================= */

static inline cf_t cmk(float re, float im) { cf_t r; r.re = re; r.im = im; return r; }
static inline cf_t cmul(cf_t a, cf_t b) { return cmk(a.re*b.re - a.im*b.im, a.re*b.im + a.im*b.re); }
static inline cf_t cdiv(cf_t a, cf_t b)
{
    float d = b.re*b.re + b.im*b.im;
    if (d < 1e-30f) d = 1e-30f;
    return cmk((a.re*b.re + a.im*b.im)/d, (a.im*b.re - a.re*b.im)/d);
}
static inline float cabs2(cf_t a) { return a.re*a.re + a.im*a.im; }

static float wrap_pi(float a)
{
    while (a >  PI_F) a -= TWO_PI_F;
    while (a <= -PI_F) a += TWO_PI_F;
    return a;
}

static Pid *axis_pid(Control *c)  { return (AT_AXIS == 0) ? &c->roll_rate  : &c->pitch_rate; }
static Pid *other_pid(Control *c) { return (AT_AXIS == 0) ? &c->pitch_rate : &c->roll_rate;  }

static void get_gains(Control *c, float g[3])
{
    Pid *p = axis_pid(c);
    g[0] = p->kp; g[1] = p->ki; g[2] = p->kd;
}

static void set_gains(Control *c, const float g[3])
{
    Pid *p = axis_pid(c);
    p->kp = g[0]; p->ki = g[1]; p->kd = g[2];
#if AT_COPY_TO_OTHER_AXIS
    Pid *q = other_pid(c);
    q->kp = g[0]; q->ki = g[1]; q->kd = g[2];
#endif
}

static void push_event(uint8_t e)
{
    uint8_t h = cx.ev_head;
    uint8_t n = (uint8_t)((h + 1U) & 7U);
    if (n != cx.ev_tail)            /* drop if full: never block the flight loop */
    {
        cx.ev[h] = e;
        cx.ev_head = n;
    }
}

#if !AT_CH_IS_BUTTON
/* Switch position: 0 = low, 1 = mid, 2 = high */
static uint8_t sw_pos(const uint16_t rc[16])
{
    uint16_t v = rc[AT_CH_SWITCH - 1];
    if (v > SWITCH_HIGH) return 2;
    if (v > 600U)        return 1;
    return 0;
}
#endif

#if AT_CH_IS_BUTTON
/* Momentary button -> the same three positions a switch would give:
 *     0 = LOW  (autotune off, original gains)
 *     1 = MID  (tuned gains)
 *     2 = HIGH (run)
 *
 *   hold AT_BTN_HOLD_S       start a run                      -> HIGH
 *   any press during a run   abort, original gains back       -> LOW
 *   tap when not running     toggle tuned <-> original gains  -> MID / LOW
 *
 * Whether "pressed" reads high or low is learned from the first value seen
 * (the button is assumed released at power-up), so either radio setup works. */
static void button_update(const uint16_t rc[16], float dt)
{
    uint8_t hi = (uint8_t)(rc[AT_CH_SWITCH - 1] > SWITCH_HIGH);

    if (!cx.btn_init)
    {
        cx.btn_init = 1;
        cx.btn_idle_high = hi;
        cx.vmode = 0;
        return;
    }
    uint8_t pressed = (uint8_t)(hi != cx.btn_idle_high);

    if (cx.pending_start)              /* second half of "restart after DONE" */
    {
        cx.pending_start = 0;
        cx.vmode = 2;
    }

    if (pressed && !cx.btn_down)                       /* just pressed */
    {
        cx.btn_down = 1;
        cx.btn_t = 0.0f;
        cx.btn_used = 0;
        if (st.state >= AT_WAIT && st.state <= AT_CHECK)
        {
            cx.vmode = 0;                              /* abort right away */
            cx.btn_used = 1;
        }
    }
    else if (pressed && !cx.btn_used)                  /* still held */
    {
        cx.btn_t += dt;
        if (cx.btn_t >= AT_BTN_HOLD_S)
        {
            cx.btn_used = 1;
            if (st.state == AT_DONE || st.state == AT_FAILED)
            {
                cx.vmode = 0;                          /* clear the old result... */
                cx.pending_start = 1;                  /* ...then start next loop */
            }
            else
            {
                cx.vmode = 2;
            }
        }
    }
    else if (!pressed && cx.btn_down)                  /* released */
    {
        cx.btn_down = 0;
        if (!cx.btn_used)                              /* it was a short tap */
        {
            if (cx.vmode != 0)     cx.vmode = 0;       /* tuned -> original */
            else if (st.tuned_valid) cx.vmode = 1;     /* original -> tuned */
        }
    }
}
#endif

/* The switch position the rest of the module works with */
static uint8_t at_mode(const uint16_t rc[16])
{
#if AT_CH_IS_BUTTON
    (void)rc;
    return cx.vmode;
#else
    return sw_pos(rc);
#endif
}

/* Stick position as -1..1 */
static float stick(const uint16_t rc[16], int ch)
{
    float v = ((float)rc[ch - 1] - RC_MID) / RC_HALF_RANGE;
    return v;
}

/* Conditions that PAUSE a run (the pilot is busy): stick or throttle range */
static at_err_t soft_conditions(const uint16_t rc[16])
{
    float thr = ((float)rc[CH_THROTTLE - 1] - CRSF_MIN) / (CRSF_MAX - CRSF_MIN);

    if (thr < AT_THR_MIN || thr > AT_THR_MAX) return AT_ERR_THROTTLE;
    if (fabsf(stick(rc, CH_ROLL))  > AT_STICK_TOL ||
        fabsf(stick(rc, CH_PITCH)) > AT_STICK_TOL ||
        fabsf(stick(rc, CH_YAW))   > AT_STICK_TOL) return AT_ERR_STICKS;
    return AT_OK;
}

/* Conditions that ABORT a run: disarmed or tilted too far */
static at_err_t hard_conditions(const Control *c, float roll, float pitch)
{
    if (!c->armed) return AT_ERR_ARM;
    if (fabsf(roll) > AT_ANGLE_ABORT_RAD || fabsf(pitch) > AT_ANGLE_ABORT_RAD)
        return AT_ERR_ANGLE;
    return AT_OK;
}

/* Everything that must be fine before a run may start */
static at_err_t conditions(const Control *c, const uint16_t rc[16], float roll, float pitch)
{
    if (!c->armed) return AT_ERR_ARM;
    at_err_t e = soft_conditions(rc);
    if (e != AT_OK) return e;
    return hard_conditions(c, roll, pitch);
}

static uint8_t is_pausable(at_state_t s)
{
    return (uint8_t)(s == AT_NOISE || s == AT_RAMP || s == AT_MEASURE ||
                     s == AT_WARM2 || s == AT_MEAS2);
}

/* Abort a run: put the pilot's gains back and report why. */
static void fail(Control *c, at_err_t e)
{
    set_gains(c, cx.base);
    cx.override = 0;
    st.err   = e;
    st.state = AT_FAILED;
    st.progress = 0;
    push_event(EV_FAIL);
}

static void zero_acc(void) { memset(cx.acc, 0, sizeof(cx.acc)); }

static void reset_stats(void)
{
    cx.filt_init = 1;
    cx.y_prev = cx.y_hp = cx.u_prev = cx.u_hp = cx.d_f = 0.0f;
    cx.blk_t = cx.blk_y2 = cx.blk_u2 = 0.0f;
    cx.blk_n = 0;
}

/* Restart the test signal at the beginning of a period */
static void exc_reset_phase(void)
{
    for (int i = 0; i < NT; i++)
    {
        cx.z[i] = cmk(cosf(tone_phase[i]), sinf(tone_phase[i]));
    }
}

static void exc_setup(void)
{
    cx.Np = (uint32_t)(AT_PERIOD_S / cx.dt + 0.5f);
    for (int i = 0; i < NT; i++)
    {
        float th = TWO_PI_F * (float)tone_m[i] / (float)cx.Np;
        cx.W[i] = cmk(cosf(th), sinf(th));
    }
    exc_reset_phase();
    cx.ramp_len = (uint32_t)(AT_RAMP_S / cx.dt + 0.5f);
    cx.ramp_n   = 0;
    cx.settle_n = (uint32_t)(AT_SETTLE_S / cx.dt + 0.5f);
    cx.s_max  = AT_CMD_RMS_MAX / CMD_RMS_FACTOR;
    cx.s      = AT_CMD_RMS_MIN / CMD_RMS_FACTOR;
    cx.g      = powf(cx.s_max / cx.s, 1.0f / (float)cx.ramp_len);
    cx.frozen = 0;
    cx.frz_cnt = 0;
    cx.fade   = 1.0f;
}

/* ---- measuring windows -------------------------------------------------- */

static void zero_tmp(void) { memset(cx.tmp, 0, sizeof(cx.tmp)); cx.win_k = 0; }

/* Keep the rotating phasors at length 1 (rounding slowly changes it) */
static void renorm_phasors(void)
{
    for (int i = 0; i < NT; i++)
    {
        float m = sqrtf(cabs2(cx.z[i]));
        if (m > 0.0f) { cx.z[i].re /= m; cx.z[i].im /= m; }
    }
}

/* A full window was measured: add it to the even or odd bank */
static void commit_window(void)
{
    uint8_t b = (uint8_t)(cx.nwin & 1U);
    for (int i = 0; i < NT; i++)
    {
        cx.acc[b][i].ur += cx.tmp[i].ur;
        cx.acc[b][i].ui += cx.tmp[i].ui;
        cx.acc[b][i].yr += cx.tmp[i].yr;
        cx.acc[b][i].yi += cx.tmp[i].yi;
    }
    cx.nwin++;
    st.windows = cx.nwin;
    zero_tmp();
    renorm_phasors();
}

/* Ramp finished: hold the amplitude, settle, then measure windows */
static void start_measure(void)
{
    st.state       = AT_MEASURE;
    cx.frozen      = 1;
    cx.settle_left = cx.settle_n;
    cx.nwin        = 0;
    cx.need_win    = AT_ID_WINDOWS;
    st.windows     = 0;
    zero_acc();
    zero_tmp();
}

/* ---- pausing ------------------------------------------------------------ */

static void restart_listen(void)
{
    cx.t_phase = 0.0f;
    cx.dt_sum = 0.0f; cx.dt_cnt = 0; cx.dt_bad = 0; cx.dt = 0.0f;
    cx.noise_y2 = cx.noise_d2 = 0.0f; cx.noise_n = 0;
    reset_stats();
}

static void enter_pause(at_err_t why)
{
    cx.paused   = 1;
    cx.resume_t = 0.0f;
    zero_tmp();                         /* a half-measured window is dropped */
    if (st.state == AT_NOISE) restart_listen();
    st.paused    = 1;
    st.pause_why = why;
    if (st.pauses < 255U) st.pauses++;
    push_event(EV_PAUSE);
}

static void leave_pause(void)
{
    cx.paused = 0;
    st.paused = 0;
    cx.fade   = 0.0f;                   /* test signal fades back in          */
    if (st.state == AT_MEASURE || st.state == AT_MEAS2 || st.state == AT_WARM2)
        cx.settle_left = cx.settle_n;   /* and settles before the next window */
    push_event(EV_RESUME);
}

/* Do the motors have room for the test signal on top of what they do now? */
static uint8_t headroom_ok(const float motor[4])
{
    float peak = 3.1f * cx.s;           /* worst case of the test signal     */
    for (int m = 0; m < 4; m++)
    {
        if (motor[m] - peak < MOTOR_IDLE + AT_HEADROOM) return 0;
        if (motor[m] + peak > 1.0f - AT_HEADROOM)       return 0;
    }
    return 1;
}

/* ========================================================================= */
/* 4. FITTING                                                                 */
/* ========================================================================= */

/* Evaluate the model fit for a given tau. For each tau the best b (log-mean of
 * magnitude errors) and best delay T (closed-form least squares on phase) are
 * found analytically, so the search is one-dimensional.                       */
static void fit_eval(float tau, float *cost, float *T_out)
{
    float sum_lnb = 0.0f;

    /* magnitude: ln|G| = ln b - ln w - 0.5 ln(1+(w tau)^2)   -> solve ln b    */
    float lt[NT], at[NT];
    for (int i = 0; i < NT; i++)
    {
        float wt = cx.f_om[i] * tau;
        lt[i] = 0.5f * logf(1.0f + wt*wt);
        at[i] = atanf(wt);
        sum_lnb += cx.f_w[i] * (cx.f_lnm[i] + cx.f_lnom[i] + lt[i]);
    }
    float lnb = sum_lnb / cx.f_sumw;

    float c_mag = 0.0f, scc = 0.0f, scw = 0.0f, sww = 0.0f;
    for (int i = 0; i < NT; i++)
    {
        float rm = cx.f_lnm[i] + cx.f_lnom[i] + lt[i] - lnb;
        c_mag += cx.f_w[i] * rm * rm;

        /* phase: ph_i = -atan(w tau) - w T  =>  residual = ph_i + atan + w T  */
        float ci = cx.f_ph[i] + at[i];
        scc += cx.f_w[i] * ci * ci;
        scw += cx.f_w[i] * ci * cx.f_om[i];
        sww += cx.f_w[i] * cx.f_om[i] * cx.f_om[i];
    }
    float T = -scw / sww;
    if (T < 0.0f)   T = 0.0f;
    if (T > T_MAX)  T = T_MAX;
    float c_ph = scc + 2.0f*T*scw + T*T*sww;

    *cost  = c_mag + c_ph;
    *T_out = T;
}

/* Turn the accumulated correlations into a frequency response and clean it.
 * Returns an error code or AT_OK. */
/* Step A (sliced): turn the accumulated correlations of a few tones into
 * frequency-response points and judge how repeatable each one is.            */
static void fit_tones(int i0, int i1)
{
    for (int i = i0; i < i1 && i < NT; i++)
    {
        cf_t uA = cmk(cx.acc[0][i].ur, cx.acc[0][i].ui);
        cf_t yA = cmk(cx.acc[0][i].yr, cx.acc[0][i].yi);
        cf_t uB = cmk(cx.acc[1][i].ur, cx.acc[1][i].ui);
        cf_t yB = cmk(cx.acc[1][i].yr, cx.acc[1][i].yi);
        cf_t uS = cmk(uA.re + uB.re, uA.im + uB.im);
        cf_t yS = cmk(yA.re + yB.re, yA.im + yB.im);

        cf_t gA = cdiv(yA, uA), gB = cdiv(yB, uB), gS = cdiv(yS, uS);
        float mA = sqrtf(cabs2(gA)), mB = sqrtf(cabs2(gB)), mS = sqrtf(cabs2(gS));
        float dif = sqrtf(cabs2(cmk(gA.re - gB.re, gA.im - gB.im)));
        float den = 0.5f * (mA + mB) + 1e-12f;

        cx.f_erel[i]  = dif / den;
        cx.f_valid[i] = (uint8_t)((cabs2(uS) > 1e-8f) && (mS > 1e-9f) && (cx.f_erel[i] < 0.6f));

        cx.f_om[i]   = TWO_PI_F * (float)tone_m[i] / ((float)cx.Np * cx.dt);
        cx.f_lnom[i] = logf(cx.f_om[i]);
        cx.f_lnm[i]  = logf(mS + 1e-12f);
        cx.f_psi[i]  = atan2f(gS.im, gS.re);
        cx.f_w[i]    = cx.f_valid[i] ? 1.0f / (cx.f_erel[i]*cx.f_erel[i] + 0.0025f) : 0.0f;
    }
}

/* Step B: repeatability check, sign check and phase unwrap.                  */
static at_err_t fit_prepare(void)
{
    const float *e_rel = cx.f_erel;
    const float *psi   = cx.f_psi;
    const uint8_t *valid = cx.f_valid;
    int nvalid = 0;
    for (int i = 0; i < NT; i++) if (valid[i]) nvalid++;

    /* median repeatability over valid tones (insertion sort of up to 16) */
    float srt[NT]; int n = 0;
    for (int i = 0; i < NT; i++) if (valid[i]) srt[n++] = e_rel[i];
    for (int i = 1; i < n; i++)
    {
        float v = srt[i]; int j = i - 1;
        while (j >= 0 && srt[j] > v) { srt[j+1] = srt[j]; j--; }
        srt[j+1] = v;
    }
    float med = (n > 0) ? srt[n/2] : 9.9f;
    cx.model[cx.pass - 1].repeat = med;
    st.repeat_err  = med;
    st.valid_tones = (uint8_t)nvalid;
    st.fail_pass   = cx.pass;

    /* Windows disagree a bit (gusts, pilot corrections, vibration): measure
     * two more windows before judging, up to the maximum for this pass.     */
    uint8_t max_w = (cx.pass == 1) ? (uint8_t)AT_ID_WINDOWS_MAX : (uint8_t)AT_VERIFY_WINDOWS_MAX;
    if ((nvalid < 8 || med > AT_REPEAT_GOOD) && (uint8_t)(cx.nwin + 2U) <= max_w)
        return AT_ERR_NONE_YET;
    if (nvalid < 8 || med > AT_REPEAT_MAX) return AT_ERR_NOISY;

    /* Sign check + phase unwrap.
     * Physics: phase = -90 deg - atan(w tau) - w T, so d = psi + 90 deg lies in
     * about [-1.9, +0.3] rad for the low tones. If the response is inverted
     * (mixer sign wrong for this axis) d jumps by 180 deg and lands in
     * [+1.2, pi] or below -2.4. One noisy tone must not decide this, so the
     * six lowest tones vote, weighted by how repeatable each one was.         */
    float w_ok = 0.0f, w_inv = 0.0f;
    int ref = -1;
    for (int i = 0; i < 6; i++)
    {
        if (!valid[i]) continue;
        float d = wrap_pi(psi[i] + HALF_PI_F);
        if (d > 0.75f || d < -2.4f) w_inv += cx.f_w[i];
        else                        w_ok  += cx.f_w[i];
        if (ref < 0 || cx.f_w[i] > cx.f_w[ref]) ref = i;
    }
    if (ref < 0) return AT_ERR_NOISY;
    if (w_inv > w_ok) return AT_ERR_SIGN;

    /* Physics check on the low tones. A drone's rotation always lags the push
     * by 90 deg or more, and its response gets smaller as frequency rises.
     * A low tone that breaks either rule while the others agree was measured
     * wrongly (typically: firm gains + a gust swamp the test signal at very
     * low frequency), so it is left out instead of spoiling the whole fit.  */
    {
        uint8_t *vv = cx.f_valid;
        for (int i = 0; i < 6; i++)
        {
            if (!vv[i]) continue;
            float d = wrap_pi(psi[i] + HALF_PI_F);
            if (d > 0.75f || d < -2.4f) { vv[i] = 0; cx.f_w[i] = 0.0f; }
        }
        for (int i = 0; i < 6; i++)
        {
            if (!vv[i]) continue;
            for (int j = i + 1; j < NT; j++)
            {
                if (!vv[j]) continue;
                if (cx.f_lnm[i] < cx.f_lnm[j] - 0.22f) { vv[i] = 0; cx.f_w[i] = 0.0f; }  /* < 0.8x */
                break;
            }
        }
        if (ref >= 0 && !vv[ref])
        {
            ref = -1;
            for (int i = 0; i < 6; i++) if (vv[i] && (ref < 0 || cx.f_w[i] > cx.f_w[ref])) ref = i;
            if (ref < 0) return AT_ERR_NOISY;
        }
        nvalid = 0;
        for (int i = 0; i < NT; i++) if (vv[i]) nvalid++;
        st.valid_tones = (uint8_t)nvalid;
        if (nvalid < 8) return AT_ERR_NOISY;
    }

    /* unwrap outwards from the most reliable low tone */
    cx.f_ph[ref] = wrap_pi(psi[ref] + HALF_PI_F);
    float prev = cx.f_ph[ref];
    for (int i = ref + 1; i < NT; i++)
    {
        if (!valid[i]) { cx.f_ph[i] = 0.0f; continue; }
        cx.f_ph[i] = prev + wrap_pi(psi[i] + HALF_PI_F - prev);
        prev = cx.f_ph[i];
    }
    prev = cx.f_ph[ref];
    for (int i = ref - 1; i >= 0; i--)
    {
        if (!valid[i]) { cx.f_ph[i] = 0.0f; continue; }
        cx.f_ph[i] = prev + wrap_pi(psi[i] + HALF_PI_F - prev);
        prev = cx.f_ph[i];
    }
    cx.f_sumw = 0.0f;
    for (int i = 0; i < NT; i++) if (valid[i]) cx.f_sumw += cx.f_w[i];
    return AT_OK;
}

/* |L(jw)| = |G(jw) C(jw)| for a model and gains, with pid.c's exact PID   */
static float loop_gain_at(const model_t *m, const float g[3], float w)
{
    const float dt = cx.dt;
    cf_t G  = cdiv(cmk(m->b * cosf(w * m->T), -m->b * sinf(w * m->T)), cmk(-w*w*m->tau, w));
    float th = w * dt, sh = sinf(0.5f * th);
    cf_t q  = cmk(2.0f*sh*sh, sinf(th));
    cf_t zi = cmk(cosf(th), -sinf(th));
    cf_t Ii = cdiv(cmk(dt, 0.0f), q);
    float alpha = dt / (cx.d_tau + dt);
    cf_t p  = cmk(1.0f - (1.0f - alpha)*zi.re, -(1.0f - alpha)*zi.im);
    cf_t dd = cdiv(q, p);
    cf_t Dd = cmk(dd.re * alpha / dt, dd.im * alpha / dt);
    cf_t C  = cmk(g[0] + g[1]*Ii.re + g[2]*Dd.re, g[1]*Ii.im + g[2]*Dd.im);
    return sqrtf(cabs2(cmul(G, C)));
}

static float fit_tau_coarse(int j)
{
    return TAU_MIN * powf(TAU_MAX / TAU_MIN, (float)j / (float)(NCOARSE - 1));
}

/* Time-sliced fitting. Returns 1 when finished (result in model[pass-1]). */
static uint8_t fit_step(at_err_t *err)
{
    *err = AT_OK;
    model_t *m = &cx.model[cx.pass - 1];

    if (cx.stage == 0)
    {
        if (cx.f_tone == 0) { cx.f_refit = 0; cx.f_fin = 0; }
        if (cx.f_tone < NT)
        {
            fit_tones(cx.f_tone, cx.f_tone + cx.tpc);
            cx.f_tone += cx.tpc;
            return 0;
        }
        at_err_t e = fit_prepare();
        if (e != AT_OK) { *err = e; return 1; }
        cx.f_best_cost = 1e30f;
        cx.f_best_tau  = TAU_MIN;
        cx.f_edge = 0;
        cx.stage = 1;
        return 0;
    }

    uint16_t coarse_calls = (uint16_t)(NCOARSE / cx.rpc);
    uint16_t fine_calls   = (uint16_t)(NFINE   / cx.rpc);

    if (cx.stage <= coarse_calls)
    {
        int j0 = (int)(cx.stage - 1) * cx.rpc;
        for (int j = j0; j < j0 + cx.rpc; j++)
        {
            float tau = fit_tau_coarse(j), cost, T;
            fit_eval(tau, &cost, &T);
            if (cost < cx.f_best_cost)
            {
                cx.f_best_cost = cost;
                cx.f_best_tau  = tau;
                cx.f_edge = (j == 0 || j == NCOARSE - 1);
            }
        }
        cx.stage++;
        if (cx.stage == coarse_calls + 1)
        {
            /* centre of the fine search = best coarse tau */
            cx.f_centre = cx.f_best_tau;
        }
        return 0;
    }

    if (cx.stage <= coarse_calls + fine_calls)
    {
        int j0 = (int)(cx.stage - coarse_calls - 1) * cx.rpc;
        float centre = cx.f_centre;
        for (int j = j0; j < j0 + cx.rpc; j++)
        {
            /* +-15 % around the coarse optimum */
            float tau = centre * powf(1.15f * 1.15f, (float)j / (float)(NFINE - 1) - 0.5f);
            float cost, T;
            fit_eval(tau, &cost, &T);
            if (cost < cx.f_best_cost)
            {
                cx.f_best_cost = cost;
                cx.f_best_tau  = tau;
            }
        }
        cx.stage++;
        if (cx.stage <= coarse_calls + fine_calls) return 0;
    }

    /* Finish, in slices:
     *   1. recompute b and T at the winning tau
     *   2. (first fit only) check the loop gain at each tone, a few per call
     *   3. if tones were dropped, search again with the rest; else judge    */
    if (!cx.f_fin)
    {
        float cost, T;
        fit_eval(cx.f_best_tau, &cost, &T);

        float sum = 0.0f;
        for (int i = 0; i < NT; i++)
        {
            float wt = cx.f_om[i] * cx.f_best_tau;
            sum += cx.f_w[i] * (cx.f_lnm[i] + cx.f_lnom[i] + 0.5f*logf(1.0f + wt*wt));
        }
        m->b   = expf(sum / cx.f_sumw);
        m->tau = cx.f_best_tau;
        m->T   = T;
        m->err = sqrtf(cost / cx.f_sumw);
        m->valid = 1;
        cx.f_fin  = 1;
        cx.f_lchk = 0;
        cx.f_drop = 0;
        return 0;
    }

    /* Where the loop gain |L| was high, the controller cancelled most of the
     * test signal and gusts dominate the measurement (typically the lowest
     * tones, more so with firm gains). Drop those tones once and fit again. */
    if (!cx.f_refit && cx.f_lchk < NT)
    {
        int i1 = cx.f_lchk + cx.tpc;
        if (i1 > NT) i1 = NT;
        for (int i = cx.f_lchk; i < i1; i++)
        {
            if (cx.f_valid[i] && loop_gain_at(m, cx.cur, cx.f_om[i]) > AT_LOOP_GAIN_MAX)
            {
                cx.f_valid[i] = 0; cx.f_w[i] = 0.0f; cx.f_drop++;
            }
        }
        cx.f_lchk = (uint8_t)i1;
        return 0;
    }
    if (!cx.f_refit && cx.f_drop)
    {
        int nv = 0;
        cx.f_sumw = 0.0f;
        for (int i = 0; i < NT; i++) if (cx.f_valid[i]) { nv++; cx.f_sumw += cx.f_w[i]; }
        st.valid_tones = (uint8_t)nv;
        if (nv < 8) { *err = AT_ERR_NOISY; return 1; }
        cx.f_refit     = 1;
        cx.f_fin       = 0;
        cx.stage       = 1;
        cx.f_best_cost = 1e30f;
        cx.f_best_tau  = TAU_MIN;
        cx.f_edge      = 0;
        return 0;
    }

    if (cx.f_edge || m->err > AT_FIT_RMS_MAX) { *err = AT_ERR_FIT; return 1; }
    if (m->b < B_MIN || m->b > B_MAX)         { *err = AT_ERR_FIT; return 1; }
    return 1;
}

/* ========================================================================= */
/* 5. DESIGN                                                                  */
/* ========================================================================= */

/* Build the frequency grid for one model, DSG_PTS_PER_CALL points at a time.
 * Precomputes everything that does not depend on the gains.                   */
static uint8_t grid_step(const model_t *m)
{
    const float dt = cx.dt;

    float w_lo = 1.5f;
    float w_hi = 0.95f * PI_F / dt;
    float ratio = powf(w_hi / w_lo, 1.0f / (float)(NW - 1));

    int j0 = (int)cx.stage * cx.gpc;
    int j1 = j0 + cx.gpc;
    if (j1 > NW) j1 = NW;

    /* D-filter coefficient comes from the actual PID so the model matches   */
    float alpha = dt / (cx.d_tau + dt);

    for (int j = j0; j < j1; j++)
    {
        float w = w_lo * powf(ratio, (float)j);
        cx.om[j] = w;

        /* G(jw) = b e^{-jwT} / (jw (1 + jw tau)) = b e^{-jwT} / (-w^2 tau + jw) */
        float cT = cosf(w * m->T), sT = sinf(w * m->T);
        cf_t num = cmk(m->b * cT, -m->b * sT);
        cf_t den = cmk(-w*w*m->tau, w);
        cx.G[j] = cdiv(num, den);

        /* z^-1 = e^{-j w dt}; q = 1 - z^-1 = (2 sin^2(th/2), sin th)         */
        float th = w * dt;
        float sh = sinf(0.5f * th);
        cf_t q = cmk(2.0f*sh*sh, sinf(th));
        cf_t zi = cmk(cosf(th), -sinf(th));

        /* I term: dt / (1 - z^-1) */
        cx.Ii[j] = cdiv(cmk(dt, 0.0f), q);

        /* D term: alpha*q / (dt*(1 - (1-alpha) z^-1)) */
        cf_t p = cmk(1.0f - (1.0f - alpha)*zi.re, -(1.0f - alpha)*zi.im);
        cf_t dd = cdiv(q, p);
        cx.Dd[j] = cmk(dd.re * alpha / dt, dd.im * alpha / dt);
    }
    cx.stage++;
    return (uint8_t)(j1 >= NW);
}

/* Evaluate one candidate (peak sensitivity Ms, closed-loop peak Mt, crossover,
 * phase margin) over the frequency grid, EVAL_PTS_PER_CALL points per call.
 * eval_begin() once, then eval_chunk() until it returns 1, then eval_result(). */
static void eval_begin(float kp, float ki, float kd)
{
    cx.cand.kp = kp; cx.cand.ki = ki; cx.cand.kd = kd;
    cx.cand.s2max = 0.0f; cx.cand.t2max = 0.0f;
    cx.cand.wc = 0.0f; cx.cand.lre = 0.0f; cx.cand.lim = 0.0f; cx.cand.l2prev = 0.0f;
    cx.cand.j = 0;
}

static uint8_t eval_chunk(void)
{
    int j1 = cx.cand.j + cx.epc;
    if (j1 > NW) j1 = NW;

    for (int j = cx.cand.j; j < j1; j++)
    {
        cf_t C = cmk(cx.cand.kp + cx.cand.ki*cx.Ii[j].re + cx.cand.kd*cx.Dd[j].re,
                                cx.cand.ki*cx.Ii[j].im + cx.cand.kd*cx.Dd[j].im);
        cf_t L = cmul(cx.G[j], C);
        float mag2 = (1.0f + L.re)*(1.0f + L.re) + L.im*L.im;
        if (mag2 < 1e-12f) mag2 = 1e-12f;
        float s2 = 1.0f / mag2;
        if (s2 > cx.cand.s2max) cx.cand.s2max = s2;
        float l2 = cabs2(L);
        float t2 = l2 * s2;                        /* |L/(1+L)|^2 */
        if (t2 > cx.cand.t2max) cx.cand.t2max = t2;
        if (l2 >= 1.0f)
        {
            cx.cand.wc = cx.om[j]; cx.cand.lre = L.re; cx.cand.lim = L.im;
        }
        else if (j > 0 && cx.cand.l2prev >= 1.0f)
        {
            /* |L| crossed 1 between j-1 and j: interpolate on log scales so the
             * score changes smoothly with the gains (no grid ties)            */
            float a = logf(cx.cand.l2prev), b = logf(l2 + 1e-30f);
            float f = a / (a - b);
            cx.cand.wc = cx.om[j-1] * powf(cx.om[j] / cx.om[j-1], f);
        }
        cx.cand.l2prev = l2;
    }
    cx.cand.j = (uint8_t)j1;
    return (uint8_t)(j1 >= NW);
}

static void eval_result(float *ms, float *mt, float *wgc, float *pm)
{
    *ms  = sqrtf(cx.cand.s2max);
    *mt  = sqrtf(cx.cand.t2max);
    *wgc = cx.cand.wc;
    float p = PI_F + atan2f(cx.cand.lim, cx.cand.lre);
    if (p > PI_F) p -= TWO_PI_F;
    *pm = p;
}

/* Search all controller shapes, one slice of work per call.
 * For each shape Kp is raised in coarse steps until a limit is broken, then
 * from the last good value in fine steps. The last good Kp is that shape's
 * best; the shape with the highest crossover (bandwidth) wins.               */
static uint8_t search_step(const model_t *m)
{
    if (cx.d_shape >= NSHAPE) return 1;

    if (!cx.d_busy)
    {
        /* start evaluating the next candidate */
        if (cx.d_kp <= 0.0f)
        {
            cx.d_kp = 5.0f / m->b;              /* start at ~5 rad/s bandwidth */
            cx.d_kp_good = 0.0f;
            cx.d_fine = 0;
        }
        float kp = cx.d_kp;
        cx.d_kd = kp * shape_kd[cx.d_shape] * m->tau;
        cx.d_ki = kp * (kp * m->b) / AT_KI_RATIO;
        cx.d_noise = sqrtf((kp*cx.sig_y)*(kp*cx.sig_y) + (cx.d_kd*cx.sig_d)*(cx.d_kd*cx.sig_d));
        eval_begin(kp, cx.d_ki, cx.d_kd);
        cx.d_busy = 1;
        return 0;
    }

    if (!eval_chunk()) return 0;
    cx.d_busy = 0;

    float ms, mt, wgc, pm;
    eval_result(&ms, &mt, &wgc, &pm);
    float kp = cx.d_kp;

    uint8_t ok = (ms <= AT_MS_TARGET) && (mt <= AT_MT_TARGET) &&
                 (cx.d_noise <= AT_NOISE_U_MAX) &&
                 (kp <= AT_KP_MAX) && (pm > 0.35f);

    if (ok)
    {
        if (wgc > cx.d_best_score)
        {
            cx.d_best_score = wgc;
            cx.d_best[0] = kp; cx.d_best[1] = cx.d_ki; cx.d_best[2] = cx.d_kd;
            cx.d_best_ms = ms; cx.d_best_pm = pm; cx.d_best_noise = cx.d_noise;
            cx.d_have = 1;
        }
        cx.d_kp_good = kp;
        cx.d_kp = kp * (cx.d_fine ? KP_FINE : KP_COARSE);
    }
    else if (!cx.d_fine && cx.d_kp_good > 0.0f)
    {
        /* overshot the limit with a coarse step: go back and creep up */
        cx.d_fine = 1;
        cx.d_kp = cx.d_kp_good * KP_FINE;
    }
    else
    {
        cx.d_shape++;                           /* next shape */
        cx.d_kp = 0.0f;
    }
    return (cx.d_shape >= NSHAPE);
}

/* ========================================================================= */
/* 6. STATE MACHINE                                                           */
/* ========================================================================= */

static void begin_run(Control *c)
{
    get_gains(c, cx.base);
    cx.d_tau = axis_pid(c)->d_tau;
    cx.tuned_applied = 0;
    for (int i = 0; i < 3; i++) cx.cur[i] = cx.base[i];
    st.base_kp = cx.base[0]; st.base_ki = cx.base[1]; st.base_kd = cx.base[2];
    cx.override = 1;
    cx.pass = 1;
    st.fail_has_model = 0;
    st.fail_lag_edge = 0;
    st.valid_tones = 0;
    st.repeat_err = 0.0f;
    cx.t_phase = 0.0f;
    cx.dt_sum = 0.0f; cx.dt_cnt = 0; cx.dt_bad = 0; cx.dt = 0.0f;
    cx.noise_y2 = cx.noise_d2 = 0.0f; cx.noise_n = 0;
    cx.model[0].valid = cx.model[1].valid = 0;
    cx.paused = 0; cx.resume_t = 0.0f; cx.run_t = 0.0f;
    cx.s = 0.0f; cx.fade = 1.0f; cx.nwin = 0; cx.need_win = AT_ID_WINDOWS;
    cx.settle_left = 0; zero_tmp();
    cx.rpc = FIT_ROWS_PER_CALL; cx.tpc = FIT_TONES_PER_CALL;
    cx.gpc = DSG_PTS_PER_CALL;  cx.epc = EVAL_PTS_PER_CALL;
    st.paused = 0; st.pauses = 0; st.pause_why = AT_OK; st.windows = 0;
    reset_stats();
    st.state = AT_NOISE;
    st.err = AT_OK;
    push_event(EV_START);
}

/* Per-sample test-signal injection + correlation. Returns an error or OK.
 * Called in RAMP / MEASURE / WARM2 / MEAS2.                                   */
static at_err_t excite(float y, float motor[4], uint8_t accumulate, float *u_out)
{
    /* 1. test signal for this sample */
    float e = 0.0f;
    for (int i = 0; i < NT; i++) e += tone_amp[i] * cx.z[i].re;
    e *= cx.s * cx.fade;

    /* 2. motors must keep room above idle and below full */
    for (int m = 0; m < 4; m++)
    {
        float v = motor[m] + mix_sign[AT_AXIS][m] * e;
        if (v < MOTOR_IDLE + AT_HEADROOM || v > 1.0f - AT_HEADROOM)
            return AT_ERR_SATURATION;
    }
    for (int m = 0; m < 4; m++) motor[m] += mix_sign[AT_AXIS][m] * e;

    /* 3. what the airframe actually received on this axis */
    float u = 0.0f;
    for (int m = 0; m < 4; m++) u += mix_sign[AT_AXIS][m] * motor[m];
    u *= 0.25f;
    *u_out = u;

    /* 4. correlate with each tone's phasor (this is a single-bin DFT) */
    if (accumulate)
    {
        for (int i = 0; i < NT; i++)
        {
            /* conj(z): (re, -im) */
            cx.tmp[i].ur += u * cx.z[i].re;
            cx.tmp[i].ui -= u * cx.z[i].im;
            cx.tmp[i].yr += y * cx.z[i].re;
            cx.tmp[i].yi -= y * cx.z[i].im;
        }
    }

    /* 5. advance the phasors */
    for (int i = 0; i < NT; i++) cx.z[i] = cmul(cx.z[i], cx.W[i]);
    if (!cx.frozen && cx.s < cx.s_max) cx.s *= cx.g;
    if (cx.s > cx.s_max) cx.s = cx.s_max;
    return AT_OK;
}

/* fraction of the windows needed in this pass that are done (0..1) */
static float win_frac(void)
{
    if (cx.need_win == 0U || cx.Np == 0U) return 0.0f;
    float f = ((float)cx.nwin + (float)cx.win_k / (float)cx.Np) / (float)cx.need_win;
    return (f > 1.0f) ? 1.0f : f;
}

static uint8_t progress_for(at_state_t s)
{
    switch (s)
    {
        case AT_NOISE:   return 3;
        case AT_RAMP:    return (uint8_t)(5U + (cx.ramp_len ? (10U * (cx.ramp_n < cx.ramp_len ? cx.ramp_n : cx.ramp_len)) / cx.ramp_len : 0U));
        case AT_MEASURE: return (uint8_t)(15.0f + 30.0f * win_frac());
        case AT_FIT:     return 46;
        case AT_DESIGN:  return 50;
        case AT_APPLY:   return 55;
        case AT_WARM2:   return 58;
        case AT_MEAS2:   return (uint8_t)(60.0f + 35.0f * win_frac());
        case AT_CHECK:   return 96;
        case AT_DONE:    return 100;
        default:         return 0;
    }
}

void autotune_post(Control *c, const uint16_t rc[16], const float rate_rad[3],
                   float roll_rad, float pitch_rad, float dt, float motor[4])
{
    uint32_t now = AT_NOW_MS();
    float    y = rate_rad[AT_AXIS];

    if (!(dt > 0.0f)) return;

#if AT_CH_IS_BUTTON
    button_update(rc, dt);
#endif
    uint8_t  mode = at_mode(rc);

    /* ------------------------------------------------------------------ */
    /* Switch handling and the states that need no measurements            */
    /* ------------------------------------------------------------------ */
    if (mode == 0) cx.seen_low = 1;

    /* Anything other than HIGH cancels a run that is waiting or in progress */
    if (mode != 2 && st.state >= AT_WAIT && st.state <= AT_CHECK)
    {
        if (cx.override)
        {
            set_gains(c, cx.base);
            cx.override = 0;
            push_event(EV_CANCEL);
        }
        st.state = AT_IDLE;
        st.progress = 0;
        cx.last_ms = now;
        return;
    }

    /* LOW also clears a finished/failed result so the next HIGH starts afresh */
    if (mode == 0 && (st.state == AT_DONE || st.state == AT_FAILED))
    {
        st.state = AT_IDLE;
        st.progress = 0;
    }

    if (st.state == AT_IDLE)
    {
        if (mode == 2 && cx.seen_low)
        {
            st.state = AT_WAIT;
            cx.ready_t = 0.0f;
            st.err = AT_ERR_NONE_YET;
        }
        cx.last_ms = now;
        return;
    }

    if (st.state == AT_DONE || st.state == AT_FAILED)
    {
        cx.last_ms = now;
        return;                      /* wait for the switch to go LOW */
    }

    if (st.state == AT_WAIT)
    {
        at_err_t e = conditions(c, rc, roll_rad, pitch_rad);
        if (e == AT_OK)
        {
            cx.ready_t += dt;
            if (cx.ready_t >= AT_READY_S) begin_run(c);
        }
        else
        {
            if (st.err != e) { st.err = e; push_event(EV_WAIT); }
            cx.ready_t = 0.0f;
        }
        cx.last_ms = now;
        return;
    }

    /* ------------------------------------------------------------------ */
    /* From here on a run is active                                        */
    /* ------------------------------------------------------------------ */
    if ((now - cx.last_ms) > GAP_MS) { cx.last_ms = now; fail(c, AT_ERR_GAP); return; }
    cx.last_ms = now;

    /* Hard limits always abort: disarmed, or tilted past 30 degrees */
    { at_err_t e = hard_conditions(c, roll_rad, pitch_rad); if (e != AT_OK) { fail(c, e); return; } }

    cx.run_t += dt;
    if (cx.run_t > AT_TIMEOUT_S) { fail(c, AT_ERR_TIMEOUT); return; }

    /* Soft limits (stick past AT_STICK_TOL, throttle out of range) PAUSE the
     * measuring instead of aborting it. While the maths runs (fit, design,
     * check) there is no test signal, so nothing needs to pause.           */
    uint8_t  pausable = is_pausable(st.state);
    at_err_t soft     = soft_conditions(rc);
    if (pausable && !cx.paused && soft != AT_OK) enter_pause(soft);

    /* timing bookkeeping */
    if (cx.dt > 0.0f)
    {
        if (dt < 0.6f*cx.dt || dt > 1.6f*cx.dt) cx.dt_bad++;
    }

    /* high-passed gyro and the D-filter output (to measure real noise) */
    if (cx.filt_init) { cx.y_prev = y; cx.y_hp = 0.0f; cx.d_f = 0.0f; }
    {
        float a = 1.0f / (1.0f + TWO_PI_F * HP_HZ * dt);
        cx.y_hp   = a * (cx.y_hp + y - cx.y_prev);
        float d_raw = -(y - cx.y_prev) / dt;
        float al = dt / (cx.d_tau + dt);
        cx.d_f += al * (d_raw - cx.d_f);
        cx.y_prev = y;
    }

    float u = 0.0f;
    {
        /* u as the mixer produced it (before any test signal) */
        for (int m = 0; m < 4; m++) u += mix_sign[AT_AXIS][m] * motor[m];
        u *= 0.25f;
    }
    if (cx.filt_init) { cx.u_prev = u; cx.u_hp = 0.0f; cx.filt_init = 0; }

    /* Paused: no test signal. Continue once the sticks/throttle are back in
     * range and the motors have room for the test signal again.            */
    if (cx.paused)
    {
        if (!pausable)
        {
            leave_pause();
        }
        else if (soft == AT_OK && headroom_ok(motor))
        {
            cx.resume_t += dt;
            if (cx.resume_t >= AT_RESUME_S) leave_pause();
        }
        else
        {
            cx.resume_t = 0.0f;
        }
    }
    else switch (st.state)
    {
    /* ---------------------------------------------------------------- */
    case AT_NOISE:
    {
        cx.t_phase += dt;
        cx.dt_sum  += dt; cx.dt_cnt++;
        if (cx.dt_cnt == 20U) cx.dt = cx.dt_sum / 20.0f;   /* provisional */
        if (cx.dt_cnt > 20U)
        {
            cx.noise_y2 += cx.y_hp * cx.y_hp;
            cx.noise_d2 += cx.d_f  * cx.d_f;
            cx.noise_n++;
        }
        if (cx.t_phase >= AT_NOISE_S)
        {
            float dtm = cx.dt_sum / (float)cx.dt_cnt;
            float hz  = 1.0f / dtm;
            if (hz < LOOP_HZ_MIN || hz > LOOP_HZ_MAX) { fail(c, AT_ERR_RATE); return; }
            if ((float)cx.dt_bad > 0.02f * (float)cx.dt_cnt) { fail(c, AT_ERR_TIMING); return; }

            cx.dt    = dtm;
            cx.sig_y = sqrtf(cx.noise_y2 / (float)cx.noise_n);
            cx.sig_d = sqrtf(cx.noise_d2 / (float)cx.noise_n);
            st.loop_hz = hz;
            st.noise_rate_rms = cx.sig_y;
            if (cx.sig_y > 0.4f)
            {
                /* moving a lot while listening: listen again (timeout covers it) */
                restart_listen();
                push_event(EV_RELISTEN);
                break;
            }

            /* a slower loop has more time per call: do more maths per call */
            if (hz < 600.0f)
            {
                cx.rpc = 2U * FIT_ROWS_PER_CALL; cx.tpc = 2U * FIT_TONES_PER_CALL;
                cx.gpc = 2U * DSG_PTS_PER_CALL;  cx.epc = 2U * EVAL_PTS_PER_CALL;
            }

            exc_setup();
            cx.dt_bad = 0; cx.dt_cnt = 0;
            reset_stats();
            st.state = AT_RAMP;
            push_event(EV_NOISE);
        }
        break;
    }

    /* ---------------------------------------------------------------- */
    case AT_RAMP:
    case AT_MEASURE:
    case AT_WARM2:
    case AT_MEAS2:
    {
        if (cx.fade < 1.0f)
        {
            cx.fade += dt / AT_FADE_S;
            if (cx.fade > 1.0f) cx.fade = 1.0f;
        }
        uint8_t measuring = (uint8_t)(st.state == AT_MEASURE || st.state == AT_MEAS2);
        uint8_t acc       = (uint8_t)(measuring && cx.settle_left == 0U);
        float u_inj;
        at_err_t e = excite(y, motor, acc, &u_inj);
        if (e != AT_OK) { enter_pause(e); break; }     /* a motor at its limit */
        u = u_inj;
        cx.dt_cnt++;

        if (cx.settle_left > 0U)
        {
            cx.settle_left--;
        }
        else if (acc && ++cx.win_k >= cx.Np)
        {
            commit_window();
            if (cx.nwin >= cx.need_win)
            {
                if ((float)cx.dt_bad > 0.02f * (float)cx.dt_cnt) { fail(c, AT_ERR_TIMING); return; }
                st.state  = AT_FIT;
                cx.stage  = 0;
                cx.f_tone = 0;
            }
        }
        if (st.state == AT_WARM2 && cx.settle_left == 0U) st.state = AT_MEAS2;

        if (st.state == AT_RAMP)
        {
            cx.ramp_n++;
            if (cx.frozen || cx.s >= 0.999f * cx.s_max || cx.ramp_n > 3U * cx.ramp_len)
                start_measure();
        }
        break;
    }

    /* ---------------------------------------------------------------- */
    case AT_FIT:
    {
        at_err_t e;
        if (fit_step(&e))
        {
            model_t *m = &cx.model[cx.pass - 1];
            if (e == AT_ERR_NONE_YET)
            {
                /* windows disagree a bit: measure two more, keep what we have */
                cx.need_win    = (uint8_t)(cx.nwin + 2U);
                st.state       = (cx.pass == 1) ? AT_MEASURE : AT_MEAS2;
                cx.fade        = 0.0f;
                cx.settle_left = cx.settle_n;
                zero_tmp();
                push_event(EV_MORE);
                break;
            }
            if (e != AT_OK)
            {
                if (e == AT_ERR_FIT)
                {
                    st.model_b        = m->b;
                    st.model_tau_ms   = 1000.0f * m->tau;
                    st.model_delay_ms = 1000.0f * m->T;
                    st.fit_error      = m->err;
                    st.fail_lag_edge  = cx.f_edge;
                    st.fail_has_model = 1;
                }
                fail(c, e);
                return;
            }
            if (cx.pass == 1)
            {
                st.model_b = m->b;
                st.model_tau_ms = 1000.0f * m->tau;
                st.model_delay_ms = 1000.0f * m->T;
                st.fit_error = m->err;
                push_event(EV_FIT1);
                st.state = AT_DESIGN;
                cx.stage = 0;
                cx.d_shape = 0; cx.d_kp = 0.0f; cx.d_have = 0; cx.d_busy = 0; cx.d_best_score = 0.0f;
            }
            else
            {
                st.state = AT_CHECK;
                cx.stage = 0;
                push_event(EV_FIT2);
            }
        }
        break;
    }

    /* ---------------------------------------------------------------- */
    case AT_DESIGN:
    {
        uint16_t grid_calls = (uint16_t)((NW + cx.gpc - 1) / cx.gpc);
        if (cx.stage < grid_calls)
        {
            grid_step(&cx.model[0]);
        }
        else if (search_step(&cx.model[0]))
        {
            if (!cx.d_have) { fail(c, AT_ERR_DESIGN); return; }
            for (int i = 0; i < 3; i++) cx.tuned[i] = cx.d_best[i];
            st.kp = cx.tuned[0]; st.ki = cx.tuned[1]; st.kd = cx.tuned[2];
            st.pred_crossover_hz = cx.d_best_score / TWO_PI_F;
            st.pred_ms = cx.d_best_ms;
            st.pred_pm_deg = cx.d_best_pm * 57.2957795f;
            st.pred_noise_u = cx.d_best_noise;
            push_event(EV_DESIGN);
            cx.t_phase = 0.0f;
            st.state = AT_APPLY;
        }
        break;
    }

    /* ---------------------------------------------------------------- */
    case AT_APPLY:
    {
        cx.t_phase += dt;
        float f = cx.t_phase / APPLY_S;
        if (f > 1.0f) f = 1.0f;
        for (int i = 0; i < 3; i++) cx.cur[i] = cx.base[i] + f * (cx.tuned[i] - cx.base[i]);
        if (f >= 1.0f)
        {
            cx.pass = 2;
            cx.dt_cnt = 0; cx.dt_bad = 0;
            cx.nwin = 0; cx.need_win = AT_VERIFY_WINDOWS; st.windows = 0;
            zero_acc();
            zero_tmp();
            cx.fade = 0.0f;
            cx.settle_left = cx.settle_n;
            st.state = AT_WARM2;
        }
        break;
    }

    /* ---------------------------------------------------------------- */
    case AT_CHECK:
    {
        uint16_t grid_calls = (uint16_t)((NW + cx.gpc - 1) / cx.gpc);
        if (cx.stage < grid_calls)
        {
            grid_step(&cx.model[1]);
            if (cx.stage == grid_calls) eval_begin(cx.tuned[0], cx.tuned[1], cx.tuned[2]);
        }
        else if (eval_chunk())
        {
            float ms, mt, wgc, pm;
            eval_result(&ms, &mt, &wgc, &pm);
            (void)mt; (void)wgc; (void)pm;
            st.verify_ms = ms;

            float ratio = logf(cx.model[1].b / cx.model[0].b);
            if (ms > AT_VERIFY_MS_MAX || fabsf(ratio) > 0.5f) { fail(c, AT_ERR_VERIFY); return; }

            cx.override = 0;
            st.tuned_valid = 1;
            st.state = AT_DONE;
            push_event(EV_DONE);
            set_gains(c, cx.tuned);
            cx.tuned_applied = 1;
        }
        break;
    }

    default:
        break;
    }

    /* ------------------------------------------------------------------ */
    /* Safety statistics, every sample, every active state                 */
    /* ------------------------------------------------------------------ */
    {
        float a = 1.0f / (1.0f + TWO_PI_F * HP_HZ * dt);
        cx.u_hp   = a * (cx.u_hp + u - cx.u_prev);
        cx.u_prev = u;
        cx.blk_y2 += cx.y_hp * cx.y_hp;
        cx.blk_u2 += cx.u_hp * cx.u_hp;
        cx.blk_n++;
        cx.blk_t += dt;
    }
    if (cx.blk_t >= BLOCK_S && st.state >= AT_NOISE && st.state <= AT_CHECK)
    {
        float y2 = cx.blk_y2 / (float)cx.blk_n;
        float u2 = cx.blk_u2 / (float)cx.blk_n;

        if ((!cx.paused || cx.pass == 2) &&
            (y2 > AT_RATE_RMS_ABORT * AT_RATE_RMS_ABORT ||
             u2 > AT_CMD_RMS_ABORT  * AT_CMD_RMS_ABORT))
        {
            fail(c, AT_ERR_OSCILLATION);
            return;
        }

        /* Stop raising the test signal once the drone clearly responds.
         * "Clearly" = above the target AND well above the gyro noise, in 3
         * blocks in a row (0.75 s). One gusty or noisy block must not stop the
         * ramp early: a too-small test signal gives unusable measurements.   */
        /* (not while paused, and only once the signal is big enough to be
         *  useful: pilot corrections must not stop the ramp too early)      */
        if (st.state == AT_RAMP && !cx.frozen && !cx.paused && cx.s >= 0.35f * cx.s_max)
        {
            float excess = y2 - cx.sig_y * cx.sig_y;
            float need   = AT_RATE_RMS_TARGET * AT_RATE_RMS_TARGET;
            if (need < 0.5f * cx.sig_y * cx.sig_y) need = 0.5f * cx.sig_y * cx.sig_y;
            if (excess > need)
            {
                if (++cx.frz_cnt >= 3U) cx.frozen = 1;
            }
            else
            {
                cx.frz_cnt = 0;
            }
        }
        cx.blk_t = 0.0f; cx.blk_y2 = 0.0f; cx.blk_u2 = 0.0f; cx.blk_n = 0;
    }

    st.progress = progress_for(st.state);
}

/* ========================================================================= */
/* 7. PUBLIC API                                                              */
/* ========================================================================= */

void autotune_init(Control *c)
{
    (void)c;
    memset(&cx, 0, sizeof(cx));
    memset(&st, 0, sizeof(st));
    st.state = AT_IDLE;
}

void autotune_pre(Control *c, const uint16_t rc[16])
{
    if (cx.override)
    {
        /* During a run we own the gains (tune_pid() just overwrote one of them) */
        set_gains(c, cx.cur);
        return;
    }

    uint8_t mode = at_mode(rc);
    uint8_t want_tuned = st.tuned_valid && (mode == 1 || (mode == 2 && st.state == AT_DONE));

    if (want_tuned)
    {
        set_gains(c, cx.tuned);
        cx.tuned_applied = 1;
    }
    else if (cx.tuned_applied)
    {
        /* switch left the tuned position: give the pilot's gains back */
        set_gains(c, cx.base);
        cx.tuned_applied = 0;
    }
}

const at_status_t *autotune_status(void) { return &st; }

static const char *state_name(at_state_t s)
{
    switch (s)
    {
        case AT_IDLE:    return "IDLE";
        case AT_WAIT:    return "WAIT";
        case AT_NOISE:   return "LISTEN";
        case AT_RAMP:    return "RAMP";
        case AT_MEASURE: return "MEASURE";
        case AT_FIT:     return "FIT";
        case AT_DESIGN:  return "DESIGN";
        case AT_APPLY:   return "APPLY";
        case AT_WARM2:   return "VERIFY1";
        case AT_MEAS2:   return "VERIFY2";
        case AT_CHECK:   return "CHECK";
        case AT_DONE:    return "DONE";
        case AT_FAILED:  return "FAILED";
        default:         return "?";
    }
}

static const char *err_text(at_err_t e)
{
    switch (e)
    {
        case AT_OK:             return "ok";
        case AT_ERR_NONE_YET:   return "waiting";
        case AT_ERR_ARM:        return "not armed";
        case AT_ERR_THROTTLE:   return "throttle outside 20..80%";
        case AT_ERR_STICKS:     return "sticks not centered";
        case AT_ERR_ANGLE:      return "tilted over 30 deg";
        case AT_ERR_SWITCH:     return "switch lowered";
        case AT_ERR_GAP:        return "data gap (radio/IMU)";
        case AT_ERR_RATE:       return "loop rate not 150..1600 Hz";
        case AT_ERR_TIMING:     return "loop timing irregular";
        case AT_ERR_NOT_STEADY: return "drone not steady while listening";
        case AT_ERR_SATURATION: return "a motor at its limit (big correction?)";
        case AT_ERR_OSCILLATION:return "oscillation, gains restored";
        case AT_ERR_NOISY:      return "measurements disagree (vibration?)";
        case AT_ERR_SIGN:       return "axis sign wrong (check mixer)";
        case AT_ERR_FIT:        return "model does not fit";
        case AT_ERR_DESIGN:     return "no robust gains found";
        case AT_ERR_VERIFY:     return "verification failed, gains restored";
        case AT_ERR_TIMEOUT:    return "took over 90 s (too many pauses)";
        default:                return "?";
    }
}

void autotune_report_poll(void)
{
    while (cx.ev_tail != cx.ev_head)
    {
        uint8_t e = cx.ev[cx.ev_tail];
        cx.ev_tail = (uint8_t)((cx.ev_tail + 1U) & 7U);

        switch (e)
        {
        case EV_WAIT:
            AT_PRINT("[AT] waiting: %s\r\n", err_text(st.err));
            break;
        case EV_START:
            AT_PRINT("[AT] start. current gains P %.4f I %.4f D %.5f\r\n",
                     (double)st.base_kp, (double)st.base_ki, (double)st.base_kd);
            break;
        case EV_NOISE:
            AT_PRINT("[AT] loop %.0f Hz, gyro noise %.4f rad/s\r\n",
                     (double)st.loop_hz, (double)st.noise_rate_rms);
            break;
        case EV_FIT1:
            AT_PRINT("[AT] model: b %.0f  lag %.1f ms  delay %.1f ms  fit err %.2f\r\n",
                     (double)st.model_b, (double)st.model_tau_ms,
                     (double)st.model_delay_ms, (double)st.fit_error);
            break;
        case EV_DESIGN:
            AT_PRINT("[AT] design: P %.4f I %.4f D %.5f\r\n",
                     (double)st.kp, (double)st.ki, (double)st.kd);
            AT_PRINT("[AT] predicted: bandwidth %.1f Hz, Ms %.2f, PM %.0f deg, motor noise %.2f%%\r\n",
                     (double)st.pred_crossover_hz, (double)st.pred_ms,
                     (double)st.pred_pm_deg, (double)(100.0f*st.pred_noise_u));
            break;
        case EV_FIT2:
            AT_PRINT("[AT] verifying...\r\n");
            break;
        case EV_DONE:
            AT_PRINT("[AT] DONE. verified Ms %.2f. Gains are active.\r\n", (double)st.verify_ms);
            AT_PRINT("[AT] to keep them, put in control.h:\r\n");
            AT_PRINT("#define ROLL_PITCH_KP  %.4ff\r\n", (double)st.kp);
            AT_PRINT("#define ROLL_PITCH_KI  %.4ff\r\n", (double)st.ki);
            AT_PRINT("#define ROLL_PITCH_KD  %.5ff\r\n", (double)st.kd);
            break;
        case EV_FAIL:
            AT_PRINT("[AT] FAILED: %s. Original gains restored.\r\n", err_text(st.err));
            if (st.err == AT_ERR_NOISY || st.err == AT_ERR_SIGN || st.err == AT_ERR_FIT)
            {
                AT_PRINT("[AT] details (%s): tones used %u/16, repeat err %.2f (ok < 0.35)\r\n",
                         st.fail_pass == 2 ? "verify" : "measure",
                         (unsigned)st.valid_tones, (double)st.repeat_err);
            }
            if (st.err == AT_ERR_FIT && st.fail_has_model)
            {
                AT_PRINT("[AT] details: fit err %.2f (ok < 0.35), lag %.1f ms%s, delay %.1f ms, b %.0f\r\n",
                         (double)st.fit_error, (double)st.model_tau_ms,
                         st.fail_lag_edge ? " (AT LIMIT)" : "",
                         (double)st.model_delay_ms, (double)st.model_b);
            }
            break;
        case EV_CANCEL:
            AT_PRINT("[AT] cancelled. Original gains restored.\r\n");
            break;
        case EV_PAUSE:
            AT_PRINT("[AT] paused: %s. It continues by itself.\r\n",
                     st.pause_why == AT_ERR_STICKS   ? "stick past 35%" :
                     st.pause_why == AT_ERR_THROTTLE ? "throttle outside 20..80%" :
                                                       "a motor at its limit (big correction?)");
            break;
        case EV_RESUME:
            AT_PRINT("[AT] continuing\r\n");
            break;
        case EV_MORE:
            AT_PRINT("[AT] data a bit noisy (repeat err %.2f), measuring a little longer\r\n",
                     (double)st.repeat_err);
            break;
        case EV_RELISTEN:
            AT_PRINT("[AT] drone moving a lot while listening, listening again\r\n");
            break;
        default:
            break;
        }
    }
}

unsigned autotune_radio_text(char *out, unsigned size)
{
    const char *txt;
    int n = 0;
    if (size < 24U) return 0;

    /* Nothing to show while idle, unless the tuned gains are flying */
    if (st.state == AT_IDLE && !cx.tuned_applied) return 0;

    if (st.state == AT_FAILED)
    {
        /* "AT FAIL 12" : the number is the error code (see README / at_err_t) */
        const char *p = "AT FAIL ";
        while (*p) out[n++] = *p++;
        int e = (int)st.err;
        if (e >= 10) out[n++] = (char)('0' + e/10);
        out[n++] = (char)('0' + e%10);
        out[n] = 0;
        return (unsigned)n;
    }

    if (st.state == AT_WAIT)
    {
        /* say what is stopping the start, the pilot cannot read USB in flight */
        switch (st.err)
        {
            case AT_ERR_ARM:      txt = "AT WAIT ARM";   break;
            case AT_ERR_THROTTLE: txt = "AT WAIT THR";   break;
            case AT_ERR_STICKS:   txt = "AT WAIT STICK"; break;
            case AT_ERR_ANGLE:    txt = "AT WAIT TILT";  break;
            default:              txt = "AT HOLD";       break;  /* about to start */
        }
        while (*txt) out[n++] = *txt++;
        out[n] = 0;
        return (unsigned)n;
    }

    if (st.state == AT_DONE || st.state == AT_IDLE)
    {
        txt = "AT OK";                   /* tuned gains are flying */
        while (*txt) out[n++] = *txt++;
        out[n] = 0;
        return (unsigned)n;
    }

    if (st.paused)
    {
        txt = (st.pause_why == AT_ERR_STICKS)   ? "AT PAUSE STICK" :
              (st.pause_why == AT_ERR_THROTTLE) ? "AT PAUSE THR"   : "AT PAUSE MOTOR";
        while (*txt) out[n++] = *txt++;
        out[n] = 0;
        return (unsigned)n;
    }

    /* running: "AT MEASURE 40%" */
    out[n++] = 'A'; out[n++] = 'T'; out[n++] = ' ';
    txt = state_name(st.state);
    while (*txt) out[n++] = *txt++;
    out[n++] = ' ';
    int pr = st.progress;
    if (pr >= 100) { out[n++]='1'; out[n++]='0'; out[n++]='0'; }
    else { if (pr >= 10) out[n++] = (char)('0' + pr/10); out[n++] = (char)('0' + pr%10); }
    out[n++] = '%';
    out[n] = 0;
    return (unsigned)n;
}
