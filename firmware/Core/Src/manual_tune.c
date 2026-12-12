/**
 * @file manual_tune.c
 * @brief Manual PID tuning with one momentary button and one slider
 *
 * See manual_tune.h for how to use it.
 *
 *   tap       next gain  P -> I -> D -> P
 *   hold 1 s  manual tuning ON / OFF
 *
 * OFF flies the gains from control.h. ON lets the slider set the selected
 * gain, with "pickup": after turning ON or selecting another gain, the gain
 * only starts following the slider once the slider has passed through the
 * gain's current value. Without this, every tap would instantly set the next
 * gain to wherever the slider happens to be (for example D jumping to 0.0014
 * in the middle of a hover).
 */

#include "manual_tune.h"
#include <stdint.h>
#include <stdio.h>
#include <math.h>

// Slider ranges (same as before)
#define KP_MIN      0.01f
#define KP_MAX      0.15f
#define KI_MAX      0.10f
#define KD_MAX      0.002f

#define PICKUP_BAND 0.02f       // within 2 % of the range counts as "reached"

static uint8_t   initialised = 0;
static uint8_t   idle_high;     // what the released button reads (learned)
static uint8_t   btn_down = 0;
static uint8_t   btn_used = 0;  // this press already did something (long press)
static float     btn_time = 0.0f;

static uint8_t   active = 0;    // manual tuning ON
static pid_sel_t sel = PID_SEL_P;
static uint8_t   picked = 0;    // the slider has picked up the selected gain
static float     prev_diff = 0.0f;
static float     last_slider_gain = 0.0f;

// Slider position 0..1
static float slider_value(uint16_t slider)
{
    float v = 0.0f;
    if (slider > CRSF_MIN)
    {
        v = (float)(slider - CRSF_MIN) / (float)(CRSF_MAX - CRSF_MIN);
    }
    if (v > 1.0f) v = 1.0f;
    return v;
}

// Gain the slider asks for, for the selected gain
static float slider_gain(pid_sel_t s, float v)
{
    switch (s)
    {
        case PID_SEL_P: return KP_MIN + v * (KP_MAX - KP_MIN);
        case PID_SEL_I: return v * KI_MAX;
        default:        return v * KD_MAX;
    }
}

static float gain_range(pid_sel_t s)
{
    switch (s)
    {
        case PID_SEL_P: return KP_MAX - KP_MIN;
        case PID_SEL_I: return KI_MAX;
        default:        return KD_MAX;
    }
}

static float current_gain(const Control *c, pid_sel_t s)
{
    switch (s)
    {
        case PID_SEL_P: return c->roll_rate.kp;
        case PID_SEL_I: return c->roll_rate.ki;
        default:        return c->roll_rate.kd;
    }
}

static void set_gain(Control *c, pid_sel_t s, float g)
{
    switch (s)
    {
        case PID_SEL_P: c->roll_rate.kp = g; c->pitch_rate.kp = g; break;
        case PID_SEL_I: c->roll_rate.ki = g; c->pitch_rate.ki = g; break;
        default:        c->roll_rate.kd = g; c->pitch_rate.kd = g; break;
    }
}

// The gains from control.h
static void set_defaults(Control *c)
{
    c->roll_rate.kp  = ROLL_PITCH_KP;
    c->roll_rate.ki  = ROLL_PITCH_KI;
    c->roll_rate.kd  = ROLL_PITCH_KD;

    c->pitch_rate.kp = ROLL_PITCH_KP;
    c->pitch_rate.ki = ROLL_PITCH_KI;
    c->pitch_rate.kd = ROLL_PITCH_KD;
}

// The selected gain must be picked up again by the slider
static void need_pickup(void)
{
    picked = 0;
    prev_diff = 0.0f;
}

pid_sel_t tune_pid(uint16_t button, uint16_t slider, float dt, Control *c)
{
    uint8_t high = (uint8_t)(button > SWITCH_HIGH);

    // Learn which way the button reads when released (assumed at power-up)
    if (!initialised)
    {
        initialised = 1;
        idle_high = high;
    }
    uint8_t pressed = (uint8_t)(high != idle_high);

    /*
     * BUTTON
     *   press + hold MT_HOLD_S  -> manual ON/OFF (happens while still held)
     *   press + release earlier -> next gain
     */
    if (pressed && !btn_down)
    {
        btn_down = 1;
        btn_used = 0;
        btn_time = 0.0f;
    }
    else if (pressed && !btn_used)
    {
        btn_time += dt;
        if (btn_time >= MT_HOLD_S)
        {
            btn_used = 1;
            active = (uint8_t)!active;
            need_pickup();
        }
    }
    else if (!pressed && btn_down)
    {
        btn_down = 0;
        if (!btn_used)
        {
            sel = (pid_sel_t)((sel + 1) % 3);
            need_pickup();
        }
    }

    /*
     * GAINS
     *
     * NOTE: this only ever changes gains. It used to call control_init()
     * when tuning was off, but that also sets armed = 0 and clears the PID
     * memory every loop, so the motors stopped as soon as the throttle left
     * the bottom.
     */
    if (!active)
    {
        set_defaults(c);
        return sel;
    }

    float target = slider_gain(sel, slider_value(slider));
    last_slider_gain = target;

    if (!picked)
    {
        float diff = target - current_gain(c, sel);

        // picked up when the slider reaches the gain or moves through it
        if (fabsf(diff) <= PICKUP_BAND * gain_range(sel) ||
            (prev_diff != 0.0f && ((diff > 0.0f) != (prev_diff > 0.0f))))
        {
            picked = 1;
        }
        prev_diff = diff;
    }

    if (picked)
    {
        set_gain(c, sel, target);
    }

    return sel;
}

void manual_tune_reset(void)
{
    initialised = 0;
    btn_down = 0;
    btn_used = 0;
    btn_time = 0.0f;
    active = 0;
    sel = PID_SEL_P;
    need_pickup();
}

uint8_t manual_tune_active(void)
{
    return active;
}

void manual_tune_text(char *out, unsigned int size, pid_sel_t s, const Control *c)
{
    const char *name  = (s == PID_SEL_P) ? "P" : (s == PID_SEL_I) ? "I" : "D";
    const char *tag   = active ? "TUNE " : "";
    const char *arrow = "";
    float g = current_gain(c, s);

    if (active && !picked)
    {
        // which way the slider has to move to pick the gain up
        arrow = (last_slider_gain < g) ? " ^" : " v";
    }

    if (s == PID_SEL_D)
        snprintf(out, size, "%s%s: %.5f%s", tag, name, (double)g, arrow);
    else
        snprintf(out, size, "%s%s: %.3f%s", tag, name, (double)g, arrow);
}
