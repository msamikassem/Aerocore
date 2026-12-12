# Flight Control

Design notes for `pid.c` / `pid.h`, `control.c` / `control.h`, `manual_tune.c` / `manual_tune.h` and `mixer_check.c` / `mixer_check.h`.
The code comments say what each line does. This document explains how the pieces fit together and why.

## Overview

```
sticks --> targets --> angle loop (ANGLE mode) --> rate PIDs --> mixer --> 4 motor values (0..1) --> PWM
                         ^                            ^
                     EKF roll/pitch              gyro rates p, q, r
```

`control_update()` runs once per IMU sample in `flight_task`, after the EKF update. It only produces four motor values between 0.0 and 1.0. `change_pwm()` (`tim4_pwm.c`) turns them into 1000 to 2000 us pulses.

## Conventions

Same as the EKF:

| Item | Convention |
|------|------------|
| Body frame | X = forward, Y = right, Z = down |
| Positive roll | right side down |
| Positive pitch | nose up |
| Positive yaw | nose turns right (clockwise seen from above) |

Motor layout (quad X, seen from above):

```
        FRONT
   M4 (CW)  M2 (CCW)
        \    /
         \  /
         /  \
        /    \
   M3 (CCW)  M1 (CW)
        REAR
```

| Motor | Position | Spin | TIM4 channel / pin |
|-------|----------|------|--------------------|
| M1 | rear right | CW | CH1 / PB6 |
| M2 | front right | CCW | CH2 / PB7 |
| M3 | rear left | CCW | CH3 / PB8 |
| M4 | front left | CW | CH4 / PB9 |

## One control cycle

### 1. Sticks

* Roll, pitch and yaw: `(raw - 992) / 820`, clamped to -1 to +1, with a 2 % deadband around the center.
* Throttle: `(raw - 172) / (1811 - 172)`, so 0 at the bottom and 1 at the top.
* The pitch stick is inverted (stick forward = nose down = negative pitch).

### 2. Arming

| Condition | Result |
|-----------|--------|
| Arm switch (CH5) off | Disarmed |
| Arm switch on, not armed yet, throttle below 5 % | Armed |
| Arm switch on, already armed | Stays armed, whatever the throttle |

So the drone can only start arming with the throttle at the bottom, but raising the throttle afterwards does not disarm it. `main.c` also disarms on radio loss or IMU loss (see the failsafe table in the firmware README).

### 3. Not flying

If disarmed, or armed with the throttle below 5 % (`THROTTLE_MIN`), the PIDs are reset and the motors are set to:

* 0 when disarmed
* `MOTOR_IDLE` (0.05) when armed

The reset clears the integral and the derivative memory, so nothing builds up on the ground and there is no jump when the throttle comes up.

### 4. Targets

| Mode (CH6) | Roll / pitch stick | Target rate |
|------------|--------------------|-------------|
| ANGLE (low) | target angle, full stick = `MAX_ANGLE_RAD` (30 deg) | `ANGLE_KP * (target angle - EKF angle)`, limited to `MAX_RATE_RAD` (5 rad/s) |
| ACRO (high) | target rate directly | full stick = `MAX_ACRO_RATE_RAD` (5.5 rad/s, about 315 deg/s) |

Yaw is always a rate: full stick = `MAX_YAW_RATE_RAD` (pi rad/s = 180 deg/s). There is no yaw angle estimate, so there is no yaw angle loop.

### 5. Rate PIDs

Three PIDs (roll, pitch, yaw) compare the target rate with the gyro rate (`attitude_get_rates()`, body frame, calibration offsets removed). The output is a fraction of the motor range (0.1 = 10 % of full power).

### 6. Mixer

```
base = MOTOR_IDLE + throttle * (1 - MOTOR_IDLE)

M1 = base - roll - pitch - yaw     rear right  CW
M2 = base - roll + pitch + yaw     front right CCW
M3 = base + roll - pitch + yaw     rear left   CCW
M4 = base + roll + pitch - yaw     front left  CW
```

| Motor | roll | pitch | yaw |
|-------|------|-------|-----|
| M1 rear right (CW) | - | - | - |
| M2 front right (CCW) | - | + | + |
| M3 rear left (CCW) | + | - | + |
| M4 front left (CW) | + | + | - |

Why these signs:

* Positive roll command (roll right): the left motors speed up, the right motors slow down.
* Positive pitch command (nose up): the front motors speed up, the rear motors slow down.
* Positive yaw command (nose right): the CCW motors (M2, M3) speed up and the CW motors (M1, M4) slow down. A propeller pushes the frame the opposite way to its spin, so more CCW thrust turns the frame clockwise.

Each correction is added to two motors and subtracted from the other two, so the average (total lift) does not change.

### 7. Keeping the motors in range

If any motor is above 1.0, all four are lowered by the same amount. This keeps the differences between them (the corrections) and gives up a bit of total thrust instead. After that every motor is clamped to `MOTOR_IDLE` .. 1.0.

## PID (`pid.c`)

```
output = Kp * error + integral + Kd * D_filtered
```

| Detail | Why |
|--------|-----|
| D is taken from the **measurement**, not the error | A fast stick move changes the setpoint instantly. D on the error would turn that into a big spike. |
| D low-pass filter, `D_FILTER_TAU` = 4 ms, `alpha = dt / (tau + dt)` | A derivative amplifies gyro noise. |
| `ki` is multiplied in **before** adding to the integral | Changing `ki` in flight (manual tuning, autotune) does not make the integral jump. |
| Integral clamped to `±i_limit` (anti-windup) | It cannot grow to a huge value and cause a big overshoot later. |
| Output clamped to `±out_limit` | One axis cannot use up the whole motor range. |
| `first_call` flag after `pid_reset()` | The first D sample does not use an old measurement. |
| `dt <= 0` returns 0 | Avoids a division by zero. |

## Gains and settings (`control.h`)

| Setting | Value |
|---------|-------|
| Roll / pitch Kp | 0.050 |
| Roll / pitch Ki | 0.039 |
| Roll / pitch Kd | 0.00013 |
| Roll / pitch I limit / output limit | 0.10 / 0.25 |
| Yaw Kp | 0.040 |
| Yaw Ki / Kd | 0 / 0 |
| Yaw I limit / output limit | 0.10 / 0.15 |
| `ANGLE_KP` | 6.0 |
| `MAX_ANGLE_RAD` | 0.5236 (30 deg) |
| `THROTTLE_MIN` / `MOTOR_IDLE` | 0.05 / 0.05 |
| `D_FILTER_TAU` | 0.004 s |

Roll and pitch share the same gains (the frame is symmetric). Manual tuning and autotune both write roll and pitch together. Yaw is never changed by either.

## Manual tuning (`manual_tune.c`)

One momentary button (CH9) and one slider (CH10).

| Action | Result |
|--------|--------|
| Tap button | Select the next gain: P -> I -> D -> P |
| Hold button 1 s | Manual tuning ON / OFF (switches while still held) |
| Slider (manual ON) | Sets the selected gain for roll and pitch |

* **OFF** (the default at power-up): the gains from `control.h` are written every loop.
* **ON**: the slider sets the selected gain.

| Gain | Slider range |
|------|--------------|
| P | 0.01 to 0.15 |
| I | 0 to 0.10 |
| D | 0 to 0.002 |

### Pickup

After turning manual tuning ON, or selecting another gain, the gain does not follow the slider straight away. It waits until the slider reaches the gain's current value (within 2 % of the range) or moves through it. Without this, every tap would set the next gain to wherever the slider happens to be, for example D jumping to 0.0014 in the middle of a hover.

### Button direction

The released state of the button (high or low) is learned from the first value seen, so the button must be released at power-up. After that it works with either radio setup.

### Radio display

The telemetry task sends the selected gain as a CRSF flight-mode text frame (see [radio.md](radio.md#telemetry-to-the-radio)):

| Text | Meaning |
|------|---------|
| `P: 0.050` | Manual tuning OFF, P selected |
| `TUNE P: 0.050` | Manual tuning ON, slider controls P |
| `TUNE I: 0.039 ^` | ON, but the slider must move **up** to pick up I |
| `TUNE D: 0.00013 v` | ON, but the slider must move **down** to pick up D |

D is printed with 5 decimals because it is so small. While the autotune is active, its status replaces this text.

### Order in the flight loop

```
tune_pid()  ->  autotune_pre()  ->  control_update()  ->  autotune_post()  ->  flight_log_record()
```

`tune_pid()` writes a gain every loop, so `autotune_pre()` runs after it and writes the autotune gains back when they should be flying.

Tuned values are not saved. After a power cycle the `control.h` gains are back, so good values have to be copied into `control.h`.

## Bench check (`mixer_check`)

**PROPS OFF.** A line on the USB debug screen that checks the IMU orientation and the motor wiring at the same time.

1. Arm in ANGLE mode and raise the throttle above 5 % (below that stabilisation is off).
2. Tilt or twist the drone by hand.
3. Read the `CHECK` line:

```
CHECK ROLL : right side down 18 deg -> right motors up (M1 M2) = RESISTS
CHECK PITCH: nose up 15 deg -> front motors up (M2 M4) = WRONG SIGN
CHECK YAW  : nose turning right 40 dps -> no motor change = NO RESPONSE (YAW_KP 0? yaw in mixer?)
```

* Compare the first part with what you really did. If it is wrong, the IMU orientation (`imu_to_body()`) is wrong.
* Compare the motors named with the motors that really speed up. If they differ, the motor wiring order is wrong.
* `WRONG SIGN` means a mixer or rate sign is backwards.

| Disturbance | Correct response |
|-------------|------------------|
| Right side down (+roll) | Right motors M1, M2 faster |
| Nose up (+pitch) | Rear motors M1, M3 faster |
| Nose turning right (+yaw) | CW motors M1, M4 faster (their drag turns the frame left) |

Thresholds: tilts under about 9 deg (0.15 rad) and twists under about 29 deg/s (0.5 rad/s) are ignored. A motor difference above 0.02 counts as a response. Roll and pitch can only be checked in ANGLE mode, because acro does not level. The check only reads values, it never changes anything.

## Known limitations

* No throttle-angle compensation. Tilting loses some lift, so the drone sinks a little in a banked hover.
* Yaw has no I term (Ki = 0), so a constant yaw torque (for example an unbalanced prop) leaves a small yaw drift.
* There is no gain scheduling (TPA). The same gains are used at every throttle.
* Tuned gains (manual or autotune) are lost at power-off.
