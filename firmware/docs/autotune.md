# Autotune

Design notes and user guide for `autotune.c` / `autotune.h`.
The code comments say what each part does. This document explains how to use it and how it works.

## What it does

The autotune measures how the drone responds while it hovers, works out which roll/pitch rate PID gains that response can support, and writes them into the existing roll and pitch rate PIDs. It is an add-on: it does not replace `pid.c`, `control.c` or the mixer.

* Tunes one axis (`AT_AXIS`, roll by default) and gives pitch the same result (`AT_COPY_TO_OTHER_AXIS`).
* Yaw is not tuned.
* Static memory only. No heap and no extra RTOS task.
* The heavy maths (fit and gain search) is split over many loops, so no single call slows the flight loop much.

## How to use it

### Switch (CH7, default)

| Position | Result |
|----------|--------|
| LOW | Autotune off. Your normal gains (or manual tuning) apply. Lowering the switch during a run aborts it and restores your gains. |
| MID | Fly the auto-tuned gains (after a successful run). |
| HIGH | Run the autotune, then keep the tuned gains while it stays HIGH. |

A 2-position switch works as LOW/HIGH. The positions are read as: above 1500 = HIGH, above 600 = MID, otherwise LOW.

### Momentary button (set `AT_CH_IS_BUTTON` to 1)

| Action | Result |
|--------|--------|
| Hold 1 s | Start a run |
| Press during a run | Abort, your gains come back immediately |
| Tap afterwards | Toggle tuned gains <-> your original gains |

As with manual tuning, the released state of the button is learned at power-up.

### Procedure

1. Take off in ANGLE mode and hover with the throttle between 20 and 80 %.
2. Center the sticks.
3. Flip CH7 to HIGH. The radio shows `AT WAIT ...` until the start conditions hold for 1 s, then `AT HOLD`, then the progress.
4. Keep hovering. Small stick corrections are fine; bigger ones pause the run (see below).
5. When the radio shows `AT OK`, the tuned gains are flying. Leave the switch HIGH or move it to MID to keep them, LOW to go back to your gains.
6. After landing, read the USB output. A successful run prints the three `#define` lines to paste into `control.h`.

A run without pauses takes about 25 s. **The tuned gains are only in RAM.** They are lost at power-off unless they are copied into `control.h`.

### Start conditions

All must hold for `AT_READY_S` (1 s):

* armed
* throttle stick between 20 % and 80 %
* roll, pitch and yaw sticks within ±35 % of center
* tilt below 30 deg

### Pausing

If a stick goes past 35 %, the throttle leaves 20 to 80 %, or a motor gets close to its limit, the run **pauses** (radio: `AT PAUSE STICK`, `AT PAUSE THR` or `AT PAUSE MOTOR`). It continues by itself 0.3 s after things are back to normal, and the test signal fades back in. Each measuring window only needs about 3 s of calm.

Only disarming, tilting past 30 deg, lowering the switch, or taking longer than 90 s in total abort the run.

## How it works

### 1. LISTEN (1.5 s)

Hover with no test signal. Measures the gyro noise and the real loop rate. The loop rate must be between 150 and 1600 Hz.

### 2. MEASURE

A small, smooth "wiggle" is added to the roll motor commands: 16 sine waves from 1.5 to 39.5 Hz added together. The tone frequencies are prime multiples of the base frequency (one cycle per 2 s window), so no tone is a harmonic of another and distortion does not land on another tone.

* The signal ramps up over 2 s, from an RMS of 0.002 up to at most 0.030, and stops growing once the gyro RMS reaches 0.08 rad/s.
* The response is measured in 2 s windows: 4 windows to start with, up to 12 if the windows disagree with each other (noisy data).
* For each tone, the gyro response divided by the command gives one point of the drone's frequency response (a Bode plot).
* Tones where the loop gain is above 3 are not used, because there the feedback cancels most of the test signal.

### 3. FIT

Three numbers are fitted to the measured response:

```
                 b * exp(-s*T)
    G(s) = ---------------------
              s * (tau*s + 1)
```

| Parameter | Meaning | Allowed range |
|-----------|---------|---------------|
| `b` | how hard the drone accelerates per unit of roll command (rad/s² per unit) | 20 to 200000 |
| `tau` | motor + propeller lag | 2 to 150 ms |
| `T` | total delay (loop, PWM, ESC, gyro filter) | up to 40 ms |

### 4. DESIGN

The controller model is exactly the one in `pid.c` (D on measurement, filtered D, discrete integral). It searches Kp, Ki and Kd for the **highest bandwidth** that still meets all of these:

| Target | Value | Meaning |
|--------|-------|---------|
| Peak sensitivity Ms | ≤ 1.45 (`AT_MS_TARGET`) | about 10 dB gain margin / 40 deg phase margin. 1.3 is safer, 1.6 is snappier |
| Closed-loop peak Mt | ≤ 1.25 (`AT_MT_TARGET`) | limits overshoot |
| Motor noise | ≤ 0.015 RMS (`AT_NOISE_U_MAX`) | gyro noise passed to the motors by the gains |
| Kp | ≤ 0.40 (`AT_KP_MAX`) | |

The I corner is placed at bandwidth / 25 (`AT_KI_RATIO`).

### 5. APPLY and VERIFY

The new gains are blended in over 0.5 s, and the measurement is repeated (4 windows, up to 8). If the drone still behaves as predicted (re-measured Ms ≤ 1.90), the gains are kept. Otherwise the original gains are restored.

### Safety checks during a run

| Check | Limit |
|-------|-------|
| Gyro RMS (high-pass filtered) | above 1.0 rad/s = oscillation, abort |
| Motor command RMS | above 0.10 = oscillation, abort |
| Motor headroom | test signal keeps motors 0.02 away from idle and full |
| Model fit error | above 0.35 = rejected |
| Window-to-window disagreement | above 0.35 = rejected |
| Gap between calls | above 50 ms = abort |

## Messages

### Radio (flight-mode text)

While the autotune is active, its status replaces the PID gain text.

| Text | Meaning |
|------|---------|
| `AT WAIT ARM` / `THR` / `STICK` / `TILT` | Switch is HIGH, waiting for that start condition |
| `AT HOLD` | Conditions met, about to start |
| `AT LISTEN 5%`, `AT RAMP 12%`, `AT MEASURE 40%`, ... | Running, with overall progress |
| `AT PAUSE STICK` / `THR` / `MOTOR` | Paused, continues by itself |
| `AT OK` | Tuned gains are flying |
| `AT FAIL nn` | Failed, original gains restored. `nn` is the error code below |

The state names shown while running are `LISTEN`, `RAMP`, `MEASURE`, `FIT`, `DESIGN`, `APPLY`, `VERIFY1`, `VERIFY2` and `CHECK`.

### USB

Printed by `autotune_report_poll()` from `debug_task`. It is never printed from the flight task, because USB printing can block for up to 20 ms.

```
[AT] start. current gains P 0.0500 I 0.0390 D 0.00013
[AT] loop ... Hz, gyro noise ... rad/s
[AT] model: b ...  lag ... ms  delay ... ms  fit err ...
[AT] design: P ... I ... D ...
[AT] predicted: bandwidth ... Hz, Ms ..., PM ... deg, motor noise ...%
[AT] verifying...
[AT] DONE. verified Ms .... Gains are active.
[AT] to keep them, put in control.h:
#define ROLL_PITCH_KP  ...f
#define ROLL_PITCH_KI  ...f
#define ROLL_PITCH_KD  ...f
```

On failure it prints `[AT] FAILED: <reason>. Original gains restored.` and, if the run got as far as measuring, a `details` line with the usable tones (out of 16), the repeat error, the fit error and the model numbers.

## Error codes

| Code | Name | Meaning | What to try |
|------|------|---------|-------------|
| 1 | `AT_ERR_NONE_YET` | waiting | |
| 2 | `AT_ERR_ARM` | not armed, or disarmed during the run | |
| 3 | `AT_ERR_THROTTLE` | throttle outside 20..80 % | hover in the middle of the range |
| 4 | `AT_ERR_STICKS` | roll/pitch/yaw stick moved | center the sticks |
| 5 | `AT_ERR_ANGLE` | tilted over 30 deg | |
| 6 | `AT_ERR_SWITCH` | switch lowered by the pilot | |
| 7 | `AT_ERR_GAP` | radio/IMU gap (data not continuous) | check the radio link |
| 8 | `AT_ERR_RATE` | loop rate outside 150..1600 Hz | check the IMU output rate |
| 9 | `AT_ERR_TIMING` | loop timing too irregular | |
| 10 | `AT_ERR_NOT_STEADY` | drone not steady while listening | hover more calmly |
| 11 | `AT_ERR_SATURATION` | motors too close to their limits | change the throttle, check balance |
| 12 | `AT_ERR_OSCILLATION` | oscillation detected, gains restored | lower the current gains first |
| 13 | `AT_ERR_NOISY` | repeat measurements disagree | vibration: check props, motors, FC mounting |
| 14 | `AT_ERR_SIGN` | axis sign wrong | run the bench check, see [control.md](control.md#bench-check-mixer_check) |
| 15 | `AT_ERR_FIT` | model does not fit the data | |
| 16 | `AT_ERR_DESIGN` | no gains met the robustness target | |
| 17 | `AT_ERR_VERIFY` | verification run disagreed, gains restored | |
| 18 | `AT_ERR_TIMEOUT` | run took over 90 s (too many pauses) | |

## Integration

Four calls, already in `main.c`:

| Call | Where | When |
|------|-------|------|
| `autotune_init(&ctrl)` | `aerocore_init()` | once, after `control_init()` |
| `autotune_pre(&ctrl, rc)` | `flight_task` | every loop, after `tune_pid()` and before `control_update()` |
| `autotune_post(...)` | `flight_task` | every loop, after `control_update()`, only while the radio link is OK |
| `autotune_report_poll()` | `debug_task` | every pass (lowest priority) |

`autotune_radio_text()` is used by `telemetry_task`, and `autotune_status()` by the flight recorder.

`autotune_pre()` is needed because `tune_pid()` rewrites a gain every loop. During a run the autotune owns the gains and writes them back in `autotune_pre()`.

All the settings are `#define`s at the top of `autotune.h` and can be changed there or with `-D` flags.

The code also builds on a PC with `AT_HOST_BUILD` defined (the test harness supplies `at_host_millis()` and printing goes to `printf`). That harness is not in this repository.

## Known limitations

* Only roll (or pitch) is measured. The other axis gets a copy, which assumes a symmetric frame.
* Yaw is not tuned.
* The result is lost at power-off.
* The work-per-call sizes in `autotune.c` were chosen for an 800 Hz loop. The loop rate is measured at run time, and the run fails with code 8 if it is outside 150 to 1600 Hz.
