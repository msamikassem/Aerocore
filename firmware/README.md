# Firmware

Firmware for the Aerocore flight controller (STM32F411 + BMI270).

The drivers (clock, SPI, BMI270, TIM4 PWM, USART2, CRSF) are written at the register level. The application runs on FreeRTOS through the CMSIS-RTOS v2 API, with the flight loop in its own high priority task.

## Current Status

* 96 MHz system clock from the 16 MHz crystal (APB1 48 MHz, APB2 96 MHz).
* BMI270 over SPI1 (6 MHz), config file loaded, data-ready interrupt on PA1 wakes the flight task.
* Attitude EKF (roll and pitch) with gyro calibration offsets, level trim and shake rejection.
* ELRS receiver over USART2 (CRSF, 420000 baud) with CRC check and a radio link timeout.
* CRSF telemetry back to the radio: attitude and a text line (selected PID gain or autotune status).
* Rate PIDs for roll, pitch and yaw, angle (self-level) and acro modes, quad X motor mixer.
* 400 Hz PWM to the four ESCs on TIM4 (1000 to 2000 us).
* Arming on a switch, only with low throttle. Disarms on switch off, radio loss or IMU loss.
* Manual PID tuning from the radio (one button and one slider).
* Autotune: measures the drone's response in a hover and calculates the roll/pitch rate gains.
* Flight recorder: the last 30 s of flight in RAM, printed over USB with the `log` command.
* USB debug screen with a bench check for the motor mixer (props off).

## Architecture

```
BMI270 --INT1--> EXTI1 ISR --thread flag--> flight_task  (Realtime)
                 (reads IMU,                  EKF -> tuning -> control -> autotune
                  measures dt)                -> flight log -> PWM

ELRS ---UART---> USART2 ISR --rc_ready-->     (channels copied in flight_task)
                 (CRSF parser)

                                            telemetry_task (Normal, every 100 ms)
                                              attitude + text frame -> USART2 TX

                                            debug_task (Low, every 10 ms)
                                              USB prints, "log" command, autotune report
```

| Task | Priority | Stack | Period | Job |
|------|----------|-------|--------|-----|
| `flight_task` | `osPriorityRealtime` | 4096 B | every IMU sample | EKF, tuning, controller, autotune, flight log, motor PWM |
| `telemetry_task` | `osPriorityNormal` | 2048 B | 100 ms (`osDelayUntil`) | CRSF attitude and text frames to the radio |
| `debug_task` | `osPriorityLow` | 2048 B | 10 ms | USB debug lines, `log` command, autotune messages |

* The RTOS tick is 1 kHz and the RTOS heap is 15 KB (`FreeRTOSConfig.h`).
* All hardware is started in `aerocore_init()` before the kernel starts. The IMU interrupt is already on by then, so `flight_notify_from_isr()` does nothing until the kernel is running.
* The interrupt handlers still talk to the tasks through `volatile` globals (`imu_ready`, `rc_ready`, ...). The only RTOS call inside an interrupt is the thread flag that wakes `flight_task`.

| Interrupt | NVIC priority | Notes |
|-----------|---------------|-------|
| USART2 (radio RX) | 0 | Never waits for another handler. Makes no RTOS calls. |
| EXTI1 (IMU data ready) | 1 | Calls `osThreadFlagsSet`. Allowed because `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` is 1. |

### Failsafes

| Condition | Action |
|-----------|--------|
| No RC packet for 500 ms (`RC_TIMEOUT_MS`), or none since power-up | Disarm, motors to 0 |
| No IMU sample for 200 ms (`IMU_TIMEOUT_MS`) | Disarm, motors to 0 |
| Arm switch off | Disarm, motors to 0 |
| Sample with dt outside 0 to 0.1 s | Sample skipped |

## Radio Channels

| Channel | Function | Notes |
|---------|----------|-------|
| CH1 | Roll | |
| CH2 | Pitch | |
| CH3 | Throttle | |
| CH4 | Yaw | |
| CH5 | Arm switch | High = armed. Only arms with throttle below 5 % |
| CH6 | Mode switch | Low = ANGLE, high = ACRO |
| CH7 | Autotune switch | Low = off, mid = tuned gains, high = run. See [docs/autotune.md](docs/autotune.md) |
| CH9 | Tuning button (momentary) | Tap = next gain (P, I, D), hold 1 s = manual tuning on/off |
| CH10 | Tuning slider | Sets the selected gain while manual tuning is on |

A switch counts as "high" above 1500 (`SWITCH_HIGH`).

## Using It

### Before the first flight (props off)

1. Check `stored_gyro_offset[]` and the level trim in `aerocore_init()` (`main.c`) for your board. See [docs/ekf.md](docs/ekf.md).
2. Open a serial monitor on the USB port. The debug screen shows arm state, mode, radio link, throttle, attitude, gyro rates, the four motors in their real positions and the PID gains.
3. Arm in ANGLE mode, raise the throttle above 5 %, then tilt and twist the drone by hand. The `CHECK ...` line says what the drone thinks you did and whether the motors push back (`RESISTS`) or not (`WRONG SIGN`, `NO RESPONSE`). See [docs/control.md](docs/control.md#bench-check-mixer_check).

### Flight recorder

While armed, once the throttle has gone above 20 %, the flight task stores a sample 50 times a second. The last 30 s (1500 samples, 60 KB of RAM) are kept. Recording stops when you disarm.

1. Land and disarm. Leave the battery connected: the log is in RAM and is lost at power-off.
2. Plug in USB, open the serial monitor, type `log` and press Enter.
3. Copy everything from `# Aerocore flight log` to `# end`. The normal debug lines pause for 60 s so the log is easy to copy (press Enter to bring them back sooner).

Arming again does not erase the log until the throttle goes above 20 %, so arming on the bench is safe.

The log is CSV with these columns:

| Column | Meaning | Unit |
|--------|---------|------|
| `t` | time since the recording started | ms |
| `roll`, `pitch` | attitude estimate | 0.01 deg |
| `p`, `q`, `r` | gyro rates | 0.1 deg/s |
| `sr`, `sp`, `sy` | roll, pitch, yaw stick | -1000 to 1000 |
| `thr` | throttle stick | 0 to 1000 |
| `m1` .. `m4` | motor outputs | 0 to 10000 (= 0 to 1) |
| `ir`, `ip`, `iy` | roll, pitch, yaw I terms | x10000 |
| `at` | autotune state (`at_state_t`) | |
| `f` | flags: 1 armed, 2 autotune paused, 4 manual tuning on, 8 acro | |

The header line also prints the gains in use, `ANGLE_KP` and `MAX_ANGLE`.

## Source Files

| File | What it does |
|------|--------------|
| `main.c` / `main.h` | Hardware start-up, the three RTOS tasks, failsafes, USB debug screen |
| `clk_speed.c` | 96 MHz clock, DWT cycle counter (`dwt_init`) |
| `spi.c`, `bmi.c`, `bmi_config.c` | SPI1, BMI270 driver and config file, EXTI1 data-ready interrupt |
| `attitude_ekf.c` | Roll/pitch EKF, gyro calibration, level trim. See [docs/ekf.md](docs/ekf.md) |
| `uart.c`, `crsf.c` | USART2 driver, CRSF parser and telemetry frames. See [docs/radio.md](docs/radio.md) |
| `pid.c` | Generic PID (D on measurement, filtered D, anti-windup) |
| `control.c` | Sticks + attitude -> 4 motor values, arming, mixer. See [docs/control.md](docs/control.md) |
| `tim4_pwm.c` | 400 Hz PWM on PB6 to PB9 |
| `manual_tune.c` | Manual PID tuning from the radio |
| `autotune.c` | Self-tuning of the roll/pitch rate PID. See [docs/autotune.md](docs/autotune.md) |
| `flight_log.c` | Flight recorder and the `log` USB command |
| `mixer_check.c` | Props-off bench check text for the motor mixer |
| `usb_comm.c` | USB CDC serial (`usb_printf`, `usb_read`) |
| `freertos.c`, `FreeRTOSConfig.h` | FreeRTOS setup |

## Toolchain

* STM32CubeMX — used to generate the initial project files and the FreeRTOS middleware.
* STM32CubeIDE — used to write, build, and debug the firmware.
* ARM GNU Toolchain — used to compile the firmware.
* FreeRTOS (CMSIS-RTOS v2 API) — task scheduling.
* ST-LINK — used to flash and debug the PCB.

## Tasks

**Clock**

* [x] Configure 16 MHz HSE
* [x] Configure 96 MHz PLL
* [x] Test clock using PB3 LED

**USB-C**

* [X] Configure USB
* [X] Test serial communication

**SPI / BMI270**

* [x] Configure SPI
* [x] Write SPI read/write functions
* [x] Load BMI270 config file
* [x] Read BMI270 data
* [x] Convert raw data to g and dps
* [X] Calibrate gyro offset
* [X] Data-ready interrupt
* [ ] Add DMA

**ESCs**

* [X] Configure TIM4 PWM (400 Hz)
* [ ] Test all 4 motors
* [ ] Try DShot later

**ELRS**

* [X] Configure USART2
* [X] Read CRSF data
* [X] Decode channels
* [X] CRC check
* [X] Link loss timeout
* [X] Telemetry to the radio

**RTOS**

* [X] Move to FreeRTOS (flight, telemetry and debug tasks)

**Flight Control**

* [X] Sensor fusion
* [X] Rate control
* [X] Angle control
* [X] Motor mixing
* [X] Manual PID tuning from the radio
* [X] Autotune
* [X] Flight recorder

## Docs

* [docs/DEVLOG.md](docs/DEVLOG.md) — development log and the problems I ran into
* [docs/ekf.md](docs/ekf.md) — attitude EKF
* [docs/radio.md](docs/radio.md) — UART, CRSF parser and telemetry
* [docs/control.md](docs/control.md) — PID, flight modes, mixer, arming, manual tuning, bench check
* [docs/autotune.md](docs/autotune.md) — autotune procedure, messages and error codes
