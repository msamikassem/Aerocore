# Development Log

Problems I ran into while building the Aerocore firmware and how I solved them.

## BMI270 Bring-up

### 1. CHIP_ID always read 0x00

**Date:** 10/04/2026

**Problem:**

* Reading the CHIP_ID register (0x00) over SPI always returned 0x00.
* The expected value for the BMI270 is 0x24.

**Cause:**

* On SPI reads, the BMI270 sends one dummy byte before the real data.
* My code sent the address and then read only one byte, so I was reading the dummy byte.

**Fix:**

* Read two bytes after the address and throw away the first one.
* Wrapped this in a read function so every register read handles the dummy byte the same way.

**Result:** CHIP_ID = 0x24.

**What I learned:**

* Always check the datasheet for how the SPI read works, not just the register address.
* A value of exactly 0x00 can be the dummy byte, not a broken connection.

**Note:** I changed the dummy byte, the SPI clock and the GPIO speed (problems 2 and 3) at the same time, so I did not test which one alone fixed the 0x00. The dummy byte is the one that explains getting exactly 0x00.

### 2. SPI clock was too fast

**Date:** 10/04/2026

**Problem:**

* The prescaler was set to 0, which divides the clock by 2.
* APB2 runs at 96 MHz, so SPI1 ran at 48 MHz.
* The BMI270 supports a maximum of 10 MHz.

**Fix:**

* Changed the prescaler value to 3 (divide by 16), which gives 6 MHz.

**What I learned:**

* The BR bits in SPI_CR1 are not the divider itself: 0 = /2, 1 = /4, 2 = /8, 3 = /16.
* Always compare the SPI clock with the maximum in the sensor datasheet.

### 3. GPIO speed and switching the BMI270 to SPI

**Date:** 10/04/2026

**Problem:**

* The SPI pins were left at the default low output speed, so the clock and data edges were slow.
* The BMI270 starts in I2C mode and only switches to SPI after a rising edge on CS. In my code that edge only happened by accident.

**Fix:**

* Set PA4 to PA7 to very high speed in OSPEEDR.
* Added a dummy read of register 0x7F before the first real read, so CS goes low and then high on purpose.

**What I learned:**

* Output speed matters even for "slow" signals like a few MHz SPI.
* Some sensors choose their interface from what happens on the CS pin after power up.

### 4. Accelerometer and gyroscope data were all zero

**Date:** 10/04/2026

**Problem:**

* Setting the config registers (ACC_CONF, ACC_RANGE, GYR_CONF, GYR_RANGE, PWR_CTRL) worked and they read back correctly.
* The accelerometer and gyroscope values were still all zero.

**Cause:**

* The BMI270 needs an 8 KB configuration file uploaded after every power up or reset.
* Without it the sensor data stays at zero.

**Fix:**

* Added the Bosch configuration file (from the official BMI270 SensorAPI on GitHub) as `bmi_config.c`.
* Wrote `bmi_load_config()` to send it in 32 byte chunks, setting the target address in INIT_ADDR_0 and INIT_ADDR_1 before each chunk.
* Checked INTERNAL_STATUS (0x21): the lower 4 bits read 1 when the upload worked.

**Result:**

* Accelerometer Z read about 1 g (8192 LSB/g) when the board was flat.
* Gyroscope read close to zero when the board was still.

**What I learned:**

* A register reading back correctly only proves the write worked, not that the sensor is running.
* Some sensors need firmware or a config file loaded at startup.

### 5. Printing float values

**Date:** 10/04/2026

**Problem:**

* Printing the converted values (g and dps) with the float format did not work with the default newlib-nano settings.

**Fix:**

* Printed milli-units as integers instead (mg and mdps), by multiplying by 1000 and casting to int.
* The other option is to enable "Use float with printf from newlib-nano" in the project settings, at the cost of a bigger program.

**Update (10/09/2026):**

* I could not find that setting in my CubeIDE version.
* Instead I added `__asm__(".global _printf_float");` at the top of `usb_comm.c`. This forces the linker to include the float part of printf, the same as the `-u _printf_float` linker flag.
* `usb_printf("%.2f")` now prints correctly.

**What I learned:**

* Printing floats is not free on small microcontrollers.
* The same linker flag can be set from code if the IDE menu is not where the guide says.

## Interrupt-driven Sampling

### 6. Getting an exact dt for the EKF

**Date:** 10/09/2026

**Problem:**

* The EKF integrates `rate * dt`, so dt must be the real time between two IMU samples.
* Reading the IMU in a loop gives a dt that depends on how long the loop takes.

**Fix:**

* Set the BMI270 INT1 pin as a data-ready output and connected it to PA1 (EXTI1, rising edge).
* The interrupt handler `EXTI1_IRQHandler` (in `bmi.c`) reads the accelerometer and gyroscope and sets `imu_ready = 1`.
* It also stores the number of CPU cycles since the previous sample in `imu_cycles` (from the DWT cycle counter) and then resets the counter. `dt = imu_cycles / 96 MHz`.
* `dwt_init()` lives in `clk_speed.c` and must be called before `bmi_init()`.
* The main loop checks `imu_ready`, copies the data with interrupts briefly disabled, and runs the EKF once per sample.
* Changed the gyroscope output rate from 3200 Hz to 1600 Hz so every interrupt brings fresh data from both sensors.

**Result:**

* Timestamps from `HAL_GetTick()` confirmed one sample about every 0.625 ms (1600 Hz).

**What I learned:**

* An interrupt handler cannot return a value, so it writes to `volatile` globals and a flag, and the main loop polls the flag.
* `volatile` makes sure the main loop really re-reads the flag from memory instead of using an old copy.
* A disabled interrupt is delayed, not lost, and the cycle counter keeps counting, so the delay does not break dt.

### 7. First dt was huge, and duplicate definitions

**Date:** 10/09/2026

**Problem:**

* The first interval included the whole `bmi_init()` (config upload and delays, about 0.2 s), because the counter started in `dwt_init()`.
* If INT1 is already high when the interrupt is enabled, no rising edge is seen and no interrupt ever fires.
* The build failed with "redefinition of imu_ready": an old copy of the variables and handler was still in `bmi.c`.

**Fix:**

* At the end of `bmi_int_init()`: read accel and gyro once to clear waiting data, clear `EXTI->PR`, enable the interrupt, then set `DWT->CYCCNT = 0`.
* Used a `DT_MAX` check (skip any sample with dt above 0.1 s) while testing. The final `main.c` does not need it, because the counter is reset at the end of `bmi_int_init()`.
* Deleted the old definitions so each variable and the handler exist only once.

**What I learned:**

* An edge-triggered interrupt needs the line to go low first.
* Search the project for a name when the compiler reports a redefinition.

## Attitude EKF

### 8. Roll read about 180 degrees when level

**Date:** 10/09/2026

**Problem:**

* The EKF assumes Z points down, so a level board reads az = -1 g.
* The BMI270 reads az = +1 g when flat, so roll came out near 178 degrees.

**Fix:**

* Changed `imu_to_body()` to flip Y and Z (a 180 degree rotation about X). It is applied to both the gyro and the accelerometer.

**Result:**

* Level now reads roll about -1.5 degrees, pitch about 1 degree.

**What I learned:**

* Flipping only one axis makes a mirror image (left-handed frame). Flip two axes to get a real rotation.
* Check the direction with tilt tests (right side down gives positive roll, nose up gives positive pitch).

### 9. Small angle offset at rest

**Date:** 10/09/2026

**Problem:**

* A level board still read about 1 degree on both axes, and the value changed with the surface it sat on (-1.47 / 0.99 on one, about -1.0 / 0.5 on another).

**Cause:**

* Mounting error of the flight controller, a small accelerometer zero-g offset and surfaces that are not perfectly level.

**Fix:**

* Added `attitude_set_level_trim(att, roll_deg, pitch_deg)`. The trim is subtracted from the accelerometer angles inside `correct()`, so the filter state itself is level-referenced.
* The two values are measured once while the drone is on a surface I trust, and must be redone after remounting the board.

**What I learned:**

* A 0.5 to 1.5 degree static error is normal, and a flight controller removes it with a level calibration.

### 10. Shaking the drone corrupts the angle

**Date:** 10/09/2026

**Problem:**

* Shaking the drone on the ground, mostly along Y, moved the estimated roll a lot (about -18 degrees with the first version).

**Cause:**

* The accelerometer cannot tell a sideways push from a tilt. During the shaking `acc_roll` swung between about 12 and 49 degrees while the board stayed on the ground.
* Checked the gyro: at rest it is within about 0.3 dps with no steady bias, so the stored offsets are fine, and the gyro was not the cause.

**Fix:**

* The measurement noise R is now scaled by `r_scale = 1 + e^2 + ie^2`, capped at 50:
  * `e` grows when the accelerometer magnitude is not 1 g.
  * `ie` grows when the accelerometer angle disagrees with the filter angle.
* Base R raised from 3e-3 to 3e-2.
* Gyroscope range changed from 250 dps to 2000 dps, so fast rotations do not saturate the sensor.

**Result:**

* The worst shake test dropped from -26 degrees to about 7 degrees on roll, with pitch under 1 degree.
* A timestamped capture (1 ms resolution) showed roll swinging about +-8 degrees during the shaking, and the recovery after stopping looked to be under a second.

**What I learned:**

* The first attempt (only checking the magnitude) did nothing for sideways pushes, since they barely change the total magnitude, and one version made the result worse (-26 degrees).
* More distrust of the accelerometer means less error while shaking but slower recovery afterwards. It is a trade-off to tune.
* Do not assume the print rate. I misjudged the recovery time because I guessed how often lines were printed. Print a timestamp with the data.
* Hand shaking on the ground is harsher than flight. For real flight, motor vibration will be the bigger accelerometer problem.

## Radio Receiver (UART + CRSF)

### 11. Radio channels printed nothing once the EKF was in the program

**Date:** 10/09/2026

**Problem:**

* An older program with only the radio worked (UART + CRSF, 16 MHz clock).
* After combining it with the EKF and the 96 MHz clock, nothing printed.

**Cause (several faults together):**

* `UART2_init()` was never called. The line `void UART2_init(void);` inside `main()` is only a declaration.
* The baud rate was calculated for 16 MHz. After `clock_96MHz()`, USART2 runs from APB1 at 48 MHz, so the real baud rate was about three times too high.
* The init order was wrong: the UART must be set up after the clock is final.
* The main loop read one UART byte per IMU sample (1600 per second), but about 6500 bytes per second arrive (one every 24 us). The USART holds one byte, so the others were overwritten, and a CRSF packet needs all of its bytes in order.
* `UART2_read()` blocks until a byte arrives, which also stalled the EKF.
* Once the receive interrupt was on, no function named `USART2_IRQHandler` existed in the project, so the first byte would hang the program in the default handler. After adding it, `UART2_read()` could not be used at the same time, because the handler empties the data register first.

**Fix:**

* Removed the stray declarations and called `UART2_init()` after `usb_init()`.
* Set `SYS_CLK` in `uart.c` to 48 MHz, which gives BRR = 114 (about 421053 baud).
* Receive bytes in `USART2_IRQHandler`: it feeds each byte to `CRSF_process_byte()` and sets `rc_ready` when a full RC packet has been decoded. The main loop only checks `rc_ready`.
* USART2 interrupt priority 0, IMU interrupt (EXTI1) priority 1, so a radio byte is never lost while the IMU handler reads the sensor over SPI.

**Result:**

* A test program printed the real values: `pclk1 = 48000000`, `brr = 114`.
* About 3270 bytes and 123 RC packets every half second (about 246 packets per second), with the error counter staying at 4 after startup.
* Channels read 992 for the centered sticks and 174 for low throttle.

**What I learned:**

* A function declaration is not a call.
* Peripheral clocks change when the system clock changes. Print the real clock (`HAL_RCC_GetPCLK1Freq()`) instead of assuming it.
* A one-byte receiver needs an interrupt (or DMA) as soon as the loop does anything slow.
* Counters (bytes, errors, packets) printed together show quickly if the fault is wiring, baud rate or parsing.
* Changing several things at once means I cannot say which one fixed it.

### 12. Build errors when moving the handler into uart.c

**Date:** 10/09/2026

**Problem:**

* "implicit declaration of function CRSF_process_byte" in `uart.c`.
* Then "multiple definition of rc_ready" from the linker.

**Cause:**

* `uart.c` did not include `crsf.h`.
* `rc_ready` was defined (not just declared) in `uart.h`, so every file including the header got its own copy.

**Fix:**

* Added `#include "crsf.h"` to `uart.c`.
* The header only has `extern volatile uint8_t rc_ready;`, and the one definition (with the value) is in `uart.c`.

**What I learned:**

* A header declares (`extern`), and exactly one `.c` file defines.

### 13. CRSF channel range is not 0 to 2047

**Date:** 10/09/2026

**Problem:**

* The old throttle mapping used 0 to 2047, but the printed minimum throttle was 174.

**Fix:**

* Clamp the value to 172 to 1811 and map that range to 1000 to 2000 us. Without it, minimum throttle gives about 1085 us instead of 1000 us, so the motors would idle slightly on.
* The min and max are the usual CRSF values. They still have to be checked against my own radio by moving the sticks to the ends.

**What I learned:**

* Read the real numbers from the radio before choosing a mapping.

### 14. Detecting a lost radio link

**Date:** 10/09/2026

**Problem:**

* `rc_ready` is cleared after every packet, so `rc_ready == 0` is the normal state between packets (about 4 ms at 250 Hz). It cannot show a lost link.

**Fix:**

* Store the time of the last decoded RC packet (`rc_last_tick`) and compare it with `HAL_GetTick()`. If the packet is older than a timeout (500 ms to start with), the link is treated as lost and the failsafe applies.

**What I learned:**

* A flag says "something happened". A lost link needs a timestamp and a timeout.
* The timeout only works if the ELRS receiver stops sending RC packets when the link is lost. If it is set to send fixed failsafe values, the packets never stop.

## Motor PWM (TIM4)

### 15. PWM written for the old clock and 50 Hz

**Date:** 10/10/2026

**Problem:**

* The PWM code was first written for the 16 MHz clock and a 50 Hz (20 ms) period, the old servo rate.
* After moving to 96 MHz the timer settings had to be recalculated before connecting an ESC (see the old open issue).

**Cause:**

* TIM4 is on APB1, which runs at 48 MHz. When the APB1 prescaler is not 1, the timers get twice the bus clock, so TIM4 runs at 96 MHz, not 48 MHz.

**Fix:**

* `PSC = 95`: 96 MHz / 96 = 1 MHz, so 1 timer count = 1 us and the compare value is the pulse width in us.
* `ARR = 2499`: a 2.5 ms period = 400 Hz.
* `change_pwm(channel, value)` maps 0.0 to 1.0 to 1000 to 2000 us.

**What I learned:**

* Timer clocks on the STM32F4 are not always the bus clock. Check the "x2 when the APB prescaler is not 1" rule in the clock tree.
* Pick the PWM rate the ESC supports, not the servo default.

## Interrupt Priorities

### 16. `NVIC_EnableIRQ(EXTI1_IRQn, 1)`

**Date:** 10/10/2026

**Problem:**

* I wanted the IMU interrupt at priority 1 (below the radio UART at 0) and wrote `NVIC_EnableIRQ(EXTI1_IRQn, 1)`.

**Cause:**

* `NVIC_EnableIRQ()` only takes the interrupt number. It cannot set a priority.

**Fix:**

* `NVIC_SetPriority(EXTI1_IRQn, 1)` first, then `NVIC_EnableIRQ(EXTI1_IRQn)`.

**What I learned:**

* Enabling an interrupt and setting its priority are two separate CMSIS calls.

## Flight Control

### 17. Motor spin directions

**Date:** 10/23/2026

**Problem:**

* The motor layout in `control.h` had every spin direction backwards (M1 CCW, M2 CW, ...) compared with how the props are really mounted.

**Fix:**

* Changed the layout to M1 rear right CW, M2 front right CCW, M3 rear left CCW, M4 front left CW, and updated the yaw column of the mixer (see also problem 24).

**What I learned:**

* The yaw signs of the mixer depend on the spin direction of each motor, so the layout comment is not just a comment.

### 18. Arming and disarming logic

**Date:** 10/23/2026

**Problem:**

* The first version armed as soon as the arm switch was on, whatever the throttle. Arming with the throttle up would spin the motors up straight away.
* Turning the switch off only disarmed when the throttle was low, so the switch could not stop the motors in flight.

**Fix:**

* Switch off always disarms.
* Switch on only arms when not armed yet and the throttle is below 5 %.
* Once armed, it stays armed while the switch stays on, so raising the throttle does not disarm it.

**What I learned:**

* The disarm switch must work in every state. The throttle check belongs only on the arming side.

## IMU Rate and Timing

### 19. 1600 Hz was too sensitive to noise

**Date:** 10/23/2026

**Problem:**

* At 1600 Hz in performance mode the gyro and accelerometer were very sensitive to noise.

**Fix:**

* Changed `ACC_CONF` to 0x28 and `GYR_CONF` to 0x2A, with the comments saying 800 Hz.
* Changed `ACC_LSB_PER_G` to 4096 (±8g).

**Note (found while updating the docs, not yet confirmed on the board):**

* `acc_odr = 0x8` is 100 Hz and `gyr_odr = 0xA` is 400 Hz, not 800 Hz. 800 Hz is 0xB. Bit 7 is 0 in both, which is the power optimized filter mode.
* `REG_ACC_RANGE` was changed from 0x41 to 0x02 in the same commit. 0x02 is `ERR_REG`, which is read-only, so the range write does nothing. The accelerometer stays at its reset range, which is ±8g, so 4096 LSB/g happens to be right.
* See Open Issues.

### 20. A missed IMU sample shortened dt

**Date:** 10/23/2026

**Problem:**

* If the main loop had not picked up a sample when the next interrupt came, the handler overwrote `imu_cycles` with the new interval. The loop then integrated over one interval although two had passed, so the angle fell behind.

**Fix:**

* If `imu_ready` is still 1, the handler adds the new interval to `imu_cycles` instead of replacing it.

**What I learned:**

* dt has to cover all the time since the last update that was actually processed, not just since the last interrupt.

## FreeRTOS

### 21. Moving to FreeRTOS

**Date:** 10/27/2026

**Problem:**

* The single main loop did everything: IMU, EKF, controller, telemetry and USB printing. A slow USB print could delay the flight loop.

**Fix:**

* Three tasks with CMSIS-RTOS v2: `flight_task` (Realtime, woken by the IMU), `telemetry_task` (Normal, every 100 ms) and `debug_task` (Low, USB prints). See the firmware README.
* The IMU handler wakes the flight task with a thread flag (`flight_notify_from_isr()`). The IMU interrupt is turned on in `bmi_init()`, before the kernel starts, so the function does nothing until `osKernelGetState() == osKernelRunning`.
* Removed `SVC_Handler`, `PendSV_Handler` and `SysTick_Handler` from `stm32f4xx_it.c`. The FreeRTOS port defines them, and two definitions do not link. ST's `cmsis_os2.c` SysTick handler also calls `HAL_IncTick()`, so `HAL_GetTick()` still works.
* The flight task stops the motors if no IMU sample arrives for 200 ms.

**What I learned:**

* An interrupt that calls an RTOS function must have a priority number of at least `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` (1 here). The radio UART at 0 is fine only because it makes no RTOS calls.
* An interrupt that is enabled before the scheduler starts must not call the RTOS yet.

## Manual Tuning

### 22. Motors stopped as soon as the throttle left the bottom

**Date:** 10/31/2026

**Problem:**

* With manual tuning off, the drone armed, but the motors stopped as soon as the throttle came up.

**Cause:**

* When tuning was off, `tune_pid()` called `control_init()` to put the default gains back. `control_init()` also sets `armed = 0` and clears the PID memory, and `tune_pid()` runs every loop.
* At low throttle `control_update()` arms again straight away, so it looked fine on the ground.

**Fix:**

* `tune_pid()` now only writes the six roll/pitch gains (`set_defaults()`). It never touches `armed` or the PID memory.

**What I learned:**

* An init function does more than its name suggests. Do not call it every loop just to reset one part.

### 23. Gain jumps when switching gains, and one button instead of two switches

**Date:** 10/31/2026

**Problem:**

* The first version used a CH9 enable switch, a CH7 3-position P/I/D selector and the CH10 slider. Selecting another gain set it to wherever the slider was, for example D jumping to 0.0014 in the middle of a hover.

**Fix:**

* One momentary button on CH9: tap = next gain, hold 1 s = manual tuning on/off. That frees CH7 for the autotune.
* "Pickup": a newly selected gain only follows the slider once the slider has reached its current value or moved through it. The radio shows `^` or `v` until then.
* The released state of the button is learned at power-up, so it works with either radio setup.

**What I learned:**

* Any control that sets an absolute value needs a pickup (or a relative mode) when it can take over from another source.

### 24. Yaw signs of M1 and M3 in the mixer

**Date:** 10/31/2026

**Problem:**

* After problem 17 the mixer had M1 `+yaw` and M3 `-yaw`, while M2 had `+yaw` and M4 `-yaw`.

**Cause:**

* M1 and M4 are both CW, M2 and M3 are both CCW. With those signs one CW and one CCW motor went up and the other pair went down, so the yaw torques cancelled. The right motors (M1, M2) went up and the left ones down, so a yaw correction acted like a roll command instead.

**Fix:**

* CW motors (M1, M4) `-yaw`, CCW motors (M2, M3) `+yaw`.

**What I learned:**

* Check each mixer column on its own: the roll column must split left/right, the pitch column front/rear, and the yaw column CW/CCW.
* The props-off bench check (`mixer_check`, problem 27) checks exactly this.

### 25. Gains and EKF values changed

**Date:** 10/31/2026 to 11/05/2026

| Setting | Before | Now |
|---------|--------|-----|
| Roll / pitch Ki | 0.35 | 0.039 |
| Roll / pitch Kd | 0.0007 | 0.00013 |
| Yaw Kp | 0.050 | 0.040 |
| Yaw Ki | 0.35 | 0 |
| `MAX_ANGLE_RAD` | 55 deg | 30 deg |
| `ANGLE_KP` | 4.0 | 6.0 |
| EKF R base | 3e-2 | 3e-1 |
| Level trim (roll, pitch) | -1.0, 0.5 | -0.3, 0.9 |

* The pitch trim came from a bench check: pitch read +0.4 deg with a trim of 0.5, so the trim became 0.9.

## Radio

### 26. CRC check and telemetry

**Date:** 10/24/2026 (telemetry), 11/05/2026 (CRC)

**Telemetry:**

* `UART2_send()` sends bytes on the same USART that receives the channels (TX and RX are independent).
* `CRSF_build_attitude()` (type 0x1E) and `CRSF_build_fm_frame()` (type 0x21, text) build the frames. The text shows the selected PID gain, so the gain can be read on the radio while tuning.
* Sent from `telemetry_task` every 100 ms. `UART2_send()` is blocking, so it must never be called from the flight task.

**CRC:**

* RC packets are now dropped if the CRC-8 (0xD5, over type and payload) does not match (closes the old open issue).
* The CRC function already existed for the telemetry frames. It is defined further down in `crsf.c`, so it needed a forward declaration before the parser.

## Tools

### 27. Autotune, flight recorder and bench check

**Date:** 11/05/2026

Added three tools to make tuning and fault finding possible without guessing:

* **Bench check** (`mixer_check.c`): props off, tilt the drone by hand, and a USB line says what the drone thinks happened and whether the motors push back. Catches IMU orientation and motor order errors. See [control.md](control.md#bench-check-mixer_check).
* **Flight recorder** (`flight_log.c`): the last 30 s of flight at 50 Hz in RAM, printed as CSV over USB with the `log` command. See the [firmware README](../README.md#flight-recorder).
* **Autotune** (`autotune.c`): measures the frequency response of the roll axis in a hover and designs the rate PID gains. See [autotune.md](autotune.md).

The USB debug screen was also rewritten: arm state, mode, radio link, throttle, attitude, gyro rates, the four motors in their real positions (seen from above) and the PID gains.

## Checked Results

| Test | Result |
|------|--------|
| CHIP_ID | 0x24 |
| INTERNAL_STATUS after config upload | 1 |
| Accelerometer, board flat | Z about 1006 mg, X about 35 mg, Y about 3 mg |
| Gyroscope, board still | within about +-0.7 dps, average near 0 |
| Sample rate (timestamps) | about 1600 Hz (0.625 ms between samples) |
| Gyroscope calibrated, board still | within about +-0.3 dps on all axes, average near 0 |
| EKF, board level (before trim) | roll about -1.5 deg, pitch about 1 deg |
| EKF, hard shake on ground | roll swing about +-8 deg, pitch under 1 deg |
| USART2 clock / baud rate | PCLK1 = 48 MHz, BRR = 114 (about 421053 baud) |
| Radio receive rate | about 246 RC packets per second, about 6500 bytes per second |
| Radio sticks centered / throttle low | 992 / 174 |

The small accelerometer X offset and the gyroscope noise are normal for an IMU at rest.

## Open Issues / To Do

* **IMU register values (problem 19).** `ACC_CONF = 0x28` gives 100 Hz and `GYR_CONF = 0x2A` gives 400 Hz, not the 800 Hz in the comments. For 800 Hz the ODR nibble must be 0xB. Decide which rate is wanted, and note that the autotune's per-call work was sized for an 800 Hz loop.
* **Accelerometer range register (problem 19).** `REG_ACC_RANGE` is 0x02 (`ERR_REG`, read-only). It should be 0x41. Today the range is the reset value (±8g), which matches `ACC_LSB_PER_G = 4096`. If the address is fixed, the value written (0x01 = ±4g) and the scale must match.
* `CRSF_build_pid_telemetry()` is declared in `crsf.h` but never defined.
* The bias states (`x[2]`, `x[3]`) are not subtracted from the gyro in `predict()`, so the filter cannot track gyro drift on its own. Only the startup calibration offsets are used.
* Pitch is wrapped to +-pi, but it should be limited to +-pi/2 (Euler angle singularity at 90 degrees).
* `S = H P H^T + R` is computed as `H P + R`. It works only because H selects the first two states, and it must change if H changes.
* Mount the flight controller on foam or rubber and check the BMI270 filter bandwidth settings, since motor vibration will affect the accelerometer.
* Store the gyro offsets, the level trim and the tuned gains in flash so they survive power cycles.
* Set the ELRS failsafe mode so that RC packets stop when the link is lost (the 500 ms timeout depends on it).
* Check the real minimum and maximum of every channel on my radio (CRSF_MIN and CRSF_MAX are the usual values).
* Test all four motors with the ESCs and check the bench check gives `RESISTS` on every axis.
* Measure the flight task time and count IMU overruns (how often problem 20's catch-up actually happens).
* Build with optimization (-O2 or the Release configuration).
* Test the filter and the controller in flight.
