# Radio Receiver (UART + CRSF)

Design notes for `uart.c` / `uart.h` and `crsf.c` / `crsf.h`.
The code comments say what each line does. This document explains how the pieces fit together and why.

## Overview

```
ELRS receiver --UART RX--> USART2 --byte--> RX interrupt --> CRSF parser (CRC) --> 16 channels --> flight_task
ELRS receiver <--UART TX-- USART2 <--------- telemetry_task (attitude + text frame, every 100 ms)
```

* `uart.c` receives bytes from the receiver (USART2) and sends telemetry back.
* `crsf.c` collects the bytes into packets, checks the CRC and unpacks the channel values. It also builds the telemetry frames.
* `flight_task` copies the channels when a new packet has been decoded.

## Hardware and UART settings

| Item | Value |
|------|-------|
| Receiver output | CRSF over UART (ELRS receiver) |
| Pins | PA2 = USART2_TX, PA3 = USART2_RX (AF7) |
| Frame | 420000 baud, 8 data bits, no parity, 1 stop bit |
| USART2 clock | APB1 = 48 MHz (with the system clock at 96 MHz) |
| BRR | `(48000000 + 420000 / 2) / 420000 = 114` (about 421053 baud) |

The baud rate depends on the clock of the bus the USART is on. USART2 is on APB1, which is not the CPU clock. The value in `uart.c` (`SYS_CLK`) must match the real APB1 clock. It can be checked at run time with `HAL_RCC_GetPCLK1Freq()`. If the clock setup in `clock_96MHz()` changes, update `SYS_CLK`.

`UART2_init()` must be called after the clock is set to 96 MHz. In `aerocore_init()` the order is `clock_96MHz()`, `usb_init()`, `tim4_pwm()`, `UART2_init()`.

## CRSF packet format

Every packet:

| Byte | Content |
|------|---------|
| 0 | Address (`CRSF_ADDRESS`, 0xC8 for packets to the flight controller) |
| 1 | Length (type + payload + CRC) |
| 2 | Type |
| 3 .. n-1 | Payload |
| n | CRC |

The total size is `length + 2` bytes. The parser only handles type 0x16 (RC_CHANNELS_PACKED) with a length of 24:

* 22 bytes of payload, holding 16 channels of 11 bits each (176 bits), packed one after the other with no gaps.
* 1 byte of CRC.

Other packet types, such as link statistics, arrive too. They are collected and ignored. That is why the byte count (about 6500 per second) is higher than 246 packets x 26 bytes.

### Channel values

* Each channel is 11 bits (0 to 2047).
* The usual CRSF range is about 172 to 1811, with the center at 992. The values measured on this radio: centered sticks read 992, low throttle reads 174. The exact end points still have to be checked for each channel.
* Channel order is set in the radio. The defaults used here are 1 = roll, 2 = pitch, 3 = throttle, 4 = yaw.

## Parser (`CRSF_process_byte`)

The parser is a small state machine. It receives one byte per call and remembers its state in `static` variables (`packet[]`, `index`, `length`).

1. `index == 0`: wait for the address byte. Anything else is ignored. This is also how the parser re-synchronizes after an error.
2. `index == 1`: read the length. If it is below 2 or above 62, the packet is rejected and the parser starts again.
3. Otherwise, store bytes until `index == length + 2`.
4. If the type is 0x16 and the length is 24, check the CRC. If it matches, decode the channels and return 1. If it does not, the packet is dropped. Any other type is dropped and the parser starts again.

It returns 1 only on the last byte of a good RC packet, so a return value of 1 means "new channel values are available".

### CRC

The CRSF CRC is a CRC-8 with polynomial 0xD5, calculated over the type and the payload (not the address or the length). `CRSF_crc8()` calculates it bit by bit. For an RC packet that is 23 bytes (`length - 1`), compared with the last byte of the packet. A corrupted packet is dropped, and the channels keep their previous values.

### Decoding

For channel `i`, the first bit is at `i * 11`. An 11-bit value can cross into a third byte, so three bytes are read as one 24-bit number, shifted right by `bit_offset` (0 to 7), and masked with `0x07FF`.

## Receiving: interrupt, not polling

A byte arrives every 24 us (10 bits at 420000 baud), and the USART holds only one byte. If a byte is not read before the next one arrives, it is overwritten (an overrun), and a packet needs every byte.

Reading in the main loop does not work once the loop does anything slow, such as the EKF update or the IMU read. So the bytes are received in `USART2_IRQHandler`:

```c
volatile uint8_t rc_ready = 0;       /* defined once, in uart.c */

void USART2_IRQHandler(void)
{
    if (USART2->SR & (USART_SR_RXNE | USART_SR_ORE))
    {
        uint8_t b = (uint8_t)USART2->DR;     /* reading DR clears the flags */

        if (CRSF_process_byte(b))
        {
            rc_ready = 1;
        }
    }
}
```

On every good RC packet the handler also stores `rc_last_tick = HAL_GetTick()` and sets `rc_seen = 1` (see link loss detection below).

* The handler is tiny (about 1 to 2 us), so it takes very little CPU time.
* `UART2_read()` (polling) must not be used together with the interrupt, because the handler empties the data register first.
* `rc_ready`, `rc_last_tick` and `rc_seen` are declared `extern` in `uart.h`, so only one file defines them.
* The handler makes no RTOS calls. It runs at priority 0, above the FreeRTOS syscall limit (1), so it must never call one.

### Interrupt priorities

| Interrupt | Priority | Reason |
|-----------|----------|--------|
| USART2 (radio) | 0 | A radio byte must never wait for another handler |
| EXTI1 (IMU data ready) | 1 | The IMU handler reads the sensor over SPI (tens of microseconds), which is longer than one byte time |

With the UART at a higher priority, it can interrupt the IMU handler, so no byte is lost.

## Using the channels in the flight task

```c
if (rc_ready)
{
    __disable_irq();
    rc_ready = 0U;
    CRSF_get_channels(rc);      /* all 16 channels, rc[0] = channel 1 */
    __enable_irq();
}
```

The interrupts are disabled for the copy so a new packet cannot change the values halfway through. `flight_task` runs once per IMU sample and always uses the latest decoded channels.

The channel map (roll, pitch, throttle, yaw, arm, mode, autotune, tuning button and slider) is in the [firmware README](../README.md#radio-channels).

### Stick mapping

The channels are not turned into microseconds any more. `control.c` normalises them:

```
stick    = clamp((raw - 992) / 820, -1, 1)        roll, pitch, yaw (2 % deadband)
throttle = (raw - 172) / (1811 - 172)             0 at the bottom, 1 at the top
```

See [control.md](control.md#1-sticks).

## Link loss detection

`rc_ready` cannot show a lost link, because it is cleared after every packet and is 0 for most of the time between packets (about 4 ms at 250 Hz).

The approach is a timeout, implemented in `rc_link_ok()` in `main.c`:

```c
return rc_seen && ((HAL_GetTick() - rc_last_tick) < RC_TIMEOUT_MS);   /* RC_TIMEOUT_MS = 500 */
```

* The handler stores the time of the last good RC packet in `rc_last_tick`.
* `rc_seen` stays 0 until the first packet. Without it the link would read as OK for the first 500 ms after power-up, because `rc_last_tick` starts at 0 and `HAL_GetTick()` is still below 500.
* On a lost link `flight_task` disarms and sets all motors to 0. Arming again needs the arm switch and low throttle, as usual.
* The PID text telemetry frame is only sent while the link is OK.

`HAL_GetTick()` still runs under FreeRTOS: the SysTick handler in ST's `cmsis_os2.c` calls `HAL_IncTick()` as well as the RTOS tick.

This only works if the ELRS receiver stops sending RC packets when the link is lost. If it is configured to send fixed failsafe channel values instead, the packets never stop. The failsafe mode must be set accordingly in the ELRS configuration.

## Telemetry to the radio

`telemetry_task` sends two frames every 100 ms with `UART2_send()`:

| Frame | Type | Content | Built by |
|-------|------|---------|----------|
| Attitude | 0x1E | pitch, roll, yaw as int16 in 1/10000 rad, big-endian. Yaw is always 0 (not estimated). | `CRSF_build_attitude()` |
| Flight mode | 0x21 | a text of up to 40 characters, NUL-terminated | `CRSF_build_fm_frame()` |

* The text is the autotune status while the autotune is active (`AT MEASURE 40%`), otherwise the selected PID gain (`P: 0.050`, `TUNE P: 0.050`). See [control.md](control.md#radio-display) and [autotune.md](autotune.md#messages).
* Both frames start with address 0xC8 and end with the same CRC-8 (0xD5) over type and payload.

`UART2_send()` is blocking: it waits for TXE before each byte and for TC at the end. The two frames are about 10 and up to 45 bytes, so about 0.2 ms and 1 ms at 420000 baud. That is fine in `telemetry_task` because the flight task has a higher priority and preempts it. It must not be called from `flight_task`.

The receive interrupt keeps working while sending, because TX and RX are independent in the USART.

## Known limitations

* Only the RC channels packet is decoded. Link statistics (signal strength, link quality) are ignored.
* The CRC is only checked for RC packets. Other packet types are dropped without a check, since they are not used.
* The value of `CRSF_ADDRESS` (0xC8) is the usual one for this packet direction.
* Failsafe depends on the receiver settings (see above).
* `UART2_send()` is blocking (see above).
* `CRSF_build_pid_telemetry()` is declared in `crsf.h` but not defined. Nothing calls it, so it does not cause a link error.
