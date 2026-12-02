# 8xEGT_C8 firmware

Firmware for the **8-channel EGT board, revision 1.2**, with the
**STM32F103C8T6** Blue Pill module.

This folder is the C8-specific rewrite. The original `8xEGT` and
`egt.s-platformio` folders are intentionally left untouched.

## Arduino IDE settings

Use the STM32duino core (tested with **3.1.0**) and the same settings as the
original project:

- Board: **Generic STM32F1 series**
- Board part number: **BluePill F103C8**
- U(S)ART support: **Enabled (generic 'Serial')**
- USB support: **None**
- Upload method: **STM32CubeProgrammer (Serial)** or the method you normally use
- CPU speed: **72 MHz** (fixed by the Blue Pill variant; the CAN bit timing
  assumes the resulting 36 MHz APB1 clock)
- Optimize: **Smallest (-Os default)**
- C runtime: **Newlib Nano (default)**

> `HSE_VALUE` is already 8 MHz for the Blue Pill variant. The empty
> `build_opt.h` in the original sketch is not required by this folder.

## What changed

| Area | Old sketch | This firmware |
| --- | --- | --- |
| MAX31855 read timing | Restarted conversion, waited 10 ms, then read | Reads the last latched result at 10 Hz; all chips convert in parallel |
| Sample rate | Nominal 40 Hz, actually ~12 Hz due to delays | 100 ms (10 Hz) |
| Absent channel | Sent as `0` without distinction | Sent as `0`, but tracked as `ABSENT` |
| Faults | Sent immediately | Debounced 3 samples; recovery debounced 2 samples |
| Runtime dead chip | Could look like a valid `0 °C` | Detected as `SPI_ERR`; hot-plug scan every 5 s |
| Serial parser | Could drop a split `'R'` request | Frame-safe state machine with timeout |
| CAN TX | Spins waiting for mailbox 0 | Non-blocking, mailboxes 0/1/2 |
| CAN init | No INAK wait | INAK wait plus timeouts |
| Watchdog | None | IWDG enabled (~2 s) |
| Status | Temperatures only | Boot banner, 1 Hz channel/CAN status, optional status CAN frame |

## CAN output

The fixed Rev 1.2 configuration is:

- **500 kbps**
- **0x20A** = EGT 1-4
- **0x20B** = EGT 5-8
- **0x20C** = status (enabled by default)

The two temperature frames keep the original payload format: eight bytes,
four 16-bit little-endian temperatures in whole degrees Celsius. A channel
whose MAX31855 is not installed is sent as **0**.

A group frame is sent if **at least one** MAX31855 in that group was detected.
That means a partially populated group still sends its frame, with `0` for the
missing channels. If no chip in a group is present, that group is not sent.

If a chip that was detected at boot later stops responding, its channel is
reported as an SPI fault (`5000`) and the group frame keeps being sent so the
ECU sees the fault instead of stale data. A group is only stopped when it had
no working chip at boot and none has appeared since.

### Status frame 0x20C

| Byte | Meaning |
| --- | --- |
| 0 | Present mask (`bit n` = MAX31855 `n` detected) |
| 1 | OK mask |
| 2 | Open thermocouple mask |
| 3 | Short-to-GND mask |
| 4 | Short-to-VCC mask |
| 5 | SPI / unknown fault mask |
| 6 | Firmware version (high nibble major, low nibble minor) |
| 7 | Flags: bit0 CAN ready, bit1 group 1-4 present, bit2 group 5-8 present, bit3 any fault, bit4 any channel absent |

The status frame is sent once per second. Set `CAN_STATUS_ENABLE` to `0` in
`config.h` to disable it.

## Values sent to the ECU

| Condition | Value |
| --- | --- |
| Valid temperature | 0 .. 1372 °C (clamped at 0 for negative readings) |
| MAX31855 not installed | `0` (`EGT_ABSENT_VALUE`) |
| Short to VCC | `2000` |
| Short to GND | `3000` |
| Open thermocouple | `4000` |
| SPI / unknown fault | `5000` |

These fault values are above the K-type maximum, so they are distinguishable
from real temperatures. `2000` is also the library's `MAX31855_ERROR` value,
but the firmware uses the channel state, not that sentinel, to decide.

## Speeduino / Megasquirt secondary serial

The response format is unchanged:

```
Request:  'R' <channel> <address LSB> <address MSB>
Response: 'G' 1 <channel> <8 data bytes>
```

The parser tolerates junk bytes and split frames. A partial frame times out
after `SERIAL_RX_TIMEOUT_MS` (50 ms). Valid addresses `0x20A` and `0x20B` are
always answered, even if that group has no probes; the data bytes then contain
the absent/fault values.

## Configuration

Edit `config.h` to change compile-time options. Every setting is wrapped in
`#ifndef`, so it can also be overridden with a `-D` build flag.

Useful options:

- `CAN_BITRATE_KBPS` (default 500)
- `CAN_ID_SENSORS_1_4`, `CAN_ID_SENSORS_5_8`, `CAN_ID_STATUS`
- `CAN_SEND_INTERVAL_MS` (default 100)
- `CAN_STATUS_ENABLE`, `CAN_STATUS_INTERVAL_MS`
- `SAMPLE_INTERVAL_MS` (default 100)
- `EGT_FILTER_ALPHA` (default 0.25)
- `FAULT_DEBOUNCE_COUNT`, `RECOVERY_DEBOUNCE_COUNT`
- `EGT_WDT_ENABLE` (set to `0` for debugger sessions; once started, the IWDG
  cannot be stopped by software)
- `EGT_DEBUG` (set to `0` to compile out debug strings)

## Debug output

At 115200 baud on USART1 (PA9 TX / PA10 RX):

```
8Ch EGT fw 2.0.0 board Rev 1.2
CAN 500 kbps IDs 0x20A/0x20B/0x20C reset=POR
CAN init OK
CH1: OK
CH2: ABSENT
CH3: OPEN
...
Present mask: 0xD group 1-4: yes, group 5-8: no
```

Once per second:

```
CH1:OK 23.5C | CH2:ABSENT | CH3:OPEN | ...
CAN ok=20 err=0 busy=0 abort=0 present=0xF
```

A channel that later disappears is reported as `SPI_ERR`. A channel that
appears after boot is picked up by the 5-second absent scan.

## Hardware notes

- MAX31855 CS pins: `PA0, PA1, PA2, PA3, PB0, PB1, PB13, PB12`
- SPI1: SCK `PA5`, MISO `PA6`, MOSI `PA7`
- Debug USART1: TX `PA9`, RX `PA10`
- Speeduino USART3: TX `PB10`, RX `PB11`
- CAN: `PA11` (RX), `PA12` (TX)
- USB must stay disabled in the Arduino IDE: PA11/PA12 are the Blue Pill USB
  pins and are used for CAN on this board.
- Status LED: `PC13` (on-board Blue Pill LED, active low). It blinks at 1 Hz
  as a heartbeat, independent of CAN traffic. Set `STATUS_LED_ENABLE` to `0`
  if the LED is not wanted, or change `STATUS_LED_TOGGLE_MS`.

> Do not define `STATUS_LED_PIN` as `PB12`: PB12 is chip-select 8 on this board.

## Build notes

The STM32F103C8 has 64 KB flash and 20 KB RAM. This firmware is small enough
for the default `-Os` build with debug output enabled. If flash usage becomes
tight, set `EGT_DEBUG` to `0`.

Verified with Arduino CLI 1.3.1, STM32 core 3.1.0 and
`STMicroelectronics:stm32:GenF1:pnum=BLUEPILL_F103C8`:

| Build | Flash | RAM |
| --- | --- | --- |
| Default (debug on, status frame on) | 23044 bytes (35%) | 2244 bytes (10%) |
| `EGT_DEBUG=0`, `CAN_STATUS_ENABLE=0`, `STATUS_LED_ENABLE=0` | 18364 bytes (28%) | 1944 bytes (9%) |

## Hardware test checklist

1. Power up with no probes connected. Installed MAX31855s should report
   `OPEN`; channels without a chip should report `ABSENT` and send `0`.
2. Short a thermocouple input to GND and to VCC. The channel should report
   `SHORT_GND` / `SHORT_VCC` and send `3000` / `2000`.
3. Connect a probe. The channel should return to `OK` after two good samples
   and its temperature should appear on CAN.
4. With a 500 kbps CAN analyzer, check `0x20A` and `0x20B` at 10 Hz and
   `0x20C` at 1 Hz.
5. Send `'R'` requests for both addresses on USART3 and verify the
   `'G' 1 <channel> <8 bytes>` reply, including split frames.
6. Remove and re-insert a probe/chip while running. The absent scan should
   pick a re-inserted chip up within about 5 seconds.
