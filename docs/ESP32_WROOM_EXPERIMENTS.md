# Classic ESP32 WROOM experiments

## Status and scope

This directory contains an **experimental classic ESP32 (WROOM) receive-only
backend**. It is separate from the working ESP32-C3 and ESP32-S3 experiments.
The S3 hardware is not part of this step and **must not be soldered**.

The backend provides:

- UART0 burst commands (`INFO`, `FREQ`, `CAP`, `CAP16`, `CAP20`, `RXRUN`);
- bounded RF snapshots at 80, 40 or 16 MS/s;
- a bounded HotRC DS600 V3 diagnostic using the portable DSSS decoder;
- CRC and six-channel diagnostics over the same UART.

It does **not** provide continuous IQ streaming. Each snapshot stops the dump
engine, returns the SRAM aperture to the CPU, and is followed by a gap. No
PWM output, BIND, FHSS, servo attachment or failsafe is enabled.

No build or flash from this checkout has been performed in this sandbox. No
Linux ESP-IDF/Xtensa toolchain is installed, and the PlatformIO `espressif32`
package installation failed with `HTTPClientError`. The live COM69 result below
is from firmware already running on the board; it does not establish that the
checked-out source is the firmware that produced it. Host decoder tests are
available and are described below; they do not replace the UART/RF hardware
checks.

## Hardware to confirm before flashing

The default profile assumes a classic **ESP32 WROOM DevKit** (`esp32dev`), not
an ESP32-S3, C3, C6 or S31:

| Item | Default / requirement |
|---|---|
| Chip | Original ESP32, Xtensa LX6 |
| Flash | 4 MB (confirmed by the user) |
| UART0 TX | GPIO1 |
| UART0 RX | GPIO3 |
| Logic | 3.3 V |
| Host link | USB-to-UART bridge, crossed TX/RX and common GND |
| Initial baud | 115200, 8N1, no flow control |
| CPU | 240 MHz, unicore profile |

The exact WROOM module, development-board pinout and USB-UART bridge still
need to be confirmed by the user. In particular, do not infer that a bridge
supports 2 Mbaud. After a stable link at the initial rate, the firmware
supports `BAUD 1000000` and `BAUD 2000000`; otherwise keep 115200 or change
the SDK default and reflash. UART0 is also the console, so no native USB port
is assumed.

No servo GPIO is assigned in this experiment. Later PWM work must use six
free GPIOs explicitly confirmed for the actual board; the old
`elrs_servo.h` defaults are not a safe substitute.

## Build and flash

Use the VS Code integrated terminal/PowerShell workflow:

```bash
# Regenerate sdkconfig from the target defaults (4 MB flash, 115200 UART).
pio run -e esp32 -t clean
pio run -e esp32
pio run -e esp32 -t upload
pio device monitor -e esp32
```

PlatformIO stores the generated target configuration in `sdkconfig.esp32`.
If an old file already exists, rename or remove it before rebuilding;
`pio run -t clean` alone can leave the old baud rate in place.

The `esp32` PlatformIO environment selects `board = esp32dev`,
`board_upload.flash_size = 4MB`, `IDF_TARGET=esp32`, and
`sdkconfig.defaults.esp32` with `CONFIG_ESPTOOLPY_FLASHSIZE_4MB=y`. The linker
fragment
`targets/esp32/sram_guard.ld` keeps data/BSS/IRAM out of the reserved RF
aperture `[0x3ffe8000, 0x3fff8000)`.

## First UART RF check

Open the monitor at **115200 baud** (or the rate selected in
`sdkconfig.defaults.esp32`) and send CR- or LF-terminated commands:

```text
INFO
VERSION?
TRANSPORT?
LIMITS?
FREQ 2441
LPF AUTO
CAP16 16380 6
```

Expected information includes `ESP32SDR 6 burst 16380` and
`TRANSPORT UART 115200`. Rate code `6` is the hardware 16 MS/s clock. A
maximum snapshot contains 16380 complex pairs and lasts approximately
1024 us; it is not a continuous stream. `CAP20` sends packed 10-bit I/Q and
`CAP16` sends signed 8-bit I/Q. Both replies include a CRC32.

For a narrower analog-filter experiment, `LPF 127` selects the narrowest
code in the classic ESP32 table (approximately 12 MHz, not a calibrated 2 MHz
filter). `LPF AUTO` restores the PHY calibration. Check actual RF response
before relying on a narrow setting.

## HotRC snapshot diagnostic

After the raw UART capture path responds, select the known working HotRC
frequency and start a bounded run:

```text
FREQ 2441
LPF AUTO
HOTRC 5000
```

`HOTRC` without a duration uses 5000 ms. The accepted range is 1–60000 ms.
Send CR or LF while it is running to request an early stop. CRLF is treated
as one terminator, so its LF half is not a second stop request. Any other
host byte is treated as a stop request. `HOTRC?` prints the fixed diagnostic
parameters.
The previous LO is restored when the run ends.

The diagnostic prints lines similar to:

```text
[HOTRC-ESP32] snapshot RX ready ... PWM/BIND/FHSS=off ...
[CH] 2441M base=... err=... CH1=1470 CH2=1490 CH3=1000 CH4=1000 CH5=1000 CH6=1000
[STAT] 2441M IQ=... ok=... crc_fail=... cap_fail=... cap_us=...
HOTRCEND stopped=... IQ=... ok=... crc_fail=... cap_fail=...
```

### Live paired check on COM69 (2026-12-28)

A paired off/on run was performed on the classic ESP32 firmware already
running on COM69. Both phases used `FREQ 2441`, `LPF AUTO`, and
`GAIN HARDWARE`; the before/after queries were identical:
`GAIN HARDWARE -1 0 81 0` and `LPF -1 196 196`. Both CAP20 payloads were
40,950 bytes and passed their UART CRC checks (`53aa9364` off and `d23fb195`
on). These are separate snapshots, not the HOTRC snapshots in which the frame
was found.

With the external transmitter off, the bounded run ended with
`IQ=965 ok=0 crc_fail=0 cap_fail=0` and no `[CH]` line. With it on, the run
produced one payload-only frame:

```text
[CH] 2441M base=79 err=7/1 CH1=1505 CH2=1490 CH3=1000 CH4=1000 CH5=1000 CH6=1000
HOTRCEND stopped=0 IQ=857 ok=1 crc_fail=0 cap_fail=0
```

This is one live CRC-valid portable-DSSS decode on that firmware, with the off
control showing no decoded frame. It is not a measurement of continuous
reception, frame period, FHSS, BIND, or hardware PWM output. The channel values
are decoder diagnostics, not servo PWM measurements. The separate CAP20
snapshots did not yield a frame in the fixed offline decoder; they are not the
snapshots that produced the live `[CH]` line, so they neither independently
reproduce nor contradict that observation. S3 remains a separate, unvalidated
target.

### Why SyncWord is optional here

A complete frame with SyncWord is 1092 us, longer than the classic ESP32
maximum snapshot. The portable decoder can instead find the 26 DSSS symbols
containing `len`, `type`, payload and CRC: **832 bits / 832 us**. SyncWord is
therefore optional for CRC-validated channel recovery. A missing `sync=` field
is not itself a decode failure.

Snapshots still have gaps, and a payload can be split by the start/end of a
snapshot. Sparse `[CH]` output is expected; it is not evidence of a new
transmitter period. Do not infer an FHSS table, hopping period or a different
frequency from these logs. The documented capture frequency remains **2441
MHz** unless new RF evidence justifies a change.

## Validation order

1. Run the host test:

   ```bash
   gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
       hotrc_rx/tests/test_dsss_payload.c -lm \
       -o /tmp/test_dsss_payload && /tmp/test_dsss_payload
   ```

   It checks the packed IQ10 adapter against the int8 path and decodes a
   payload-only CENTER vector without SyncWord.
2. Build and flash the actual classic WROOM board; confirm `INFO`,
   `TRANSPORT?`, `LIMITS?` and a CRC-valid UART snapshot.
3. Check a known RF signal before attempting HotRC decoding. Verify capture
   length, sentinel errors, gain and analog filter settings.
4. Only after trustworthy `[CH]`/CRC output, consider the six-GPIO PWM design.
   BIND, FHSS and servo attachment remain disabled until separately specified
   and tested.

The classic ring/two-bank/second-core approach seen in external experiments is
not ported here. It requires its own memory, interrupt-watchdog and
sample-continuity validation and must not be assumed from the upstream burst
backend.
