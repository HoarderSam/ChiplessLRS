<div align="center">
  <img src="assets/logo.webp" alt="Hoarder Aerospace ChiplessLRS animated logo" width="640" />

  <p><strong>An ExpressLRS receiver with no radio chip</strong></p>
  <p>An ESP32 receives ExpressLRS 2.4 GHz packets with its own Wi-Fi radio.<br>The XIAO ESP32-S3 drives six servos, the ESP32-C3 SuperMini feeds a flight controller.</p>

  <p>
    <a href="https://www.youtube.com/@hoardersam10"><img src="https://img.shields.io/badge/YouTube-Channel-FF0000?logo=youtube&amp;logoColor=white" alt="YouTube channel" /></a>
    <img src="https://img.shields.io/badge/chip-ESP32--S3%20%7C%20ESP32--C3-111111" alt="ESP32-S3 and ESP32-C3" />
    <img src="https://img.shields.io/badge/input-ELRS%203.x-6f42c1" alt="ELRS 3.x" />
    <img src="https://img.shields.io/badge/output-PWM%20%7C%20CRSF-orange" alt="PWM and CRSF" />
  </p>

  <p>
    <img src="assets/banner.jpg" alt="A standard ExpressLRS receiver with two chips next to ChiplessLRS on a XIAO ESP32-S3 with one chip" width="100%" />
  </p>

  <p><strong>The only hardware you need:</strong> <a href="https://link.amazon/B0fY0fiEX">Seeed Studio XIAO ESP32-S3 on Amazon</a>, or an ESP32-C3 SuperMini board</p>
</div>

---

## What it is

ExpressLRS receivers normally pair a microcontroller with a dedicated LoRa radio chip.
ChiplessLRS has none: the ESP32 captures raw samples from its own 2.4 GHz Wi-Fi receiver,
demodulates the LoRa packets in software and follows the transmitter's frequency hopping.

- Binds to an ExpressLRS 3.x transmitter with your binding phrase
- Starts receiving by itself at power-up, no PC needed
- The board's LED is on while packets arrive
- A watchdog restarts the board if the receiver hangs

There are two versions:

| | XIAO ESP32-S3 | ESP32-C3 SuperMini |
| --- | --- | --- |
| Output | Channels 1 to 6 as 50 Hz servo PWM | CRSF to a flight controller, all 12 channels |
| Signal loss | Servos go to the failsafe positions below | CRSF channels stop, so the flight controller applies its failsafe |
| Telemetry to the radio | None, it only receives | Link quality, signal strength and SNR |
| Telemetry ratio it was tested with | 1:2 | 1:64 |

**Transmitter settings:** ExpressLRS 3.x, 2.4 GHz, 250 Hz packet rate, Wide switch mode, and the
telemetry ratio from the table.

## Wiring

### ESP32-S3: servos

| Channel | XIAO pin | On signal loss |
| --- | --- | --- |
| 1 | D0 | 1500 µs |
| 2 | D1 | 1500 µs |
| 3 (throttle) | D2 | 988 µs |
| 4 | D3 | 1500 µs |
| 5 | D4 | 1500 µs |
| 6 | D5 | 1500 µs |

Power the servos from their own 5 V supply and connect its ground to the XIAO's GND.

### ESP32-C3: flight controller

| SuperMini pin | Flight controller |
| --- | --- |
| 5V | 5V |
| G | GND |
| TX or 21 (GPIO21) | RX pad of a free UART |
| RX or 20 (GPIO20) | TX pad of the same UART |

Set that UART to serial receiver with the CRSF protocol, 420000 baud, not inverted. Channel 15
carries the link quality and channel 16 the signal strength.

- Do not connect USB while the flight controller powers the board. Many SuperMini boards connect
  the 5V pin straight to USB.
- The firmware does not read the RX pin yet, so data from the flight controller, such as the
  battery voltage, is not passed on to the radio.
- The C3 answers the radio by transmitting with its Wi-Fi hardware, at reduced power. It also
  radiates a weaker carrier 4 MHz below the channel. `ELRSTLM OFF` makes it receive only.

## Flash your own board

### In your browser

Open the **[ChiplessLRS web flasher](https://hoardersam.github.io/ChiplessLRS/)** in desktop Chrome, Edge or Opera,
plug in the board and click **Install ChiplessLRS**. It detects the chip. The same page stores your binding phrase,
so no serial terminal is needed. Use **Update firmware** later to keep your binding.

### With esptool

1. Install esptool: `pip install esptool`
2. Plug in the board over USB-C and flash the full image (replace COM4 with your port).
   ESP32-S3:

   ```
   python -m esptool --chip esp32s3 --port COM4 write-flash 0x0 release/ChiplessLRS-full.bin
   ```

   ESP32-C3:

   ```
   python -m esptool --chip esp32c3 --port COM4 write-flash 0x0 release/ChiplessLRS-C3-full.bin
   ```

3. Open a serial terminal on the same port, with newline line endings, and enter your binding phrase:

   ```
   ELRSPHRASE your binding phrase
   ```

   The board answers `OK`. Switch on your transmitter: the LED should light up within about 20 seconds.

To update later without losing your binding, flash only the app:
`write-flash 0x10000 release/ChiplessLRS-app.bin`, or `ChiplessLRS-C3-app.bin` for the ESP32-C3.

| Serial command | What it does |
| --- | --- |
| `ELRSPHRASE <phrase>` | Store the binding phrase |
| `ELRSUID?` | Is a binding stored? |
| `ELRSUID CLEAR` | Forget the binding |
| `ELRSTLM ON`, `ELRSTLM OFF`, `ELRSTLM?` | ESP32-C3 only: send telemetry to the radio, on by default |

## Build it yourself

Install [ESP-IDF 6.2](https://docs.espressif.com/projects/esp-idf/en/latest/esp32s3/get-started/),
then in `esp-sdr-main`, for the ESP32-S3:

```
idf.py -DIDF_TARGET=esp32s3 "-DSDKCONFIG_DEFAULTS=sdkconfig.defaults;sdkconfig.defaults.iqb" build
```

Flash `build/esp_sdr.bin` to 0x10000 as above. The second defaults file turns on the PSRAM that
the receiver needs.

For the ESP32-C3:

```
idf.py -B build-c3 -DSDKCONFIG=build-c3/sdkconfig -DIDF_TARGET=esp32c3 build
```

Flash `build-c3/esp_sdr.bin` to 0x10000. The released C3 image was built with GCC 14 and newlib.
The toolchain that ESP-IDF 6.2 installs has not been tried for it.

<details>
<summary>SHA-256 of the images</summary>

```
ee1547ec67fb52654dfa293538c6572a6b395d1d78405980713d8c1ee29c98d5  ChiplessLRS-full.bin
cf287cb85936b996e94e2df30f5042a0e76fd1404f9d8ab05ee547104ca0d7d7  ChiplessLRS-app.bin
5e7168b3e89ad702f47a1e8ece6214ceb2889310ca89b69397f33fbd8bf02773  ChiplessLRS-C3-full.bin
2be4faac0e59e69ee478c38ba3c9b236cacc4f65937914d80aa356e9d9e1ce05  ChiplessLRS-C3-app.bin
```
</details>

## Reading a radio with an ESP32-C3

[![ESP32-C3 reader receiving a LiteRadio 3](esp32c3-reader/docs/demo.webp)](esp32c3-reader/)

[esp32c3-reader/](esp32c3-reader/) shows a radio's sticks, switches and raw packets live on a computer.
It is a bench tool, separate from the receivers described here.

## Repository

| Folder | Contents |
| --- | --- |
| [esp-sdr-main/](esp-sdr-main/) | Firmware source; the receivers are in `main/targets/esp32s3/` and `main/targets/esp32c3/` |
| [release/](release/) | Firmware images |
| [web/](web/) | Browser flasher, published to GitHub Pages; preview it with `python web/serve.py` |
| [esp32c3-reader/](esp32c3-reader/) | Live radio reader with raw packets and a simulated drone, for a computer with an ESP32-C3. Tested with a LiteRadio 3 |

## Credits

Built on [ESP-SDR](https://espargos.net/espsdr/) by ESPARGOS, which turns the ESP32's Wi-Fi
receiver into a software-defined radio. The protocol follows the
[ExpressLRS](https://github.com/ExpressLRS/ExpressLRS) 3.5.5 source, and the LoRa coding tables
were checked against [gr-lora_sdr](https://github.com/tapparelj/gr-lora_sdr). The ESP32-C3 receiver
records with the two-bank method of the [ESP32-C3 reader](esp32c3-reader/) by misaelzapata, and its
transmitter follows the register use of [esp32-iq-tx](https://github.com/whstudio123/esp32-iq-tx).
ChiplessLRS is not affiliated with the ExpressLRS project.

Developed with help from ChatGPT Codex and Claude.

As an Amazon Associate I earn from qualifying purchases.

## License

GPL-3.0, see [LICENSE](LICENSE). ESP-SDR is licensed under the GPL-3.0,
and ChiplessLRS is a modified version of it, changed in December 2026, under the same license.
