# ChiplessRC-PWM — HotRC DS600 V3 (F-06A) Receiver on ESP32

Приёмник для 6-канального пульта **HotRC DS600 V3** (родной приёмник **F-06A**) на базе **ESP32-C3 / ESP32-S3** (и задел под классический ESP32) с использованием встроенного Wi-Fi радио в режиме **SDR** (без внешнего RF-чипа).

---

## Структура репозитория

| Каталог / файл | Назначение |
|---|---|
| `hotrc_rx/` | Основная C11-библиотека декодера HotRC DS600 V3 (`hotrc_rx.h/.c`), fixed-point GFSK-демодулятор (`hotrc_gfsk_demod.h/.c`), адаптер Wi-Fi SDR (`hotrc_wifi_sdr_backend.h/.c`), 3 примера и host unit-тесты |
| `arduino/hotrc_rx/` | Отдельная папка библиотеки в формате **Arduino IDE 1.5+** (`src/`, `library.properties`, `keywords.txt`, `examples/`, `README.md`) |
| `esp-sdr-main/` | Компоненты **ESP-SDR** для низкоуровневого захвата сырых IQ-сэмплов на **ESP32-C3** и **ESP32-S3** (используются через ESP-IDF / PlatformIO) |
| `tools/hotrc_re/` | Руководство по реверс-инжинирингу протокола F-06A (`RE_GUIDE.md`) |
| `platformio.ini` | Конфиг **PlatformIO (`framework = espidf`)** для сборки под `esp32c3` и `esp32s3` |

*(Исходные файлы ExpressLRS — `esp32c3-reader/`, `release/`, `web/` — удалены.)*

---

## Восстановленные параметры протокола HotRC DS600 V3 (F-06A)

Получены из SPI-дампов логического анализатора с реального приёмника **F-06A**:

- **MCU на плате:** `FMD FT32F030K8BU7` (QFN-32)
- **Усилитель:** `AT2401C` (PA+LNA+switch)
- **RF-трансивер:** семейство `LT8900` / `LT8910` / `LT8920` (кварц **12.000 МГц**, **SPI Mode 1 / CPHA=1**)
- **BIND-канал:** `0x21` (`2402 + 33 = 2435 МГц`)
- **BIND SyncWord:** `reg 0x27 = 0x1234`, `reg 0x24 = 0x5678` (`0x12345678`)
- **Рабочий пакет:** `10` байт (FIFO len `0x0A`), заголовок `0x80`, **200 Гц** (каждые `5.0 мс`), 6 × 12-битных каналов (`0..4095` ↔ `500..2500 µs`)

---

## Сборка и запуск

### PlatformIO (`framework = espidf`) — для Chipless Wi-Fi SDR
```bash
# ESP32-C3 (SuperMini / DevKit)
pio run -e esp32c3
pio run -e esp32c3 -t upload
pio device monitor -e esp32c3

# ESP32-S3
pio run -e esp32s3
pio run -e esp32s3 -t upload
pio device monitor -e esp32s3
```

### Host unit-тесты (`gcc`, без платы)
```bash
gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/src/hotrc_rx.c hotrc_rx/tests/test_hotrc_rx.c \
    -o /tmp/test_hotrc_rx && /tmp/test_hotrc_rx

gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/src/hotrc_rx.c hotrc_rx/src/hotrc_gfsk_demod.c \
    hotrc_rx/src/hotrc_wifi_sdr_backend.c hotrc_rx/tests/test_gfsk_demod.c \
    -lm -o /tmp/test_gfsk_demod && /tmp/test_gfsk_demod
```

### Arduino IDE
Скопируйте `arduino/hotrc_rx/` в каталог библиотек Arduino IDE (`Документы/Arduino/libraries/hotrc_rx`).
Поддерживаются примеры: `01_serial_monitor`, `02_pwm_servo`, `03_read_variables`.

---

## Пины по умолчанию (автовыбор)

| Плата | Кнопка `BIND` (`BOOT`) | Встроенный `LED` |
|---|---|---|
| **ESP32-C3 / C2** (SuperMini) | `GPIO9` | `GPIO8` (`active LOW`) |
| **ESP32 / ESP32-S3** | `GPIO0` | `LED_BUILTIN` / `GPIO2` (`active HIGH`) |

Режимы мигания LED: `SEARCHING`/`FAILSAFE` — медленное (`500 мс`), `BINDING` — частое (`100 мс`), `LINKED` — горит постоянно.
