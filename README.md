# ChiplessRC-PWM — HotRC DS600 V3 (F-06A) Receiver on ESP32

Приёмник для 6-канального пульта **HotRC DS600 V3** (родной приёмник **F-06A**) на базе **ESP32-C3 / ESP32-S3** и экспериментального классического **ESP32 WROOM** с использованием встроенного Wi-Fi радио в режиме **SDR** (без внешнего RF-чипа).

---

## Структура репозитория

| Каталог / файл | Назначение |
|---|---|
| `hotrc_rx/` | Основная C11-библиотека декодера HotRC DS600 V3 (`hotrc_rx.h/.c`), fixed-point GFSK-демодулятор (`hotrc_gfsk_demod.h/.c`), адаптер Wi-Fi SDR (`hotrc_wifi_sdr_backend.h/.c`), 3 примера и host unit-тесты |
| `arduino/hotrc_rx/` | Отдельная папка библиотеки в формате **Arduino IDE 1.5+** (`src/`, `library.properties`, `keywords.txt`, `examples/`, `README.md`) |
| `esp-sdr-main/` | Компоненты **ESP-SDR** для низкоуровневого захвата сырых IQ-сэмплов на **ESP32-C3** и **ESP32-S3**, а также экспериментальный backend для классического **ESP32 WROOM** (через ESP-IDF / PlatformIO) |
| `docs/HOTRC_DS600_V3_PROTOCOL.md` | Полная спецификация восстановленного протокола HotRC DS600 V3 (4→32 DSSS, кадр, 6×11-bit, CRC-16, эталонные векторы) |
| `tools/hotrc_re/` | Руководство по реверс-инжинирингу протокола F-06A (`RE_GUIDE.md`) |
| `platformio.ini` | Конфиг **PlatformIO (`framework = espidf`)** для сборки под `esp32`, `esp32c3` и `esp32s3` |
| `docs/ESP32_WROOM_EXPERIMENTS.md` | Classic WROOM wiring, UART commands, snapshot limitations and validation order |

*(Исходные файлы ExpressLRS — `esp32c3-reader/`, `release/`, `web/` — удалены.)*

---

## Протокол HotRC DS600 V3 (F-06AT-V01 / F-06A) — исторические таблицы и статус проверки

Исторические таблицы кодовых слов, раскладка битов и эталонные векторы, а также
ограничения текущей проверки: **[`docs/HOTRC_DS600_V3_PROTOCOL.md`](docs/HOTRC_DS600_V3_PROTOCOL.md)**.

Ключевые исторические параметры (не являются новой живой валидацией; текущий
пересмотр разделяет исходники, host/offline-результаты и железную приёмку):

- **RF-трансивер (историческое предположение):** семейство `LT8900` / `LT8910` / `LT8920` (кварц **12.000 МГц**, GFSK `1 Mbps` в модели эфира)
- **Кодирование (историческая модель):** режим LT8910 **125 kbps** (`4 бита → 32 чипа` DSSS, подмножество кода `RM(1,5) / PN31`, расстояние Хэмминга **16/32** между любой парой из 16 рабочих кодовых слов; нибблы внутри байта `LSB-first`)
- **Формат portable DSSS:** `SyncWord 4 Б` (исторический TX SyncWord `39 01 09 E4`) + `4 бита` raw trailer `0x5` + `len = 0x0A` + `type = 0x80` + `9 Б payload` + `2 Б CRC-16 LE` (`1092 µs` целиком, `832 µs` без SyncWord)
- **Каналы portable DSSS:** **6 × 11-bit** little-endian + `6` нулевых бит padding (`pad = 0x00`), масштаб **`pwm_us = raw + 400`** (`600..1600` ↔ `1000..2000 µs`); legacy `hotrc_rx` использует отдельный формат 6 × 12 bit
- **CRC-16 portable decoder:** **CRC-16/CCITT (reflected)** — полином `0x1021` (`0x8408`), `refin=refout=true`, `init=0x0000`, `xorout=0x0000`, LE, по `11` байтам (`len` + `type` + `payload`); аппаратная принадлежность LT8910 требует отдельного подтверждения
- **Статус на ESP32-S3:** в `esp-sdr-main/main/targets/esp32s3/hotrc_s3.h` присутствует direct DSSS-путь с кодом вывода `[CH]` и `[STAT]`. Сохранённая SPI-таблица из 12 candidate-каналов явно подключена через `rcfg.protocol = hotrc_ds600_v3_protocol`; `s3_tune(2441)` остаётся начальной настройкой, а `hotrc_rx_poll()` вызывается независимо от готовности IQ-буфера. Новый `narrow_h_check` подтверждает все 12 номинальных несущих и период повторного визита ≈59.75 мс; candidate interval изменён на 5 мс (59.754/12), но порядок, dwell и синхронизация не подтверждены. Сдвиг −236 кГц не применяется к LO ESP32 автоматически. Сборка, прошивка и живой RF-тест S3 не выполнены. Живой S3 RF-приём, вывод **50 Гц LEDC PWM**, failsafe, привязка `SyncWord` и проверка на железе остаются следующим этапом.

*(Ранние заметки по SPI/SDR: `MCU FT32F030K8BU7`, усилитель `AT2401C`, `BIND`-канал `2431 МГц` (`0x1D`) / `2435 МГц` (`0x21`), `BIND SyncWord 0x12345678` — подлежат перекрёстной проверке в железе. В текущих исходниках есть расхождение между макросом `0x1D` и комментарием backend `0x21`; см. protocol doc.)*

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

# Classic ESP32 WROOM (experimental, UART0 snapshot backend, 4 MB flash)
pio run -e esp32 -t clean
pio run -e esp32
pio run -e esp32 -t upload
pio device monitor -e esp32
```

Classic WROOM profile uses **4 MB flash**, UART0 `GPIO1 TX / GPIO3 RX`,
initially **115200 baud, 8N1**. Confirm the exact board and USB-UART bridge
before flashing; see
[`docs/ESP32_WROOM_EXPERIMENTS.md`](docs/ESP32_WROOM_EXPERIMENTS.md). It is a
bounded snapshot experiment, **not continuous capture**. The HotRC command can
decode the 832-bit payload without SyncWord; PWM, BIND, FHSS and servo output
remain disabled. The S3 is not part of this experiment and must not be
soldered.

### Host unit-тесты (`gcc`, без платы)
```bash
gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/src/hotrc_rx.c hotrc_rx/tests/test_hotrc_rx.c \
    -o /tmp/test_hotrc_rx && /tmp/test_hotrc_rx

gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/src/hotrc_rx.c hotrc_rx/src/hotrc_gfsk_demod.c \
    hotrc_rx/src/hotrc_wifi_sdr_backend.c hotrc_rx/tests/test_hop.c \
    -o /tmp/test_hop && /tmp/test_hop

gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/src/hotrc_rx.c hotrc_rx/src/hotrc_gfsk_demod.c \
    hotrc_rx/src/hotrc_wifi_sdr_backend.c hotrc_rx/tests/test_gfsk_demod.c \
    -lm -o /tmp/test_gfsk_demod && /tmp/test_gfsk_demod

gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/tests/test_dsss_payload.c -lm \
    -o /tmp/test_dsss_payload && /tmp/test_dsss_payload

gcc -Wall -Wextra -Werror -std=c11 -Ihotrc_rx/include \
    hotrc_rx/tests/test_slot_track.c \
    -o /tmp/test_slot_track && /tmp/test_slot_track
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
