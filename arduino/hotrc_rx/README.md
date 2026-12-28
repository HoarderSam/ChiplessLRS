# hotrc_rx (Arduino IDE Library)

Библиотека для **Arduino IDE** (формат 1.5+, `src/` + `library.properties` + `keywords.txt` + `examples/`) для приёмника **HotRC DS600 V3 (F-06A)** на классическом **ESP32 (WROOM/WROVER)**.

## Установка

### Вариант 1: Копирование папки
Скопируйте папку `arduino/hotrc_rx/` в каталог библиотек Arduino IDE:
- Windows: `Документы\Arduino\libraries\hotrc_rx`
- Linux: `~/Arduino/libraries/hotrc_rx`
- macOS: `~/Documents/Arduino/libraries/hotrc_rx`

Перезапустите Arduino IDE.

### Вариант 2: Установка из ZIP
Упакуйте папку `hotrc_rx` в архив `hotrc_rx.zip` и выберите в меню:
**Скетч → Подключить библиотеку → Добавить .ZIP библиотеку…**

## Примеры (`Файл → Примеры → hotrc_rx`)
- `01_serial_monitor` — вывод состояния линка, RSSI, значений `raw (0..4095)` и `us (500..2500)` в Serial Monitor.
- `02_pwm_servo` — вывод 6× PWM Servo (50 Гц, 500–2500 мкс) через LEDC на пины `16, 17, 18, 19, 21, 22`.
- `03_read_variables` — запись команд в переменные (`g_steering`, `g_throttle`, `g_lights_on`, `g_aux4..6`).

## Примечание про кнопку BIND
Короткое нажатие `BOOT` (`GPIO0`) во время работы запускает режим `BIND`. Не удерживайте `BOOT` при подаче питания — это переводит ESP32 в режим прошивки.
