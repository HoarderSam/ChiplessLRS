/**
 * Example 01: Serial Terminal Monitor
 *
 * Reads all 6 channels from hotrc_rx and prints:
 *  - link state (SEARCHING / BINDING / LINKED / FAILSAFE)
 *  - raw 12-bit values (0..4095)
 *  - PWM pulse widths (500..2500 us)
 *  - RSSI %
 *
 * Short press BOOT button (GPIO0) at runtime to enter BIND mode.
 * (Do NOT hold BOOT while powering on — that enters ESP32 download mode.)
 */

#include <Arduino.h>
#include "hotrc_rx.h"

#ifndef HOTRC_LED_PIN
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(ARDUINO_ESP32C3_DEV)
#define HOTRC_LED_PIN         8   /* ESP32-C3 SuperMini blue LED */
#define HOTRC_LED_ACTIVE_LOW  1
#elif defined(LED_BUILTIN)
#define HOTRC_LED_PIN         LED_BUILTIN
#define HOTRC_LED_ACTIVE_LOW  0
#else
#define HOTRC_LED_PIN         2   /* Classic ESP32 devkit LED */
#define HOTRC_LED_ACTIVE_LOW  0
#endif
#endif

static hotrc_rx_t g_rx;
static uint32_t g_last_print_ms = 0;
static bool g_last_boot_pressed = false;

static void set_led(bool on)
{
#if HOTRC_LED_ACTIVE_LOW
    digitalWrite(HOTRC_LED_PIN, on ? LOW : HIGH);
#else
    digitalWrite(HOTRC_LED_PIN, on ? HIGH : LOW);
#endif
}

static void update_status_led(hotrc_link_state_t state, uint32_t now_ms)
{
    switch (state) {
        case HOTRC_STATE_LINKED:
            set_led(true);                          /* Solid ON */
            break;
        case HOTRC_STATE_BINDING:
            set_led(((now_ms / 100) % 2) == 0);     /* Fast blink */
            break;
        case HOTRC_STATE_SEARCHING:
        case HOTRC_STATE_FAILSAFE:
            set_led(((now_ms / 500) % 2) == 0);     /* Slow blink */
            break;
        default:
            set_led(false);
            break;
    }
}

static void on_state_change(hotrc_link_state_t state, void *user_ctx)
{
    (void)user_ctx;
    Serial.printf("[HOTRC] State -> %s\n", hotrc_state_name(state));
}

void setup()
{
    Serial.begin(115200);
    delay(300);

    pinMode(HOTRC_DEFAULT_BIND_GPIO, INPUT_PULLUP);
    pinMode(HOTRC_LED_PIN, OUTPUT);
    set_led(false);

    hotrc_rx_config_t cfg;
    hotrc_rx_default_config(&cfg);
    cfg.on_state = on_state_change;
    /*
     * Attach your RF backend here (e.g. hotrc_wifi_sdr_backend wired to
     * ESP-SDR IQ capture on ESP32-C3/S3, or LT89xx SPI):
     *   cfg.backend = &wifi_sdr_gfsk_backend;
     *   cfg.protocol = hotrc_ds600_v3_protocol;
     */

    int rc = hotrc_rx_init(&g_rx, &cfg);
    if (rc != 0) {
        Serial.printf("[HOTRC] Init failed: %d\n", rc);
    } else {
        Serial.printf("[HOTRC] Ready. BIND=GPIO%d, LED=GPIO%d. Short-press BOOT to start BIND.\n",
                      HOTRC_DEFAULT_BIND_GPIO, HOTRC_LED_PIN);
    }
}

void loop()
{
    uint32_t now_ms = millis();

    /* Runtime BIND trigger via BOOT button (active LOW) */
    bool pressed = (digitalRead(HOTRC_DEFAULT_BIND_GPIO) == LOW);
    if (pressed && !g_last_boot_pressed) {
        hotrc_rx_start_bind(&g_rx, now_ms);
    }
    g_last_boot_pressed = pressed;

    hotrc_rx_poll(&g_rx, now_ms);
    update_status_led(hotrc_rx_get_state(&g_rx), now_ms);

    if (now_ms - g_last_print_ms >= 100) {
        g_last_print_ms = now_ms;
        hotrc_channels_t ch;
        hotrc_rx_get_channels(&g_rx, &ch);

        Serial.printf("[%s] RSSI=%3u%% | ",
                      hotrc_state_name(hotrc_rx_get_state(&g_rx)),
                      ch.rssi_pct);
        for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
            Serial.printf("CH%d:%4u(%4uus) ", i + 1, ch.raw[i], ch.pwm_us[i]);
        }
        Serial.println();
    }
}
