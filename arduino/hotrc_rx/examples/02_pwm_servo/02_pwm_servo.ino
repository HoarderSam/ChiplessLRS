/**
 * Example 02: 6-Channel PWM Servo Output on Classic ESP32 (LEDC)
 *
 * Outputs 50 Hz RC servo PWM (500..2500 us) on 6 GPIO pins using the
 * ESP32 hardware LEDC peripheral.
 *
 * Default pin mapping (safe output GPIOs on ESP32-WROOM/WROVER):
 *   CH1 -> GPIO 16
 *   CH2 -> GPIO 17
 *   CH3 -> GPIO 18
 *   CH4 -> GPIO 19
 *   CH5 -> GPIO 21
 *   CH6 -> GPIO 22
 */

#include <Arduino.h>
#include "hotrc_rx.h"

static const int SERVO_PINS[HOTRC_CHANNEL_COUNT] = { 16, 17, 18, 19, 21, 22 };
static const uint32_t PWM_FREQ_HZ  = 50;      /* 20 ms period */
static const uint8_t  PWM_RES_BITS = 16;      /* 65536 ticks per 20 ms */
static const uint32_t PERIOD_US    = 20000;

static hotrc_rx_t g_rx;
static bool g_last_boot_pressed = false;

static void write_servo_us(int ch_idx, uint16_t pulse_us)
{
    if (ch_idx < 0 || ch_idx >= HOTRC_CHANNEL_COUNT) {
        return;
    }
    if (pulse_us < HOTRC_PWM_MIN_US) pulse_us = HOTRC_PWM_MIN_US;
    if (pulse_us > HOTRC_PWM_MAX_US) pulse_us = HOTRC_PWM_MAX_US;

    uint32_t max_duty = (1UL << PWM_RES_BITS) - 1;
    uint32_t duty = ((uint32_t)pulse_us * max_duty) / PERIOD_US;

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
    ledcWrite(SERVO_PINS[ch_idx], duty);
#else
    ledcWrite(ch_idx, duty);
#endif
}

static void on_channels_update(const hotrc_channels_t *ch, void *user_ctx)
{
    (void)user_ctx;
    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        write_servo_us(i, ch->pwm_us[i]);
    }
}

void setup()
{
    Serial.begin(115200);
    pinMode(HOTRC_DEFAULT_BIND_GPIO, INPUT_PULLUP);

    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
        ledcAttach(SERVO_PINS[i], PWM_FREQ_HZ, PWM_RES_BITS);
#else
        ledcSetup(i, PWM_FREQ_HZ, PWM_RES_BITS);
        ledcAttachPin(SERVO_PINS[i], i);
#endif
        write_servo_us(i, HOTRC_PWM_CENTER_US);
    }

    hotrc_rx_config_t cfg;
    hotrc_rx_default_config(&cfg);
    cfg.on_channels = on_channels_update;
    /* Set your RF backend here once Phase 0 RE is complete:
     *   cfg.backend = &wifi_sdr_gfsk_backend;
     */

    hotrc_rx_init(&g_rx, &cfg);
    Serial.println("[HOTRC] 6-ch PWM servo output initialized.");
}

void loop()
{
    uint32_t now_ms = millis();

    bool pressed = (digitalRead(HOTRC_DEFAULT_BIND_GPIO) == LOW);
    if (pressed && !g_last_boot_pressed) {
        hotrc_rx_start_bind(&g_rx, now_ms);
    }
    g_last_boot_pressed = pressed;

    hotrc_rx_poll(&g_rx, now_ms);

    /* Ensure failsafe center values are written if link drops */
    if (hotrc_rx_get_state(&g_rx) == HOTRC_STATE_FAILSAFE) {
        for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
            write_servo_us(i, HOTRC_PWM_CENTER_US);
        }
    }
}
