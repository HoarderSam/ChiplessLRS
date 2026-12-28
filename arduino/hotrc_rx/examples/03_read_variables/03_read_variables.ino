/**
 * Example 03: Reading Commands into Application Variables
 *
 * Demonstrates storing the 6 HotRC channels directly into plain C variables
 * (normalized floats -1.0..+1.0, switches bool, etc.) for custom robot,
 * rover, boat, or lighting logic.
 */

#include <Arduino.h>
#include "hotrc_rx.h"

/* Application control variables updated from RC link */
static float g_steering = 0.0f;    /* CH1: -1.0 (left) .. +1.0 (right) */
static float g_throttle = 0.0f;    /* CH2: -1.0 (rev)  .. +1.0 (fwd)   */
static bool  g_lights_on = false;  /* CH3: latching toggle              */
static float g_aux4 = 0.0f;        /* CH4: -1.0 .. +1.0                 */
static float g_aux5 = 0.0f;        /* CH5: -1.0 .. +1.0                 */
static float g_aux6 = 0.0f;        /* CH6: -1.0 .. +1.0                 */

static hotrc_rx_t g_rx;
static uint32_t g_last_log_ms = 0;

static float raw_to_norm(uint16_t raw)
{
    return ((float)raw - (float)HOTRC_RAW_CENTER) / (float)HOTRC_RAW_CENTER;
}

void setup()
{
    Serial.begin(115200);

    hotrc_rx_config_t cfg;
    hotrc_rx_default_config(&cfg);
    /* Attach your RF backend here once Phase 0 RE is complete:
     *   cfg.backend = &wifi_sdr_gfsk_backend;
     */

    hotrc_rx_init(&g_rx, &cfg);
}

void loop()
{
    uint32_t now_ms = millis();
    hotrc_rx_poll(&g_rx, now_ms);

    hotrc_channels_t ch;
    if (hotrc_rx_get_channels(&g_rx, &ch) && hotrc_rx_is_linked(&g_rx)) {
        g_steering  = raw_to_norm(ch.raw[0]);
        g_throttle  = raw_to_norm(ch.raw[1]);
        g_lights_on = (ch.pwm_us[2] > 1500);
        g_aux4      = raw_to_norm(ch.raw[3]);
        g_aux5      = raw_to_norm(ch.raw[4]);
        g_aux6      = raw_to_norm(ch.raw[5]);
    } else {
        /* Safe neutral outputs when searching or in failsafe */
        g_steering = 0.0f;
        g_throttle = 0.0f;
        g_lights_on = false;
    }

    if (now_ms - g_last_log_ms >= 250) {
        g_last_log_ms = now_ms;
        Serial.printf("steer=%.2f thr=%.2f lights=%d aux=%.2f/%.2f/%.2f (%s)\n",
                      g_steering, g_throttle, g_lights_on ? 1 : 0,
                      g_aux4, g_aux5, g_aux6,
                      hotrc_state_name(hotrc_rx_get_state(&g_rx)));
    }
}
