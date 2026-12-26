/* CRSF to a flight controller, for ELRSHOP on the ESP32-C3. Included by elrs_c3.h.
 *
 * GPIO21, the pin marked TX or 21, sends 420000 baud, 8N1, not inverted, as ExpressLRS receivers do.
 *
 * Every RC packet gives a channels frame. If the link is lost these stop, and the flight
 * controller applies its own failsafe. After a start they begin when every switch has been
 * received, or OUTPUT_PATIENCE_US after the first RC packet with the missing ones at 1000 us.
 * Link statistics go out ten times a second while the link is up. After a loss two more follow
 * with a link quality of zero.
 *
 * Frames go into the FIFO of the UART, so captures with interrupts masked do not disturb them. */
#include "crsf.h"
#include "driver/uart.h"

#define OUTPUT_GPIO        21
#define OUTPUT_PORT        UART_NUM_1
#define OUTPUT_BAUD        420000
#define OUTPUT_LINK_US     100000
#define OUTPUT_LOST_US     1000000 /* without a packet */
#define OUTPUT_PATIENCE_US 2000000

typedef struct {
    uint16_t channel[CRSF_CHANNELS]; /* 0: not received yet */
    int64_t first_us, link_us;
    unsigned farewells;
} output_t;
static output_t output;
static bool output_ready;

static bool output_begin(void) {
    memset(&output, 0, sizeof(output));
    if (output_ready) return true;
    const uart_config_t config = {.baud_rate = OUTPUT_BAUD,
                                  .data_bits = UART_DATA_8_BITS,
                                  .parity = UART_PARITY_DISABLE,
                                  .stop_bits = UART_STOP_BITS_1,
                                  .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
                                  .source_clk = UART_SCLK_DEFAULT};
    if (!uart_is_driver_installed(OUTPUT_PORT) && uart_driver_install(OUTPUT_PORT, 256, 0, 0, NULL, 0) != ESP_OK) return false;
    if (uart_param_config(OUTPUT_PORT, &config) != ESP_OK || !burst_gpio_claim(OUTPUT_GPIO)) return false;
    output_ready = uart_set_pin(OUTPUT_PORT, OUTPUT_GPIO, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) == ESP_OK;
    return output_ready;
}
/* New values are not 0. */
static void output_packet(const uint16_t fresh[ELRS_CHANNELS], int dbm, unsigned quality) {
    const int64_t now = esp_timer_get_time();
    bool complete = true;
    for (unsigned i = 0; i < ELRS_CHANNELS; i++) {
        if (fresh[i]) output.channel[i] = fresh[i];
        complete &= output.channel[i] != 0;
    }
    if (!output.first_us) output.first_us = now;
    if (!complete && now - output.first_us < OUTPUT_PATIENCE_US) return;
    uint16_t all[CRSF_CHANNELS];
    for (unsigned i = 0; i < CRSF_CHANNELS; i++)
        all[i] = output.channel[i] ? output.channel[i] : i < ELRS_CHANNELS ? CRSF_LOW : CRSF_MIDDLE;
    crsf_link_channels(all, dbm, quality);
    uint8_t frame[CRSF_CHANNELS_FRAME];
    crsf_channels_frame(frame, all);
    uart_tx_chars(OUTPUT_PORT, (const char *)frame, sizeof(frame));
}
/* Call often. heard_us is the time of the last packet, 0 before the first. */
static void output_link(int64_t heard_us, int dbm, unsigned quality, int snr) {
    const int64_t now = esp_timer_get_time();
    if (!heard_us || now - output.link_us < OUTPUT_LINK_US) return;
    if (now - heard_us < OUTPUT_LOST_US)
        output.farewells = 0;
    else if (output.farewells++ < 2)
        quality = 0;
    else {
        output.farewells = 2;
        return;
    }
    output.link_us = now;
    uint8_t frame[CRSF_LINK_FRAME];
    crsf_link_frame(frame, dbm, quality, snr);
    uart_tx_chars(OUTPUT_PORT, (const char *)frame, sizeof(frame));
}
