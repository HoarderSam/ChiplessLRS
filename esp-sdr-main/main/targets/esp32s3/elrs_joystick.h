/* USB joystick output for ELRSHOP. Included by elrs_follow.h, which describes the interface.
 *
 * Every RC packet gives one report. One second after the last one, and at the end of a run, the
 * sticks go to the middle and the throttle and switches low. */
#include "usb_joystick.h"

#define OUTPUT_ERROR        "ERR joystick\n"
#define JOYSTICK_TIMEOUT_US 1000000
#define JOYSTICK_REPEAT_US  100000

static int64_t joystick_us; /* last RC packet, 0 before the first of a run */

static void joystick_release(void) {
    uint8_t report[JOYSTICK_REPORT_SIZE];
    joystick_neutral(report);
    usb_joystick_send(report);
}
static bool output_begin(void) {
    joystick_us = 0;
    return true;
}
static void output_packet(uint16_t channel[ELRS_CHANNELS], const uint8_t data[8], uint8_t nonce, unsigned denominator,
                          bool hybrid) {
    uint8_t report[JOYSTICK_REPORT_SIZE];
    elrs_channels_crsf(data, nonce, denominator, hybrid, channel);
    joystick_pack(report, channel);
    usb_joystick_send(report);
    joystick_us = esp_timer_get_time();
}
static void output_poll(void) {
    usb_joystick_poll();
    if (!joystick_us || esp_timer_get_time() - joystick_us < JOYSTICK_TIMEOUT_US) return;
    joystick_release();
    joystick_us += JOYSTICK_REPEAT_US;
}
static void output_end(void) {
    if (joystick_us) joystick_release();
}
