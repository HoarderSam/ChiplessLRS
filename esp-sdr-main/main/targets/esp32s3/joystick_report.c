/* See joystick_report.h. */
#include "joystick_report.h"

#define AXES   8
#define LOW    172
#define HIGH   1811
#define TOP    2047
#define MIDDLE 1024
/* Half way between the middle (992 to 1004) and the upper position (1792) of a switch. */
#define PRESSED 1395

const uint8_t joystick_descriptor[] = {
    0x05, 0x01,       /* Usage Page (Generic Desktop) */
    0x09, 0x04,       /* Usage (Joystick) */
    0xa1, 0x01,       /* Collection (Application) */
    0x15, 0x00,       /*   Logical Minimum (0) */
    0x26, 0xff, 0x07, /*   Logical Maximum (2047) */
    0x75, 0x10,       /*   Report Size (16) */
    0x95, 0x08,       /*   Report Count (8) */
    0x09, 0x30,       /*   Usage (X) */
    0x09, 0x31,       /*   Usage (Y) */
    0x09, 0x32,       /*   Usage (Z) */
    0x09, 0x33,       /*   Usage (Rx) */
    0x09, 0x34,       /*   Usage (Ry) */
    0x09, 0x35,       /*   Usage (Rz) */
    0x09, 0x36,       /*   Usage (Slider) */
    0x09, 0x36,       /*   Usage (Slider) */
    0x81, 0x02,       /*   Input (Data, Variable, Absolute) */
    0x05, 0x09,       /*   Usage Page (Button) */
    0x19, 0x01,       /*   Usage Minimum (1) */
    0x29, 0x04,       /*   Usage Maximum (4) */
    0x25, 0x01,       /*   Logical Maximum (1) */
    0x75, 0x01,       /*   Report Size (1) */
    0x95, 0x04,       /*   Report Count (4) */
    0x81, 0x02,       /*   Input (Data, Variable, Absolute) */
    0x95, 0x04,       /*   Report Count (4) */
    0x81, 0x03,       /*   Input (Constant): fills the byte */
    0xc0,             /* End Collection */
};
_Static_assert(sizeof(joystick_descriptor) == JOYSTICK_DESCRIPTOR_SIZE, "JOYSTICK_DESCRIPTOR_SIZE is wrong");

static void put_axis(uint8_t *report, unsigned i, unsigned value) {
    report[2 * i] = (uint8_t)value;
    report[2 * i + 1] = (uint8_t)(value >> 8);
}

void joystick_pack(uint8_t report[JOYSTICK_REPORT_SIZE], const uint16_t crsf[JOYSTICK_CHANNELS]) {
    for (unsigned i = 0; i < AXES; i++) {
        const unsigned v = crsf[i] < LOW ? LOW : crsf[i] > HIGH ? HIGH : crsf[i];
        put_axis(report, i, ((v - LOW) * TOP + (HIGH - LOW) / 2) / (HIGH - LOW)); /* 992 becomes 1024 */
    }
    report[2 * AXES] = 0;
    for (unsigned i = AXES; i < JOYSTICK_CHANNELS; i++)
        report[2 * AXES] |= (uint8_t)((crsf[i] > PRESSED) << (i - AXES));
}

void joystick_neutral(uint8_t report[JOYSTICK_REPORT_SIZE]) {
    for (unsigned i = 0; i < AXES; i++) put_axis(report, i, i < 4 && i != 2 ? MIDDLE : 0);
    report[2 * AXES] = 0;
}
