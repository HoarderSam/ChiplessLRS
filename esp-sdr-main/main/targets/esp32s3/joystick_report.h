/* HID report of the USB joystick: eight axes and four buttons. Portable C. */
#pragma once

#include <stdint.h>

#define JOYSTICK_CHANNELS        12
#define JOYSTICK_REPORT_SIZE     17
#define JOYSTICK_DESCRIPTOR_SIZE 52

extern const uint8_t joystick_descriptor[]; /* JOYSTICK_DESCRIPTOR_SIZE bytes */

/* Channels are in CRSF units (172 to 1811 is 988 to 2012 us), 0 if not received yet. Channels 1
 * to 8 are the axes X, Y, Z, Rx, Ry, Rz and two sliders, 9 to 12 the buttons, in the order of
 * EdgeTX's classic joystick. A button is pressed in the upper position of a switch, not in the
 * middle one. */
void joystick_pack(uint8_t report[JOYSTICK_REPORT_SIZE], const uint16_t crsf[JOYSTICK_CHANNELS]);
/* Without a signal: sticks in the middle, throttle (channel 3) and switches low. */
void joystick_neutral(uint8_t report[JOYSTICK_REPORT_SIZE]);
