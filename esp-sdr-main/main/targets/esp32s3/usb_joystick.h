/* USB device of the joystick firmware: a HID joystick and a serial port for commands.
 *
 * It uses USB OTG through TinyUSB in place of USB Serial/JTAG, because the chip has one USB PHY.
 * Captures mask interrupts for up to 5 ms, or 40 ms while looking for the transmitter, but every
 * step of a control transfer needs the interrupt and usb_joystick_poll(). So the receiver starts
 * only when the host has finished its setup (usb_joystick_settled) and gives way when the host
 * starts over. A joystick report only has to be queued between two captures: the hardware then
 * answers the host by itself. There is no USB task, because it could delay a capture. */
#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "joystick_report.h"

/* Call first. After several starts in a row that did not last, this restarts into flashing mode,
 * because the usual automatic reset cannot reach a board with this firmware. */
void usb_joystick_guard(void);
/* Takes the USB pins from USB Serial/JTAG. */
bool usb_joystick_start(void);
/* Call often. */
void usb_joystick_poll(void);
/* A host has configured the device. */
bool usb_joystick_mounted(void);
/* The same, and its requests have ended. */
bool usb_joystick_settled(void);
/* Has a request arrived within the last 30 ms? More usually follow. */
bool usb_joystick_busy(void);

/* Only the newest report is kept if the host has not fetched the last one. */
void usb_joystick_send(const uint8_t report[JOYSTICK_REPORT_SIZE]);

/* The serial port. Writing takes what fits now. */
size_t usb_joystick_read(void *data, size_t size);
size_t usb_joystick_write(const void *data, size_t size);
bool usb_joystick_waiting(void);

/* BOOTLOADER restarts into the ROM's flashing mode, as a USB Serial/JTAG device. ELRSOUT? tells
 * this firmware from the one with servo outputs, which answers ERR command. */
bool usb_joystick_command(const char *line, void (*reply)(const char *));
void usb_joystick_bootloader(void);
