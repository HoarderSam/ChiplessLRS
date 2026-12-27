/* TinyUSB settings of the joystick firmware: one serial port and one HID device. */
#pragma once
#define CFG_TUSB_RHPORT0_MODE   (OPT_MODE_DEVICE | OPT_MODE_FULL_SPEED)
#define CFG_TUSB_OS             OPT_OS_FREERTOS
#define CFG_TUSB_DEBUG          0
#define CFG_TUD_ENABLED         1
#define CFG_TUD_CDC             1
#define CFG_TUD_HID             1
#define CFG_TUD_CDC_RX_BUFSIZE  512
#define CFG_TUD_CDC_TX_BUFSIZE  1024
#define CFG_TUD_HID_EP_BUFSIZE  32
#define CFG_TUD_TASK_QUEUE_SZ   32
