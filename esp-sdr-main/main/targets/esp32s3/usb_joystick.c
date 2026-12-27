/* See usb_joystick.h. */
#include "sdkconfig.h"
#if CONFIG_ESP_SDR_USB_OTG
#include "usb_joystick.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>
#include "esp_attr.h"
#include "esp_mac.h"
#include "esp_private/usb_phy.h"
#include "esp_rom_sys.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "hal/usb_serial_jtag_ll.h"
#include "soc/rtc_cntl_reg.h"
#include "soc/rtc_cntl_struct.h"
#include "tusb.h"
#include "device/dcd.h"

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_SECONDARY_USB_SERIAL_JTAG
#error "The joystick firmware takes the USB pins: add sdkconfig.defaults.joystick to a new configuration"
#endif

#define SETTLE_US    500000 /* quiet time after the host's last request */
#define BUSY_US      30000
#define RESET_US     120000 /* the first request may take this long after a bus reset */
#define STABLE_US    10000000
#define STARTS_MAX   4
#define STARTS_MAGIC 0x4a4f5931u

/* ---- Descriptors ------------------------------------------------------- */

enum { ITF_CDC, ITF_CDC_DATA, ITF_HID, ITF_COUNT };
enum { STR_LANGUAGE, STR_MAKER, STR_PRODUCT, STR_SERIAL, STR_CDC, STR_COUNT };

static const tusb_desc_device_t device_descriptor = {
    .bLength = sizeof(tusb_desc_device_t),
    .bDescriptorType = TUSB_DESC_DEVICE,
    .bcdUSB = 0x0200,
    .bDeviceClass = TUSB_CLASS_MISC,
    .bDeviceSubClass = MISC_SUBCLASS_COMMON,
    .bDeviceProtocol = MISC_PROTOCOL_IAD,
    .bMaxPacketSize0 = CFG_TUD_ENDPOINT0_SIZE,
    .idVendor = 0x303a,
    .idProduct = 0x4005, /* Espressif's default for a TinyUSB device with CDC and HID */
    .bcdDevice = 0x0100,
    .iManufacturer = STR_MAKER,
    .iProduct = STR_PRODUCT,
    .iSerialNumber = STR_SERIAL,
    .bNumConfigurations = 1,
};
static const uint8_t configuration_descriptor[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_COUNT, 0, TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN + TUD_HID_DESC_LEN, 0, 250),
    TUD_CDC_DESCRIPTOR(ITF_CDC, STR_CDC, 0x81, 8, 0x02, 0x82, 64),
    TUD_HID_DESCRIPTOR(ITF_HID, STR_PRODUCT, HID_ITF_PROTOCOL_NONE, JOYSTICK_DESCRIPTOR_SIZE, 0x83,
                       CFG_TUD_HID_EP_BUFSIZE, 1),
};

uint8_t const *tud_descriptor_device_cb(void) {
    return (const uint8_t *)&device_descriptor;
}
uint8_t const *tud_descriptor_configuration_cb(uint8_t index) {
    (void)index;
    return configuration_descriptor;
}
uint8_t const *tud_hid_descriptor_report_cb(uint8_t instance) {
    (void)instance;
    return joystick_descriptor;
}
uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t language) {
    (void)language;
    static const char *const text[STR_COUNT] = {[STR_MAKER] = "Hoarder Aerospace",
                                                [STR_PRODUCT] = "ChiplessLRS Joystick",
                                                [STR_CDC] = "ChiplessLRS commands"};
    static uint16_t out[32];
    unsigned n = 0;
    if (index >= STR_COUNT) return NULL;
    if (index == STR_LANGUAGE) {
        out[1] = 0x0409; /* English */
        n = 1;
    } else {
        char serial[13];
        const char *s = text[index];
        if (index == STR_SERIAL) { /* keeps the COM port number of each board */
            uint8_t mac[6] = {0};
            esp_read_mac(mac, ESP_MAC_WIFI_STA);
            snprintf(serial, sizeof(serial), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
            s = serial;
        }
        for (; s[n] && n < 31; n++) out[1 + n] = (uint8_t)s[n];
    }
    out[0] = (uint16_t)(TUSB_DESC_STRING << 8 | (2 * n + 2));
    return out;
}

/* ---- State ------------------------------------------------------------- */

static usb_phy_handle_t phy;
static bool started, was_mounted;
static volatile int64_t setup_us, reset_us; /* last request and last bus reset */
static uint8_t latest[JOYSTICK_REPORT_SIZE];
static bool pending;
/* Starts since the last one that lasted. Kept through a restart, but not without power. */
static RTC_NOINIT_ATTR uint32_t starts_magic, starts;

#include "joystick_probe.h"

void tud_event_hook_cb(uint8_t port, uint32_t event, bool in_isr) {
    (void)port;
    (void)in_isr;
    if (event == DCD_EVENT_SETUP_RECEIVED)
        setup_us = esp_timer_get_time();
    else if (event == DCD_EVENT_BUS_RESET)
        reset_us = esp_timer_get_time();
    probe_event(event);
}
bool usb_joystick_mounted(void) {
    return tud_mounted();
}
bool usb_joystick_settled(void) {
    return tud_mounted() && esp_timer_get_time() - setup_us > SETTLE_US;
}
bool usb_joystick_busy(void) {
    const int64_t now = esp_timer_get_time();
    return now - setup_us < BUSY_US || now - reset_us < RESET_US;
}

/* ---- Joystick ---------------------------------------------------------- */

static void push(void) {
    if (!pending || !tud_hid_ready() || !tud_hid_report(0, latest, sizeof(latest))) return;
    pending = false;
    probe_sent();
}
void usb_joystick_send(const uint8_t report[JOYSTICK_REPORT_SIZE]) {
    memcpy(latest, report, sizeof(latest));
    probe_queued(latest, pending);
    pending = true;
    push();
}
uint16_t tud_hid_get_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type, uint8_t *buffer, uint16_t size) {
    (void)instance;
    (void)id;
    if (type != HID_REPORT_TYPE_INPUT || size < sizeof(latest)) return 0;
    memcpy(buffer, latest, sizeof(latest));
    return sizeof(latest);
}
void tud_hid_set_report_cb(uint8_t instance, uint8_t id, hid_report_type_t type, uint8_t const *buffer, uint16_t size) {
    (void)instance;
    (void)id;
    (void)type;
    (void)buffer;
    (void)size;
}

/* ---- Serial port ------------------------------------------------------- */

size_t usb_joystick_read(void *data, size_t size) {
    return tud_cdc_read(data, size);
}
size_t usb_joystick_write(const void *data, size_t size) {
    const size_t n = tud_cdc_write(data, size);
    tud_cdc_write_flush();
    return n;
}
bool usb_joystick_waiting(void) {
    return tud_cdc_available() > 0;
}

/* ---- Running ----------------------------------------------------------- */

bool usb_joystick_start(void) {
    joystick_neutral(latest);
    /* Let the host see USB Serial/JTAG leave before the new device appears. */
    usb_serial_jtag_ll_phy_enable_pad(false);
    esp_rom_delay_us(100000);
    const usb_phy_config_t config = {.controller = USB_PHY_CTRL_OTG,
                                     .target = USB_PHY_TARGET_INT,
                                     .otg_mode = USB_OTG_MODE_DEVICE,
                                     .otg_speed = USB_PHY_SPEED_UNDEFINED};
    const tusb_rhport_init_t init = {.role = TUSB_ROLE_DEVICE, .speed = TUSB_SPEED_FULL};
    started = usb_new_phy(&config, &phy) == ESP_OK && tusb_rhport_init(0, &init);
    return started;
}
void usb_joystick_poll(void) {
    if (!started) return;
    tud_task_ext(0, false);
    const bool mounted = tud_mounted();
    if (mounted && !was_mounted) pending = true; /* the host starts with the current position */
    was_mounted = mounted;
    push();
    if (starts && esp_timer_get_time() > STABLE_US) starts = 0;
    probe_poll();
}

void usb_joystick_guard(void) {
    if (starts_magic != STARTS_MAGIC || esp_reset_reason() == ESP_RST_POWERON) starts = 0;
    starts_magic = STARTS_MAGIC;
    if (++starts > STARTS_MAX) usb_joystick_bootloader();
}
void usb_joystick_bootloader(void) {
    if (phy) {
        tud_disconnect();
        esp_rom_delay_us(200000);
        usb_del_phy(phy);
        phy = NULL;
    }
    starts = 0;
    /* The pins go back to USB Serial/JTAG. A restart keeps these registers. */
    RTCCNTL.usb_conf.sw_hw_usb_phy_sel = 0;
    RTCCNTL.usb_conf.sw_usb_phy_sel = 0;
    USB_SERIAL_JTAG.conf0.phy_sel = 0;
    usb_serial_jtag_ll_phy_disable_pull_override();
    usb_serial_jtag_ll_phy_enable_pad(true);
    REG_WRITE(RTC_CNTL_OPTION1_REG, RTC_CNTL_FORCE_DOWNLOAD_BOOT);
    esp_restart();
}

bool usb_joystick_command(const char *line, void (*reply)(const char *)) {
    if (!strcmp(line, "ELRSOUT?")) {
        reply("ELRSOUT JOYSTICK\n");
    } else if (!strcmp(line, "BOOTLOADER")) {
        reply("OK\n");
        for (int64_t end = esp_timer_get_time() + 100000; esp_timer_get_time() < end;) tud_task_ext(0, false);
        usb_joystick_bootloader();
    } else
        return probe_command(line, reply);
    return true;
}
#endif
