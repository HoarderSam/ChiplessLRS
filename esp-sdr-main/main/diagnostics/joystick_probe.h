/* USB counters and simulated unplugging for the joystick firmware, never enabled in distributed
 * firmware. Included by usb_joystick.c. Build with -DJOYSTICK_PROBE=ON.
 *
 *   USBSTAT?                         counters since the start
 *   REPLUG <delay s> <count> <every s>  disconnect for half a second, while the receiver runs
 *   CRASH                            panic, to test usb_joystick_guard()
 *   TESTUID <8 hex digits>           UID for automatic reception, in RAM only (elrs_follow.h)
 *   DEAF <delay s> <length s>        ignore all packets for a while (elrs_follow.h)
 *
 * The four spare bits of a report count the reports. */
#ifdef JOYSTICK_PROBE
static struct {
    volatile uint32_t setups, resets;
    uint32_t queued, sent, replaced;
    uint8_t sequence;
    unsigned left, every_ms, done, failed, slowest_ms;
    int64_t at, on_us;
    bool off;
} probe;

static void probe_event(uint32_t event) {
    probe.setups += event == DCD_EVENT_SETUP_RECEIVED;
    probe.resets += event == DCD_EVENT_BUS_RESET;
}
static void probe_queued(uint8_t report[JOYSTICK_REPORT_SIZE], bool replaces) {
    report[JOYSTICK_REPORT_SIZE - 1] |= (uint8_t)(probe.sequence++ << 4);
    probe.queued++;
    probe.replaced += replaces;
}
static void probe_sent(void) {
    probe.sent++;
}
static void probe_poll(void) {
    const int64_t now = esp_timer_get_time();
    if (probe.on_us) { /* connected again: how long until the host is done? */
        if (reset_us > probe.on_us && setup_us > reset_us && usb_joystick_settled()) {
            const unsigned ms = (unsigned)((setup_us - probe.on_us) / 1000);
            if (ms > probe.slowest_ms) probe.slowest_ms = ms;
            probe.done++;
            probe.on_us = 0;
        } else if (now - probe.on_us > 10000000) {
            probe.failed++;
            probe.on_us = 0;
        }
    }
    if (!probe.left || now < probe.at) return;
    if (!probe.off) {
        tud_disconnect();
        probe.at = now + 500000;
    } else {
        tud_connect();
        probe.on_us = now;
        probe.left--;
        probe.at = now + (int64_t)probe.every_ms * 1000;
    }
    probe.off = !probe.off;
}
static bool probe_command(const char *line, void (*reply)(const char *)) {
    unsigned a, b, c;
    if (!strcmp(line, "USBSTAT?")) {
        char h[200];
        snprintf(h, sizeof(h),
                 "USBSTAT setups %" PRIu32 " resets %" PRIu32 " queued %" PRIu32 " sent %" PRIu32 " replaced %" PRIu32
                 " replugs %u failed %u slowest_ms %u starts %" PRIu32 " reason %d\n",
                 probe.setups, probe.resets, probe.queued, probe.sent, probe.replaced, probe.done, probe.failed,
                 probe.slowest_ms, starts, (int)esp_reset_reason());
        reply(h);
    } else if (sscanf(line, "REPLUG %u %u %u", &a, &b, &c) == 3 && a <= 600 && b <= 1000 && c >= 3 && c <= 600) {
        probe.left = b;
        probe.every_ms = c * 1000;
        probe.done = probe.failed = probe.slowest_ms = 0;
        probe.on_us = 0;
        probe.at = esp_timer_get_time() + (int64_t)a * 1000000;
        reply("OK\n");
    } else if (!strcmp(line, "CRASH")) {
        esp_system_abort("CRASH");
    } else
        return false;
    return true;
}
#else
#define probe_event(event)              ((void)0)
#define probe_queued(report, replaces)  ((void)0)
#define probe_sent()                    ((void)0)
#define probe_poll()                    ((void)0)
#define probe_command(line, reply)      false
#endif
