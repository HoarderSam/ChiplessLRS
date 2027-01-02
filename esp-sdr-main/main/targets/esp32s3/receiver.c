/* ESP32-S3 burst SDR over native USB Serial/JTAG and UART0. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "sdkconfig.h"
#if CONFIG_ESP_SDR_USB_OTG
#include "usb_joystick.h"
#else
#include "driver/usb_serial_jtag.h"
#endif
#include "esp_cpu.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_phy_cert_test.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/soc.h"

#include "burst_parse.h"
#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#include "rx_recalibration.h"
#include "rx_tuning.h"
#include "rx_lo.h"
#include "esp_rom_sys.h"
#include "ring_capture.h"
#if CONFIG_SPIRAM
#include "lora_rx.h"
#endif

/* Vendor S3 adctrig uses the 64 KiB aperture at 0x3fcd0000 (MAC_DUMP_USAGE=4).
 * The continuous ring also uses the two banks below it. Keep all three, in
 * both DRAM and IRAM aliases, out of the heap and static sections. */
SOC_RESERVE_MEMORY_REGION(RING_BANK_BASE, RING_BANK_END, s3_rf_dump);
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x3fcd0000)
#define SRAM_OWNER_REG 0x600c101cu
extern void adctrig(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
extern void stop_tx_tone(unsigned);
#define phy_stop_tx_tone stop_tx_tone
extern void rom_pbus_workmode(void);
#define phy_pbus_workmode rom_pbus_workmode
extern void rom_pbus_xpd_rx_on(unsigned);
#define phy_pbus_xpd_rx_on rom_pbus_xpd_rx_on
extern void rom_pbus_xpd_tx_off(void);
#define phy_pbus_xpd_tx_off rom_pbus_xpd_tx_off
extern void rom_set_rxclk_en(unsigned);
#define phy_set_rxclk_en rom_set_rxclk_en
extern void set_chanfreq(unsigned, unsigned);
extern void set_rf_freq_offset(unsigned, unsigned, int);
static void s3_tune(unsigned mhz);
static int s3_fofs; /* FOFS: PLL offset in kHz, applied from the next tune */
static void s3_tune(unsigned mhz) {
    static unsigned calibrated_mhz;
    if (calibrated_mhz != mhz || rx_recalibration_stale()) {
        rx_recalibrate(mhz);
        calibrated_mhz = mhz;
    }
    rx_lo_plan_t plan = rx_lo_plan(mhz);
    /* A PLL offset also requires direct tuning on Wi-Fi channel frequencies. */
    bool channel = !s3_fofs && ((mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484);
    rx_lo_select(false);
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) set_rf_freq_offset(0, plan.mhz, plan.offset_khz + s3_fofs);
}

/* Fast LO change for FHSS hops. The RX is already powered and configured;
 * only the LO needs to move. No recalibration, no PBUS re-init, no gain
 * re-apply, and no set_chanfreq (which triggers Wi-Fi channel setup and
 * costs ~2 ms). This matches the ELRS follow_tune() fast path (<1 ms)
 * which does only set_rf_freq_offset(). DC offset is removed in software
 * per capture; gain tables remain from the last full calibration, which is
 * acceptable for a 105 MHz span. */
static void s3_tune_fast(unsigned mhz) {
    rx_lo_plan_t plan = rx_lo_plan(mhz);
    /* ELRS-style: direct RF offset only, no Wi-Fi channel switch. */
    set_rf_freq_offset(0, plan.mhz, plan.offset_khz + s3_fofs);
    rx_lo_select(plan.alternate);
}

#define S3_FREQ_MIN RX_FREQ_MIN
#define S3_FREQ_MAX RX_FREQ_MAX
static bool frequency_valid(unsigned mhz) {
    return mhz >= S3_FREQ_MIN && mhz <= S3_FREQ_MAX;
}
static unsigned frequency_mhz = 2412;
static bool rx_ready;
/* Serializes LO changes with the burst capture register sequence. */
static SemaphoreHandle_t s3_rf_mutex;
static bool s3_rf_lock(void) {
    return s3_rf_mutex && xSemaphoreTake(s3_rf_mutex, portMAX_DELAY) == pdTRUE;
}
static void s3_rf_unlock(void) {
    xSemaphoreGive(s3_rf_mutex);
}
#ifdef S3_RF_PROBE
static unsigned rx_clock = 0;
static unsigned rx_source, rx_mode, rx_flag, rx_wide, rx_prep = 3, rx_pack, rx_agc;
#else
enum { rx_source = 0, rx_mode = 0, rx_flag = 0, rx_wide = 0, rx_prep = 3, rx_pack = 0, rx_agc = 0 };
#endif
extern void force_rx_gain(unsigned, unsigned, unsigned);
static int rx_filter = -1; /* -1 restores the PHY-calibrated automatic mode. */
extern unsigned rom_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
/* Apply only around an RX snapshot; restore before any retune. */
static unsigned rx_filter_saved[2];
static void rx_filter_apply(void) {
    for (unsigned j = 0; j < 2; j++) {
        rx_filter_saved[j] = rom_chip_i2c_readReg(0x67, 0, 4 + j);
        if (rx_filter >= 0)
            rom_chip_i2c_writeReg(0x67, 0, 4 + j, (rx_filter_saved[j] & ~63u) | (unsigned)rx_filter);
    }
}
static void rx_filter_restore(void) {
    if (rx_filter >= 0)
        for (unsigned j = 0; j < 2; j++) rom_chip_i2c_writeReg(0x67, 0, 4 + j, rx_filter_saved[j]);
}
/* Required by the stock RF test archive; no shell is exposed. */
int cmd_parse(char *cmd, char *name, int *argc, char **argv) {
    (void)cmd;
    (void)name;
    (void)argc;
    (void)argv;
    return -1;
}
#define send_bytes burst_serial_send
static void reply(const char *s) {
    (void)send_bytes(s, strlen(s));
}
#include "burst_gain.h"
#include "burst_limits.h"

static void prepare_rx(void) {
    if (rx_ready && !rx_recalibration_stale()) {
        if (gain_mode == GAIN_MANUAL) gain_applied = rx_gain_verified_check(gain_code);
        return;
    }
    if (rx_prep == 1) {
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        force_rx_gain(1, 55, 0);
        rx_ready = true;
        return;
    }
    if (rx_prep == 2) {
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        rx_ready = true;
        return;
    }
    s3_tune(frequency_mhz);
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
    rx_lo_select(rx_lo_plan(frequency_mhz).alternate);
    esp_rom_delay_us(3000);
    gain_apply();
    rx_ready = true;
}

/* Called by hotrc_wifi_sdr_backend for an actual receive-LO retune.
 * The same mutex used by capture() prevents LO changes during a register
 * sequence. When the RX is already initialized, use the fast LO-only path
 * so FHSS hops fit in the 5 ms candidate slot; the full prepare_rx() path
 * (with ~30 ms recalibration) is reserved for initial setup and stale
 * calibration recovery at capture time. */
int hotrc_esp_sdr_retune(unsigned mhz) {
    if (!frequency_valid(mhz) || !s3_rf_lock()) {
        return -1;
    }
    frequency_mhz = mhz;
    if (rx_ready) {
        s3_tune_fast(mhz);
    } else {
        rx_ready = false;
        prepare_rx();
    }
    int rc = rx_ready ? 0 : -1;
    s3_rf_unlock();
    return rc;
}

/* Changing gain needs no channel/PBUS reconfiguration. That setup releases
 * forced gain and briefly selects the PHY's default gain. */
static void gain_reconfigure(void) {
    if (!rx_ready || rx_recalibration_stale())
        prepare_rx();
    else
        gain_apply();
}
#include "filter_probe.h"
#include "dump_probe.h"

#include "burst_capture.h"
#ifdef SAMPLE_RATE_PROBE
/* Volatile, bounded dump-clock/source investigation; excluded from releases. */
static unsigned probe_source, probe_clock, probe_adc = 4;
extern void rom_dac_rate_set(unsigned);
static bool probe_capture;
#endif
static bool hotrc_s3_quiet;
static bool capture_unlocked(unsigned n, unsigned divider, unsigned format) {
    if (divider != 0 && divider != 1 && divider != 6) {
        reply("ERR rate\n");
        return false;
    }
    prepare_rx();

    if (!gain_applied) {
        reply("ERR gain\n");
        return false;
    }

    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    rx_filter_apply();
#ifdef SAMPLE_RATE_PROBE
    unsigned adc_saved = rom_chip_i2c_readReg(0x66, 0, 4);
    if (probe_adc < 4) rom_chip_i2c_writeReg(0x66, 0, 4, (adc_saved & ~12u) | (probe_adc << 2));
#endif
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    int64_t start = esp_timer_get_time();
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(0x60033d90, rx_pack | ((rx_pack + 1) << 6) | ((rx_pack + 2) << 12) | ((rx_pack + 3) << 18) |
                              (rx_agc << 24));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 4u);
    /* Native dump clocks verified with B210: bit15 halves 80 to 40 MS/s;
     * bit16 selects the 16 MS/s hardware path. No software resampling. */
    uint32_t rate_bits = divider == 1 ? (1u << 15) : divider == 6 ? (1u << 16) : 0;
    uint32_t ctrl =
        0x80000000u | rate_bits | (rx_wide << 17) | (rx_flag << 16) | (rx_source << 20) | (rx_mode << 28) | n;
#ifdef S3_RF_PROBE
    ctrl |= rx_clock << 15;
#endif
#ifdef SAMPLE_RATE_PROBE
    if (probe_capture) ctrl = (ctrl & ~0x7ff38000u) | (probe_source << 20) | (probe_clock << 15);
#endif
    REG_WRITE(0x60033d5c, ctrl);
    REG_WRITE(0x60033d5c, ctrl | (1u << 19));
    REG_WRITE(0x60033d5c, ctrl);
    while (!(REG_READ(0x60033d5c) & (1u << 18)) && esp_timer_get_time() - start < 20000) {}
    bool done = (REG_READ(0x60033d5c) & (1u << 18)) != 0;
    uint32_t elapsed = esp_timer_get_time() - start;
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    rx_filter_restore();
#ifdef SAMPLE_RATE_PROBE
    if (probe_adc < 4) rom_chip_i2c_writeReg(0x66, 0, 4, adc_saved);
#endif
    if (!done) {
        reply("ERR capture_timeout\n");
        return false;
    }
    for (unsigned j = 0; j < n; j++) {
        if (IQ_BUFFER[j] == 0xa5a0055au) {
            reply("ERR capture_timeout\n");
            return false;
        }
    }
    if (hotrc_s3_quiet) return true;
    return burst_send_capture(n, format, elapsed);
}

static bool capture_with_frequency(unsigned n, unsigned divider, unsigned format,
                                   unsigned *frequency_out) {
    if (!s3_rf_lock()) {
        return false;
    }
    bool ok = capture_unlocked(n, divider, format);
    if (ok && frequency_out) {
        /* The RF mutex keeps frequency_mhz stable for this capture. */
        *frequency_out = frequency_mhz;
    }
    s3_rf_unlock();
    return ok;
}

static bool capture(unsigned n, unsigned divider, unsigned format) {
    return capture_with_frequency(n, divider, format, NULL);
}

/* Phase-locked HotRC burst capture: the RF window must start at a predicted
 * time, so this skips the per-capture RX reconfiguration, filter I2C writes
 * and sentinel fill/scan of capture_unlocked(). The caller keeps the RX in
 * its ready state and applies the filter around a tracking session. Returns
 * the timer value sampled right after the trigger write, so a payload bit
 * index from the decoder maps onto the caller's time base. */
static bool hotrc_burst_capture(unsigned n, int64_t *trigger_us) {
    if (!s3_rf_lock()) {
        return false;
    }
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(0x60033d90, rx_pack | ((rx_pack + 1) << 6) | ((rx_pack + 2) << 12) | ((rx_pack + 3) << 18) |
                              (rx_agc << 24));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 4u);
    /* 16 MS/s hardware path, same rate code as divider 6. */
    uint32_t ctrl =
        0x80000000u | (1u << 16) | (rx_wide << 17) | (rx_flag << 16) | (rx_source << 20) | (rx_mode << 28) | n;
    REG_WRITE(0x60033d5c, ctrl);
    REG_WRITE(0x60033d5c, ctrl | (1u << 19));
    int64_t trigger = esp_timer_get_time();
    REG_WRITE(0x60033d5c, ctrl);
    int64_t start = esp_timer_get_time();
    while (!(REG_READ(0x60033d5c) & (1u << 18)) && esp_timer_get_time() - start < 20000) {}
    bool done = (REG_READ(0x60033d5c) & (1u << 18)) != 0;
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    s3_rf_unlock();
    if (trigger_us) *trigger_us = trigger;
    return done;
}

/* Keep the RX filter applied across a tracking session instead of rewriting
 * the PHY I2C registers for every burst. */
static void hotrc_rx_filter_hold(bool on) {
    if (on)
        rx_filter_apply();
    else
        rx_filter_restore();
}

/* Continuous modes (ring_capture.c). Reports end with one text line:
 * <TAG> status detail units pairs elapsed_us late_max work_max_cycles
 *       frames drops abandoned ffts stopped_by_host */
static void ring_report(const char *tag, const ring_result_t *r) {
    char h[224];
    snprintf(h, sizeof(h),
             "%s %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu64 " %" PRIu64 " %" PRIu32 " %" PRIu32 " %" PRIu32
             " %" PRIu32 " %" PRIu32 " %" PRIu32 " %u\n",
             tag, r->status, r->detail, r->units, r->pairs, r->elapsed_us, r->late_max, r->work_max,
             r->frames, r->drops, r->abandoned, r->ffts, (unsigned)r->stopped_by_host);
    reply(h);
}
/* RINGCAP payload: "RINGDATA units rate_hz n0 n1 n2 crc32\n", then the units'
 * raw 32-bit IQ words back to back (gapless), then the RINGCAP report. */
static void ring_send_capture(const ring_result_t *r, unsigned rate) {
    uint32_t crc = 0;
    for (unsigned u = 0; u < r->units; u++) {
        const uint32_t *p = ring_capture_bank(r->cap[u].bank);
        unsigned first = r->cap[u].first, n = r->cap[u].count, head = RING_PAIRS - first;
        if (head > n) head = n;
        crc = esp_rom_crc32_le(crc, (const uint8_t *)(p + first), head * 4);
        crc = esp_rom_crc32_le(crc, (const uint8_t *)p, (n - head) * 4);
    }
    char h[128];
    snprintf(h, sizeof(h), "RINGDATA %" PRIu32 " %u %" PRIu32 " %" PRIu32 " %" PRIu32 " %08" PRIx32 "\n",
             r->units, ring_capture_rate_hz(rate), r->cap[0].count, r->units > 1 ? r->cap[1].count : 0,
             r->units > 2 ? r->cap[2].count : 0, crc);
    reply(h);
    for (unsigned u = 0; u < r->units; u++) {
        const uint32_t *p = ring_capture_bank(r->cap[u].bank);
        unsigned first = r->cap[u].first, n = r->cap[u].count, head = RING_PAIRS - first;
        if (head > n) head = n;
        (void)send_bytes(p + first, head * 4);
        if (n > head) (void)send_bytes(p, (n - head) * 4);
    }
}
#if CONFIG_SPIRAM
/* ELRS reply: "ELRSDATA packets unusable pairs center_khz sf start_us acquisition_us decode_us",
 * then one line per usable packet: "P start hex symbols fixed cfo level" (lora_rx.h). */
#define ELRS_MAX_PACKETS 16u
static void elrs_send(const int8_t *iq, unsigned pairs, unsigned sf, int center_khz, int64_t start_us,
                      unsigned acquisition_us) {
    static lora_packet_t packets[ELRS_MAX_PACKETS];
    const uint32_t size = lora_rx_scratch(sf);
    void *scratch = heap_caps_aligned_alloc(16, size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!scratch) scratch = heap_caps_aligned_alloc(16, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!scratch) {
        reply("ERR memory\n");
        return;
    }
    int64_t begin = esp_timer_get_time();
    unsigned found = lora_rx_decode(iq, pairs, sf, packets, ELRS_MAX_PACKETS, scratch), usable = 0;
    unsigned decode_us = (unsigned)(esp_timer_get_time() - begin);
    heap_caps_free(scratch);
    for (unsigned i = 0; i < found; i++) usable += !packets[i].failed;
    char h[128];
    snprintf(h, sizeof(h), "ELRSDATA %u %u %u %d %u %" PRId64 " %u %u\n", usable, found - usable, pairs,
             center_khz, sf, start_us, acquisition_us, decode_us);
    reply(h);
    for (unsigned i = 0; i < found; i++) {
        const lora_packet_t *p = &packets[i];
        if (p->failed) continue;
        int k = snprintf(h, sizeof(h), "P %" PRId32 " ", p->start);
        for (unsigned j = 0; j < LORA_RX_BYTES; j++) k += snprintf(h + k, sizeof(h) - k, "%02x", p->data[j]);
        snprintf(h + k, sizeof(h) - k, " %u %u %d %u\n", p->symbols, p->fixed, p->cfo, p->level);
        reply(h);
    }
}
#endif
#if CONFIG_SPIRAM
/* Memory for decoding at this spreading factor, 0 if that is not possible. */
static size_t elrs_scratch(unsigned sf) {
#if CONFIG_ESP_SDR_USB_OTG
    if (sf > 6) return 0; /* the search needs an FFT of 4 << sf points, see RING_SPEC_NFFT_MAX */
#endif
    return lora_rx_scratch(sf);
}
#include "elrs_follow.h"
#endif
static bool ring_command(const char *line) {
    unsigned decode_sf = 0;
    unsigned ms, rate, stride, upf, mode, units, nfft, sflag = 0, n;
    char extra;
    int k;
    if (!strcmp(line, "DUAL?")) {
        char h[48];
        snprintf(h, sizeof(h), "DUAL %u %u\n",
                 (unsigned)ring_capture_dual_active() * (ring_capture_assist ? 1u : 2u),
                 (unsigned)ring_capture_core1_alive());
        reply(h);
        return true;
    }
    if (!strncmp(line, "FOFS ", 5)) {
        /* +-1 MHz covers every frequency between whole-MHz FREQ steps. */
        int off;
        if (!burst_parse_int(line + 5, -1000, 1000, &off)) {
            reply("ERR args\n");
            return true;
        }
        s3_fofs = off;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
        return true;
    }
    if (!strcmp(line, "DC?")) {
        char h[16];
        snprintf(h, sizeof(h), "DC %u\n", ring_capture_dc_mode);
        reply(h);
        return true;
    }
    if (sscanf(line, "DC %u %c", &n, &extra) == 1 && n < 2) {
        ring_capture_dc_mode = n;
        reply("OK\n");
        return true;
    }
    if (!strcmp(line, "ASSIST?")) {
        char h[48];
        snprintf(h, sizeof(h), "ASSIST %u %" PRIu32 "\n", (unsigned)ring_capture_assist,
                 ring_capture_c0_blocks);
        reply(h);
        return true;
    }
    if (sscanf(line, "DUAL %u %c", &n, &extra) == 1 && n < 3) {
        ring_capture_set_dual(n != 0);
        ring_capture_assist = n == 1;
        reply("OK\n");
        return true;
    }
    ring_config_t c = {0};
    char start_reply[96] = {0};
    const char *tag;
    bool usb = burst_serial_port() == BURST_SERIAL_USB;
#if CONFIG_ESP_SDR_USB_OTG
    /* USB stands still during a capture: nothing can stream, and no input can end a run. */
    if (!strncmp(line, "SPEC ", 5) || !strncmp(line, "IQS ", 4) || !strcmp(line, "SPECINFO?")) {
        reply("ERR transport\n");
        return true;
    }
    if (sscanf(line, "RING %u", &ms) == 1 && (!ms || ms > 1000)) {
        reply("ERR args\n");
        return true;
    }
#endif
    if (!strcmp(line, "SPECINFO?")) {
        /* Worker profiles include 512 bins; retain the staged fallback when
         * the worker is unavailable or explicitly disabled. */
        if (ring_capture_dual_active())
            reply(
                "SPECINFO {\"continuous\":true,\"transports\":[\"USB\"],\"profiles\":["
                "[16000000,6,256,2,1],[16000000,6,512,2,2],[16000000,6,1024,2,4],[16000000,6,2048,3,7],"
                "[40000000,1,256,5,3],[40000000,1,512,5,5],[40000000,1,1024,5,9],[40000000,1,2048,7,17],"
                "[80000000,0,256,10,6],[80000000,0,512,12,10],[80000000,0,1024,14,16],[80000000,0,2048,14,30]]}\n");
        else
            reply(
                "SPECINFO {\"continuous\":true,\"transports\":[\"USB\"],\"profiles\":["
                "[16000000,6,256,4,2],[16000000,6,512,6,3],[16000000,6,1024,8,4],[16000000,6,2048,6,8],"
                "[40000000,1,256,12,4],[40000000,1,512,12,6],[40000000,1,1024,18,10],[40000000,1,2048,10,20],"
                "[80000000,0,256,48,8],[80000000,0,512,32,12],[80000000,0,1024,24,16],[80000000,0,2048,16,24]]}\n");
        return true;
    }
    if (!strcmp(line, "RINGINFO?")) {
        /* The ring reserves 192 KiB of SRAM; report what the heap kept. */
        char h[96];
        snprintf(h, sizeof(h), "RINGINFO %u %u %u %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT), RING_BANKS, RING_THRESHOLD);
        reply(h);
        return true;
    }
    if (sscanf(line, "RING %u %u %c", &ms, &rate, &extra) == 2) {
        c.mode = RING_MODE_STATS;
        c.rate = rate;
        c.duration_ms = ms;
        tag = "RING";
        if (rate != 0 && rate != 1 && rate != 6) {
            reply("ERR rate\n");
            return true;
        }
        if ((!ms && !usb) || ms > 86400000u) {
            reply("ERR args\n");
            return true;
        }
    } else if (sscanf(line, "RINGCAP %u %u %c", &units, &rate, &extra) == 2) {
        c.mode = RING_MODE_CAPTURE;
        c.rate = rate;
        c.capture_units = units;
        tag = "RINGCAP";
        if (rate != 0 && rate != 1 && rate != 6) {
            reply("ERR rate\n");
            return true;
        }
        if (!units || units > RING_BANKS) {
            reply("ERR args\n");
            return true;
        }
    } else if (!strncmp(line, "SPEC ", 5) &&
               (k = sscanf(line, "SPEC %u %u %u %u %u %u %u %c", &ms, &stride, &upf, &mode, &rate, &nfft,
                           &sflag, &extra)) >= 4 &&
               k <= 7) {
        /* Optional 5th field: rate code 6 = 16, 1 = 40, 0 = 80 Msps (default 16). */
        if (k == 4) rate = 6;
        if (k < 6) nfft = 256;
        if (!ring_capture_valid_nfft(nfft)) {
            reply("ERR nfft\n");
            return true;
        }
        if (rate != 0 && rate != 1 && rate != 6) {
            reply("ERR rate\n");
            return true;
        }
        c.mode = RING_MODE_SPEC;
        c.rate = rate;
        c.nfft = nfft;
        c.duration_ms = ms;
        c.stride = stride;
        c.units_per_frame = upf;
        c.max_hold = mode == 1;
        c.stats = k >= 7 && sflag;
        tag = "SPECEND";
        if (!usb) {
            reply("ERR transport\n");
            return true;
        }
        if (!stride || stride > 64 || !upf || upf > 1000 || mode > 1 || sflag > 1 || ms > 86400000u) {
            reply("ERR args\n");
            return true;
        }
        snprintf(start_reply, sizeof(start_reply), "SPEC %u %u %u %u\n", nfft, ring_capture_rate_hz(rate),
                 RING_THRESHOLD, frequency_mhz);
    } else if (!strncmp(line, "IQB ", 4)) {
        unsigned fields[2];
        int nf = burst_parse_uints(line + 4, fields, 2);
        if (nf < 1 || fields[0] < 30 || fields[0] > 50 ||
            (nf == 2 && (fields[1] < 1 || fields[1] > 12))) {
            reply("ERR args\n");
            return true;
        }
        if (!usb || !ring_capture_dual_active()) {
            reply(!usb ? "ERR transport\n" : "ERR dual\n");
            return true;
        }
        c.mode = RING_MODE_IQ;
        c.duration_ms = fields[0];
        c.rate = 6;
        c.iq_dec = 8;
        c.iq_bits = 8;
        c.iq_shift = nf == 2 ? fields[1] : 6;
        c.iq_rot = true;
        tag = "IQB";
#if CONFIG_SPIRAM
    } else if (!strncmp(line, "ELRS ", 5)) {
        /* ELRS ms sf [shift]: an IQB capture decoded on the chip. */
        unsigned fields[3];
        int nf = burst_parse_uints(line + 5, fields, 3);
        if (nf < 2 || fields[0] < 30 || fields[0] > 50 || !elrs_scratch(fields[1]) ||
            (nf == 3 && (fields[2] < 1 || fields[2] > 12))) {
            reply("ERR args\n");
            return true;
        }
        if (!usb || !ring_capture_dual_active()) {
            reply(!usb ? "ERR transport\n" : "ERR dual\n");
            return true;
        }
        c.mode = RING_MODE_IQ;
        c.duration_ms = fields[0];
        c.rate = 6;
        c.iq_dec = 8;
        c.iq_bits = 8;
        c.iq_shift = nf == 3 ? fields[2] : 6;
        c.iq_rot = true;
        decode_sf = fields[1];
        tag = "ELRS";
#endif
    } else if (!strncmp(line, "IQS ", 4)) {
        /* IQS ms dec bits rate [shift] [mode]: continuous decimated IQ (IQS1 frames).
         * mode 0: FIR at 0 Hz IF; mode 2: +fs/4 shift first (LO tuned fs/4 below).
         * Default shift scales the 15-bit FIR output to the requested bits. */
        unsigned f[6];
        int kk = burst_parse_uints(line + 4, f, 6);
        if (kk < 4) {
            reply("ERR args\n");
            return true;
        }
        ms = f[0];
        stride = f[1];
        nfft = f[2];
        rate = f[3];
        upf = kk >= 5 ? f[4] : nfft < 15u ? 15u - nfft : 0u;
        mode = kk >= 6 ? f[5] : 0;
        if (mode != 0 && mode != 2) {
            reply("ERR mode\n");
            return true;
        }
        if (rate != 0 && rate != 1 && rate != 6) {
            reply("ERR rate\n");
            return true;
        }
        if (!usb) {
            reply("ERR transport\n");
            return true;
        }
        if (stride < 64 || stride > 1024 || (stride & (stride - 1)) ||
            (nfft != 4 && nfft != 8 && nfft != 16) || upf > 24 || ms > 86400000u) {
            reply("ERR args\n");
            return true;
        }
        c.mode = RING_MODE_IQ;
        c.rate = rate;
        c.duration_ms = ms;
        c.iq_dec = stride;
        c.iq_bits = nfft;
        c.iq_shift = upf;
        c.iq_rot = mode == 2;
        tag = "IQSEND";
        snprintf(start_reply, sizeof(start_reply), "IQS %u %u %u %u %u %u\n", ring_capture_rate_hz(rate),
                 stride, nfft, upf, mode, frequency_mhz);
    } else
        return false;
    ring_result_t r;
    prepare_rx();
    if (!gain_applied) {
        reply("ERR gain\n");
        return true;
    }
    if (c.iq_dec == 8) {
        c.iq_buffer = heap_caps_malloc(4000u * c.duration_ms, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (!c.iq_buffer) {
            reply("ERR psram\n");
            return true;
        }
    }
    if (start_reply[0]) reply(start_reply);
    rx_filter_apply();
    ring_capture_run(&c, &r);
    rx_filter_restore();
    if (c.iq_buffer) {
        char h[128];
        if (r.status) {
            snprintf(h, sizeof(h), "ERR %s %u %u %u %u\n", tag, (unsigned)r.status, (unsigned)r.detail,
                     (unsigned)r.drops, (unsigned)r.abandoned);
            reply(h);
#if CONFIG_SPIRAM
        } else if (decode_sf) {
            elrs_send((const int8_t *)c.iq_buffer, c.duration_ms * 2000u, decode_sf,
                      (int)frequency_mhz * 1000 + s3_fofs + 4000, r.start_us, (unsigned)r.elapsed_us);
#endif
        } else {
            unsigned bytes = c.duration_ms * 4000u;
            uint32_t crc = esp_rom_crc32_le(0, c.iq_buffer, bytes);
            int center_khz = (int)frequency_mhz * 1000 + s3_fofs + 4000;
            snprintf(h, sizeof(h), "IQBDATA %u 2000000 %d %u %08" PRIx32 " %" PRIu64 "\n",
                     bytes / 2, center_khz, c.iq_shift, crc, r.elapsed_us);
            reply(h);
            (void)send_bytes(c.iq_buffer, bytes);
        }
        free(c.iq_buffer);
        return true;
    }
    if (c.mode == RING_MODE_CAPTURE && !r.status) ring_send_capture(&r, rate);
    ring_report(tag, &r);
    return true;
}

#define BURST_ID       "S3SDR"
#define BURST_MAX_RATE 6
#include "burst_commands.h"

static void handle_command(char *line) {
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
#ifdef FILTER_REGISTER_PROBE
    if (filter_probe_command(line)) return;
#endif
#ifdef S3_RF_PROBE
    if (dump_probe_command(line)) return;
#endif
    if (limits_command(line)) return;
    if (gain_command(line)) return;
#if CONFIG_SPIRAM
    if (elrs_uid_command(line)) return;
    if (elrs_follow_command(line)) return;
#if CONFIG_ESP_SDR_USB_OTG
    if (usb_joystick_command(line, reply)) return;
#endif
#ifdef JOYSTICK_PROBE
    if (follow_probe_command(line)) return;
#endif
#endif
    if (ring_command(line)) return;
    if (burst_common_command(line)) return;
    unsigned n;
    unsigned rate __attribute__((unused)); /* only the diagnostic probes use it */
    char extra;
    if (!strcmp(line, "CAPS")) {
        reply("CAPS VERSION GPIO UARTBAUD RXLIMITS SERIALLEASE "
#if CONFIG_ESP_SDR_UART_ENABLED
              "DUALSERIAL "
#endif
#if CONFIG_SPIRAM
              "IQB ELRS ELRSHOP ELRSUID "
#endif
#if CONFIG_ESP_SDR_USB_OTG
              "TUNEEXT RX40 RX16 LPFANA GAIN HWAGC IQ8 JOYSTICK\n");
#else
              "TUNEEXT RX40 RX16 LPFANA GAIN HWAGC IQ8 RING SPEC SPECN SPECCAPS SPECSTAT DCT\n");
#endif
    } else if (sscanf(line, "BANDWIDTH %u %c", &n, &extra) == 1 &&
               (!n || (n >= RX_BANDWIDTH_MIN && n <= RX_BANDWIDTH_MAX))) {
        rx_filter = rx_bandwidth_dcap(n);
        reply("OK\n");
    } else if (!strcmp(line, "LPF AUTO")) {
        rx_filter = -1;
        reply("OK\n");
    } else if (sscanf(line, "LPF %u %c", &n, &extra) == 1 && n <= 63) {
        rx_filter = n;
        reply("OK\n");
    } else if (!strcmp(line, "LPF?")) {
        char answer[80];
        snprintf(answer, sizeof(answer), "LPF %d %u %u\n", rx_filter, rom_chip_i2c_readReg(0x67, 0, 4) & 63,
                 rom_chip_i2c_readReg(0x67, 0, 5) & 63);
        reply(answer);
    }
#ifdef SAMPLE_RATE_PROBE
    else if (sscanf(line, "RXPROBE %u %u %c", &n, &rate, &extra) == 2 && n < 2048 && rate < 8) {
        probe_source = n;
        probe_clock = rate;
        probe_capture = true;
        capture(16380, 0, 20);
        probe_capture = false;
    } else if (sscanf(line, "ADCCLOCK %u %c", &n, &extra) == 1 && n <= 4) {
        probe_adc = n;
        reply("OK\n");
    } else if (!strcmp(line, "ADCCLOCK?")) {
        char h[64];
        snprintf(h, sizeof(h), "ADC %u\n", rom_chip_i2c_readReg(0x66, 0, 4));
        reply(h);
    }
#endif
    else
        reply("ERR command\n");
}

#include "hotrc_s3.h"

void app_main(void) {
    s3_rf_mutex = xSemaphoreCreateMutex();
    if (!s3_rf_mutex) {
        ESP_LOGE("HOTRC", "RF mutex allocation failed");
        return;
    }
#if CONFIG_ESP_SDR_USB_OTG
    usb_joystick_guard();
#endif
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
#if !CONFIG_ESP_SDR_USB_OTG
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 8192, .rx_buffer_size = 8192};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
#endif
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
    prepare_rx();
    esp_log_level_set("*", ESP_LOG_NONE);
#if CONFIG_ESP_SDR_USB_OTG
    /* After the PHY calibration, so that nothing long delays the host's setup. */
    if (!usb_joystick_start()) usb_joystick_bootloader();
#else
    /* USB may be unplugged when the host uses the UART bridge. */
    (void)usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
#endif
    burst_serial_init();
    ring_capture_init();
#if CONFIG_SPIRAM
    burst_serial_idle = elrs_autostart;
#endif
    hotrc_s3_run();
}
