/* ESP32-C3 burst SDR over native USB Serial/JTAG and UART0. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/soc.h"

#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#include "spectrum.h"
#include "rx_recalibration.h"
#include "rx_tuning.h"
#include "rx_lo.h"
#include "esp_rom_sys.h"

/* Pinned C3 librftest adctrig: 64 KiB at 0x3fcb0000, usage=2,
 * allocation bit 3. Reserve the FULL 128 KiB bank and its IRAM alias:
 * allowing heap/DMA traffic in the lower half leaves holes in RF dumps. */
SOC_RESERVE_MEMORY_REGION(0x3fca0000, 0x3fcc0000, c3_rf_dump);
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x3fcb0000)
#define SRAM_OWNER_REG 0x600c1020u
extern void stop_tx_tone(unsigned);
extern void rom_pbus_workmode(void);
extern void rom_pbus_xpd_rx_on(unsigned);
extern void rom_pbus_xpd_tx_off(void);
extern void rom_set_rxclk_en(unsigned);
extern void set_chanfreq(unsigned, unsigned);
extern void phy_set_freq(unsigned, int);
extern unsigned rom1_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom1_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
static int rx_filter = -1;
static unsigned rx_filter_saved[2];
/* BBTOP I/Q CBW20 capacitor codes. Preserve calibration and upper bits. */
static void rx_filter_apply(void) {
    for (unsigned j = 0; j < 2; j++) {
        rx_filter_saved[j] = rom1_chip_i2c_readReg(0x67, 1, 4 + j);
        if (rx_filter >= 0)
            rom1_chip_i2c_writeReg(0x67, 1, 4 + j, (rx_filter_saved[j] & ~63u) | (unsigned)rx_filter);
    }
}
static void rx_filter_restore(void) {
    if (rx_filter >= 0)
        for (unsigned j = 0; j < 2; j++) rom1_chip_i2c_writeReg(0x67, 1, 4 + j, rx_filter_saved[j]);
}
static unsigned frequency_mhz = 2412;
static bool rx_ready;
#define C3_FREQ_MIN RX_FREQ_MIN
#define C3_FREQ_MAX RX_FREQ_MAX
static bool frequency_valid(unsigned mhz) {
    return mhz >= C3_FREQ_MIN && mhz <= C3_FREQ_MAX;
}
static void tune_rx(unsigned mhz) {
    static unsigned calibrated_mhz;
    if (calibrated_mhz != mhz || rx_recalibration_stale()) {
        rx_recalibrate(mhz);
        calibrated_mhz = mhz;
    }
    rx_lo_plan_t plan = rx_lo_plan(mhz);
    bool channel = (mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484;
    rx_lo_select(false);
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) phy_set_freq(plan.mhz, plan.offset_khz);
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
    tune_rx(frequency_mhz);
    stop_tx_tone(1);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    rx_lo_select(rx_lo_plan(frequency_mhz).alternate);
    esp_rom_delay_us(3000);
    gain_apply();
    rx_ready = true;
}

#include "burst_capture.h"
static portMUX_TYPE capture_mux = portMUX_INITIALIZER_UNLOCKED;
static bool acquire_iq(unsigned n, unsigned divider, unsigned *capture_us) {
    if (divider != 0 && divider != 1 && divider != 6) {
        reply("ERR rate\n");
        return false;
    }
    prepare_rx();
    if (!gain_applied) return false;

    for (unsigned j = 0; j < n; j++) IQ_BUFFER[j] = 0xa5a0055au;
    rx_filter_apply();
    /* Prevent task/interrupt interleaving during the bank handoff and
     * bounded snapshot (at the maximum sample count about 205 us at 80 MS/s,
     * 410 us at 40 MS/s and 1 ms at 16 MS/s). */
    taskENTER_CRITICAL(&capture_mux);
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    int64_t start = esp_timer_get_time();
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(0x60033d90, (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~7u) | 2u | 8u);
    __asm__ volatile("fence rw,rw" ::: "memory");
    /* Like the S3: bit 15 halves the 80 MS/s dump clock, bit 16 divides it by five. */
    uint32_t ctrl = 0x80000000u | n | (divider == 1 ? 1u << 15 : divider == 6 ? 1u << 16 : 0);
    REG_WRITE(0x60033d5c, ctrl);
    REG_WRITE(0x60033d5c, ctrl | (1u << 19));
    REG_WRITE(0x60033d5c, ctrl);
    while (!(REG_READ(0x60033d5c) & (1u << 18)) && esp_timer_get_time() - start < 20000) {}
    bool done = (REG_READ(0x60033d5c) & (1u << 18)) != 0;
    uint32_t elapsed = esp_timer_get_time() - start;
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    __asm__ volatile("fence rw,rw" ::: "memory");
    taskEXIT_CRITICAL(&capture_mux);
    rx_filter_restore();
    if (!done) {
        reply("ERR capture_timeout\n");
        return false;
    }
    for (unsigned j = 0; j < n; j++) {
        if (IQ_BUFFER[j] == 0xa5a0055au) {
            reply("ERR capture_incomplete\n");
            return false;
        }
    }
    *capture_us = elapsed;
    return true;
}

static bool spectrum_acquire(unsigned n, unsigned rate, const uint32_t **data, unsigned *elapsed) {
    bool ok = acquire_iq(n, rate, elapsed);
    *data = IQ_BUFFER;
    return ok;
}

#include "ring_probe.h"
#include "c3_capture.h"
#include "elrs_c3.h"

static bool capture(unsigned n, unsigned divider, unsigned format) {
    unsigned elapsed;
    if (!acquire_iq(n, divider, &elapsed)) {
        if (!gain_applied) reply("ERR gain\n");
        return false;
    }
    return burst_send_capture(n, format, elapsed);
}

#define BURST_ID       "C3SDR"
#define BURST_MAX_RATE 6
#include "burst_commands.h"

static void handle_command(char *line) {
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
    if (elrs_uid_command(line)) return;
    if (elrs_telemetry_command(line)) return;
    if (elrs_follow_command(line)) return;
#ifdef RING_PROBE
    if (ring_probe_command(line)) return;
#endif
    if (spectrum_command(line, frequency_mhz, spectrum_acquire)) return;
    if (limits_command(line)) return;
    if (gain_command(line)) return;
    if (burst_common_command(line)) return;
    unsigned n;
    char extra;
    if (!strcmp(line, "CAPS")) {
        reply("CAPS VERSION GPIO SPEC SPECN SPECCAPS SPECSTAT DCT UARTBAUD RXLIMITS SERIALLEASE "
#if CONFIG_ESP_SDR_UART_ENABLED
              "DUALSERIAL "
#endif
              "TUNEEXT RX40 RX16 LPFANA GAIN HWAGC IQ8 ELRSUID ELRSHOP ELRSTLM\n");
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
        snprintf(answer, sizeof(answer), "LPF %d %u %u\n", rx_filter, rom1_chip_i2c_readReg(0x67, 1, 4) & 63,
                 rom1_chip_i2c_readReg(0x67, 1, 5) & 63);
        reply(answer);
    } else
        reply("ERR command\n");
}

#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"
#include "driver/gpio.h"

static void hotrc_c3_set_led(bool on) {
    /* ESP32-C3 SuperMini built-in blue LED is GPIO8, active LOW */
    gpio_set_level(GPIO_NUM_8, on ? 0 : 1);
}

static void hotrc_c3_state_cb(hotrc_link_state_t state, void *user_ctx) {
    (void)user_ctx;
    char msg[64];
    int n = snprintf(msg, sizeof(msg), "[HOTRC] State -> %s\r\n", hotrc_state_name(state));
    if (n > 0) burst_serial_send(msg, (size_t)n);
}

static void hotrc_c3_run(void) {
    gpio_reset_pin(GPIO_NUM_8);
    gpio_set_direction(GPIO_NUM_8, GPIO_MODE_OUTPUT);
    hotrc_c3_set_led(false);

    gpio_reset_pin(GPIO_NUM_9);
    gpio_set_direction(GPIO_NUM_9, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_9, GPIO_PULLUP_ONLY);

    hotrc_wifi_sdr_ctx_t sdr;
    hotrc_rf_backend_t backend;
    hotrc_wifi_sdr_backend_init(&sdr, &backend, 16000000UL, 1000000UL);

    hotrc_rx_t rx;
    hotrc_rx_config_t rcfg;
    hotrc_rx_default_config(&rcfg);
    rcfg.backend = &backend;
    rcfg.on_state = hotrc_c3_state_cb;
    hotrc_rx_init(&rx, &rcfg);

    /* Apply demod overrides AFTER hotrc_rx_init(), which calls sdr_backend_init()
     * and resets cfg back to defaults (expected_len=10, max_sync_errors=2)! */
    sdr.demod.cfg.expected_len = 0;    /* Raw capture of 12 bytes after 0x1BDF5D66 */
    sdr.demod.cfg.max_sync_errors = 4; /* Clean tolerance (4/32 bits) */

    /* Tune C3 Wi-Fi LO to HotRC DS600 V3 Slot 1 live TX frequency (2441 MHz) */
    tune_rx(2441);
    rx_filter = rx_bandwidth_dcap(2000000); /* Narrow RX filter (~2 MHz) for GFSK in noisy 2.4GHz */

    const char *banner = "[HOTRC] C3 Chipless RX ready. BIND=GPIO9, LED=GPIO8, Freq=2441MHz\r\n";
    burst_serial_send(banner, strlen(banner));

    uint32_t last_print_ms = 0;
    uint32_t prev_sync_hits = 0;
    int64_t  last_sync_us = 0;
    int      cur_freq_mhz = 2441;
    uint32_t last_hop_ms = 0;
    uint32_t last_sweep_ms = 0;
    uint8_t  sweep_idx = 0;
    uint32_t iq_ok_cnt = 0;
    int16_t  iq_peak = 0;
    uint32_t iq_mean = 0;
    bool last_pressed = false;
    static const struct {
        uint32_t bps;
        uint32_t sync;
        const char *label;
    } sweep_cfg[1] = {
        { 1000000UL, 0x1BDF5D66UL, "1M+data" },
    };
    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        bool pressed = (gpio_get_level(GPIO_NUM_9) == 0);
        if (pressed && !last_pressed) {
            hotrc_rx_start_bind(&rx, now_ms);
        }
        last_pressed = pressed;

        /* Auto-sweep rate / polarity / SyncWord every 2s while not linked */
        if (!hotrc_rx_is_linked(&rx) && (now_ms - last_sweep_ms >= 2000)) {
            last_sweep_ms = now_ms;
            sweep_idx = 0;
            sdr.demod.cfg.expected_len = 0;
            sdr.demod.cfg.symbol_rate_bps = sweep_cfg[0].bps;
            sdr.demod.sps = 16000000UL / sweep_cfg[0].bps;
            sdr.demod.sps_counter = 0;
            hotrc_wifi_sdr_set_sync_word(&sdr, sweep_cfg[0].sync);
        }

        /* TDMA superframe tracking (59.75 ms period, +-10 ms window):
         * After a sync hit, skip the dead gap and wake up at +49.75 ms to hunt
         * tightly across 49.75..69.75 ms. Fall back to free search if missed. */
        /* Dual-slot TX hop (2431 <-> 2441 MHz) every 1s while searching */
        if (last_sync_us == 0 && (now_ms - last_hop_ms >= 1000)) {
            last_hop_ms = now_ms;
            cur_freq_mhz = (cur_freq_mhz == 2441) ? 2431 : 2441;
            tune_rx(cur_freq_mhz);
        }

        if (last_sync_us > 0) {
            int64_t elapsed_sync_us = esp_timer_get_time() - last_sync_us;
            if (elapsed_sync_us < 49750LL) {
                vTaskDelay(1);
                continue;
            }
            if (elapsed_sync_us > 75000LL) {
                last_sync_us = 0; /* Missed window -> resume free search */
            }
        }

        /* Two-bank contiguous capture via c3_capture.h: 24000 pairs = 1.5 ms @ 16 MSps
         * (longer than an entire 1.17 ms HotRC DS600 V3 packet!). */
        capture_t cap;
        capture_run(24000u, &cap);
        if (cap.pairs >= 16000u) {
            const unsigned burst_n = cap.pairs;
            /* Fast 1-pass DC + energy estimate (step 16 = 8x faster than full scan) */
            int32_t sum_i = 0, sum_q = 0;
            uint32_t sum_abs = 0;
            unsigned cnt = 0;
            for (unsigned j = 0; j < burst_n; j += 16) {
                uint32_t w = CAPTURE_IQ[j];
                int16_t si = (int16_t)((w & 0x3FFu) << 6) >> 6;
                int16_t sq = (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
                sum_i += si;
                sum_q += sq;
                cnt++;
            }
            int16_t dc_i = (int16_t)(sum_i / (int32_t)cnt);
            int16_t dc_q = (int16_t)(sum_q / (int32_t)cnt);
            for (unsigned j = 0; j < burst_n; j += 16) {
                uint32_t w = CAPTURE_IQ[j];
                int16_t si = (int16_t)((int16_t)((w & 0x3FFu) << 6) >> 6) - dc_i;
                int16_t sq = (int16_t)((int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6) - dc_q;
                int16_t ai = (si < 0) ? -si : si;
                int16_t aq = (sq < 0) ? -sq : sq;
                if (ai > iq_peak) iq_peak = ai;
                if (aq > iq_peak) iq_peak = aq;
                sum_abs += (uint32_t)(ai + aq);
            }
            uint32_t m = sum_abs / (cnt * 2u);
            if (m > iq_mean) iq_mean = m;

            /* Fast noise gate: skip dead-quiet noise (avg 40..100), pass all TX (avg 135..216) */
            if (m >= 120u) {
                int8_t iq_pairs[256 * 2];
                for (unsigned base = 0; base < burst_n; base += 256) {
                    unsigned chunk = (burst_n - base < 256u) ? (burst_n - base) : 256u;
                    for (unsigned j = 0; j < chunk; j++) {
                        uint32_t w = CAPTURE_IQ[base + j];
                        int16_t si = (int16_t)(((int16_t)((w & 0x3FFu) << 6) >> 6) - dc_i);
                        int16_t sq = (int16_t)(((int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6) - dc_q);
                        int16_t oi = si >> 2;
                        int16_t oq = sq >> 2;
                        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
                        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;
                        iq_pairs[2 * j]     = (int8_t)oi;
                        iq_pairs[2 * j + 1] = (int8_t)oq;
                    }
                    hotrc_wifi_sdr_feed_iq(&sdr, iq_pairs, chunk, now_ms);
                }
            }
            iq_ok_cnt++;
        }

        if (sdr.demod.sync_hits > prev_sync_hits) {
            int64_t now_us = esp_timer_get_time();
            long dt_ms = (last_sync_us > 0) ? (long)((now_us - last_sync_us) / 1000LL) : 0L;
            last_sync_us = now_us;
            prev_sync_hits = sdr.demod.sync_hits;
            if (sdr.has_packet) {
                char rawline[144];
                int rn = snprintf(rawline, sizeof(rawline), "[RAW] dt=%ldms len=0x%02X:", dt_ms, (unsigned)sdr.pending_pkt.len);
                unsigned show = (sdr.pending_pkt.len < 12u) ? sdr.pending_pkt.len : 12u;
                for (unsigned bi = 0; bi < show && rn < (int)sizeof(rawline) - 6; bi++) {
                    rn += snprintf(rawline + rn, sizeof(rawline) - (size_t)rn, " %02X", sdr.pending_pkt.data[bi]);
                }
                if (rn < (int)sizeof(rawline) - 3) {
                    rawline[rn++] = '\r';
                    rawline[rn++] = '\n';
                }
                burst_serial_send(rawline, (size_t)rn);
            }
        } else if (sdr.has_packet) {
            char rawline[128];
            int rn = snprintf(rawline, sizeof(rawline), "[RAW] len=0x%02X:", (unsigned)sdr.pending_pkt.len);
            unsigned show = (sdr.pending_pkt.len < 12u) ? sdr.pending_pkt.len : 12u;
            for (unsigned bi = 0; bi < show && rn < (int)sizeof(rawline) - 6; bi++) {
                rn += snprintf(rawline + rn, sizeof(rawline) - (size_t)rn, " %02X", sdr.pending_pkt.data[bi]);
            }
            if (rn < (int)sizeof(rawline) - 3) {
                rawline[rn++] = '\r';
                rawline[rn++] = '\n';
            }
            burst_serial_send(rawline, (size_t)rn);
        }

        hotrc_rx_poll(&rx, now_ms);

        hotrc_link_state_t st = hotrc_rx_get_state(&rx);
        switch (st) {
            case HOTRC_STATE_LINKED:
                hotrc_c3_set_led(true);
                break;
            case HOTRC_STATE_BINDING:
                hotrc_c3_set_led(((now_ms / 100) % 2) == 0);
                break;
            default:
                hotrc_c3_set_led(((now_ms / 500) % 2) == 0);
                break;
        }

        if (now_ms - last_print_ms >= 200) {
            last_print_ms = now_ms;
            hotrc_channels_t ch;
            hotrc_rx_get_channels(&rx, &ch);
            char line[224];
            int n = snprintf(line, sizeof(line),
                             "[%s] %dM IQ=%lu pk=%d avg=%lu sync=%lu rej=%lu len=0x%02X\r\n",
                             hotrc_state_name(st), cur_freq_mhz,
                             (unsigned long)iq_ok_cnt, (int)iq_peak, (unsigned long)iq_mean,
                             (unsigned long)sdr.demod.sync_hits, (unsigned long)sdr.demod.len_rejects,
                             (unsigned)sdr.demod.last_len);
            if (n > 0) burst_serial_send(line, (size_t)n);
            iq_peak = 0;
            iq_mean = 0;
        }
        /* Yield 1 tick every 20 bursts so IDLE resets watchdog without going deaf 99% of the time */
        /* Yield 1 tick every 64 bursts to triple RF listening duty cycle while feeding watchdog */
        if ((iq_ok_cnt % 64u) == 0u) {
            vTaskDelay(1);
        }
    }
}

#include "hotrc_spec.h"

void app_main(void) {
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        e = nvs_flash_init();
    }
    ESP_ERROR_CHECK(e);
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 8192, .rx_buffer_size = 8192};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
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
    /* USB may be unplugged when the host uses the UART bridge. */
    (void)usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(100));
    ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
    burst_serial_init();
    hotrc_c3_run();
    /* Spectrogram paused: hotrc_spec_run(); */
}
