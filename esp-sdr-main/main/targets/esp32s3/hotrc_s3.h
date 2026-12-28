#ifndef HOTRC_S3_H
#define HOTRC_S3_H

/* Dual-core HotRC DS600 V3 chipless GFSK receiver for ESP32-S3 / ESP32-S3-Zero.
 * Core 0: continuous IQ capture (2431 <-> 2441 MHz, 16 MSps, 2 MHz RX filter).
 * Core 1: Q8 edge-tracking PLL + 0x1BDF5D66 SyncWord + raw packet logging.
 * BIND button: GPIO0 (BOOT). */

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"

#define HOTRC_S3_BURST_N 16384u

static int8_t  s3_pp_buf[2][HOTRC_S3_BURST_N * 2];
static volatile int      s3_ready_idx = -1;
static volatile uint32_t s3_ready_ms  = 0;
static volatile uint32_t s3_iq_ok     = 0;
static volatile uint32_t s3_iq_drop   = 0;
static volatile int16_t  s3_iq_peak   = 0;
static volatile uint32_t s3_iq_mean   = 0;
static volatile int      s3_freq_mhz  = 2441;
static volatile int64_t  s3_last_sync_us = 0;

static void hotrc_s3_state_cb(hotrc_link_state_t state, void *user) {
    (void)user;
    char msg[48];
    int n = snprintf(msg, sizeof(msg), "[HOTRC-S3] State -> %s\r\n", hotrc_state_name(state));
    if (n > 0) burst_serial_send(msg, (size_t)n);
}

static void hotrc_s3_demod_task(void *arg) {
    (void)arg;
    hotrc_wifi_sdr_ctx_t sdr;
    hotrc_rf_backend_t backend;
    hotrc_wifi_sdr_backend_init(&sdr, &backend, 16000000UL, 1000000UL);

    hotrc_rx_t rx;
    hotrc_rx_config_t rcfg;
    hotrc_rx_default_config(&rcfg);
    rcfg.backend = &backend;
    rcfg.on_state = hotrc_s3_state_cb;
    hotrc_rx_init(&rx, &rcfg);

    /* Apply overrides AFTER hotrc_rx_init() so they are not wiped by memset() */
    sdr.demod.cfg.expected_len = 0;
    sdr.demod.cfg.max_sync_errors = 3;
    hotrc_wifi_sdr_set_sync_word(&sdr, 0x5203FE2EUL);

    uint32_t last_print_ms = 0;
    uint32_t last_bits_ms = 0;
    uint32_t prev_sync_hits = 0;
    bool last_pressed = false;

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        bool pressed = (gpio_get_level(GPIO_NUM_0) == 0);
        if (pressed && !last_pressed) {
            hotrc_rx_start_bind(&rx, now_ms);
        }
        last_pressed = pressed;

        int idx = s3_ready_idx;
        if (idx >= 0) {
            uint32_t cap_ms = s3_ready_ms;
            s3_ready_idx = -1;
            const int8_t *iq = s3_pp_buf[idx];
            if (s3_iq_mean >= 150u && (cap_ms - last_bits_ms >= 1000u)) {
                uint8_t raw_b[24];
                unsigned trans = 0;
                int prev_bit = -1;
                for (unsigned byte_i = 0; byte_i < 24u; byte_i++) {
                    uint8_t b = 0;
                    for (unsigned bit_i = 0; bit_i < 8u; bit_i++) {
                        unsigned s0 = (byte_i * 8u + bit_i) * 16u + 8u;
                        int cur_bit = 0;
                        if (s0 + 1u < HOTRC_S3_BURST_N) {
                            int32_t i0 = iq[2u * (s0 - 1u)], q0 = iq[2u * (s0 - 1u) + 1u];
                            int32_t i1 = iq[2u * s0],        q1 = iq[2u * s0 + 1u];
                            cur_bit = ((i0 * q1 - q0 * i1) > 0) ? 1 : 0;
                        }
                        if (byte_i < 4u && prev_bit >= 0 && cur_bit != prev_bit) trans++;
                        prev_bit = cur_bit;
                        b = (uint8_t)((b << 1) | (uint8_t)cur_bit);
                    }
                    raw_b[byte_i] = b;
                }
                if (trans >= 10u) {
                    last_bits_ms = cap_ms;
                    char bline[160];
                    int bn = snprintf(bline, sizeof(bline), "[BITS] tr=%u avg=%lu:", trans, (unsigned long)s3_iq_mean);
                    for (unsigned byte_i = 0; byte_i < 24u && bn < (int)sizeof(bline) - 6; byte_i++) {
                        bn += snprintf(bline + bn, sizeof(bline) - (size_t)bn, " %02X", raw_b[byte_i]);
                    }
                    if (bn < (int)sizeof(bline) - 3) {
                        bline[bn++] = '\r';
                        bline[bn++] = '\n';
                    }
                    burst_serial_send(bline, (size_t)bn);
                }
            }
            hotrc_wifi_sdr_feed_iq(&sdr, iq, HOTRC_S3_BURST_N, cap_ms);

            if (sdr.demod.sync_hits > prev_sync_hits) {
                int64_t now_us = esp_timer_get_time();
                long dt_ms = (s3_last_sync_us > 0) ? (long)((now_us - s3_last_sync_us) / 1000LL) : 0L;
                s3_last_sync_us = now_us;
                prev_sync_hits = sdr.demod.sync_hits;
                if (sdr.has_packet) {
                    char rawline[144];
                    int rn = snprintf(rawline, sizeof(rawline), "[RAW] %dM fofs=%d dt=%ldms avg=%lu len=0x%02X:",
                                      (int)s3_freq_mhz, s3_fofs, dt_ms, (unsigned long)s3_iq_mean, (unsigned)sdr.pending_pkt.len);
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
            }
            hotrc_rx_poll(&rx, now_ms);
        } else {
            vTaskDelay(1);
        }

        if (now_ms - last_print_ms >= 200) {
            last_print_ms = now_ms;
            char line[128];
            int n = snprintf(line, sizeof(line),
                             "[%s] %dM fofs=%d IQ=%lu drop=%lu pk=%d avg=%lu sync=%lu len=0x%02X\r\n",
                             hotrc_state_name(hotrc_rx_get_state(&rx)),
                             (int)s3_freq_mhz, s3_fofs,
                             (unsigned long)s3_iq_ok,
                             (unsigned long)s3_iq_drop,
                             (int)s3_iq_peak,
                             (unsigned long)s3_iq_mean,
                             (unsigned long)sdr.demod.sync_hits,
                             (unsigned)sdr.demod.last_len);
            if (n > 0) burst_serial_send(line, (size_t)n);
            s3_iq_peak = 0;
            s3_iq_mean = 0;
        }
    }
}

static void hotrc_s3_run(void) {
    gpio_reset_pin(GPIO_NUM_0);
    gpio_set_direction(GPIO_NUM_0, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_0, GPIO_PULLUP_ONLY);

    hotrc_s3_quiet = true;
    s3_tune(2441);
    rx_bandwidth_dcap(2000000);

    const char *banner = "[HOTRC-S3] Dual-core Chipless RX ready. BIND=GPIO0, Freq=2431/2441MHz\r\n";
    burst_serial_send(banner, strlen(banner));

    xTaskCreatePinnedToCore(hotrc_s3_demod_task, "hotrc_demod", 8192, NULL, 5, NULL, 1);

    int wr_idx = 0;
    static const int fofs_tbl[3] = {0, 200, -200};
    int fofs_idx = 0;
    uint32_t last_fofs_ms = 0;
    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        /* Crystal offset confirmed ~0 kHz by [BITS] test:
         * fofs=+200 -> pure FF, fofs=-200 -> pure 00, fofs=0 -> balanced bitstream. */
        (void)fofs_tbl; (void)fofs_idx; (void)last_fofs_ms;

        if (capture(HOTRC_S3_BURST_N, 6, 0)) {
            int32_t sum_i = 0, sum_q = 0;
            for (unsigned j = 0; j < HOTRC_S3_BURST_N; j += 8) {
                uint32_t w = IQ_BUFFER[j];
                sum_i += (int16_t)((w & 0x3FFu) << 6) >> 6;
                sum_q += (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
            }
            int16_t dc_i = (int16_t)(sum_i / (int32_t)(HOTRC_S3_BURST_N / 8));
            int16_t dc_q = (int16_t)(sum_q / (int32_t)(HOTRC_S3_BURST_N / 8));

            int8_t *dst = s3_pp_buf[wr_idx];
            uint32_t sum_abs = 0;
            int16_t pk = s3_iq_peak;
            for (unsigned j = 0; j < HOTRC_S3_BURST_N; j++) {
                uint32_t w = IQ_BUFFER[j];
                int16_t si = (int16_t)(((int16_t)((w & 0x3FFu) << 6) >> 6) - dc_i);
                int16_t sq = (int16_t)(((int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6) - dc_q);
                int16_t ai = (si < 0) ? -si : si;
                int16_t aq = (sq < 0) ? -sq : sq;
                if (ai > pk) pk = ai;
                if (aq > pk) pk = aq;
                sum_abs += (uint32_t)(ai + aq);
                int16_t oi = si >> 2;
                int16_t oq = sq >> 2;
                if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
                if (oq > 127) oq = 127; else if (oq < -128) oq = -128;
                dst[2 * j]     = (int8_t)oi;
                dst[2 * j + 1] = (int8_t)oq;
            }
            s3_iq_peak = pk;
            uint32_t m = sum_abs / (HOTRC_S3_BURST_N * 2u);
            if (m > s3_iq_mean) s3_iq_mean = m;

            if (s3_ready_idx < 0) {
                s3_ready_ms = now_ms;
                s3_ready_idx = wr_idx;
                wr_idx ^= 1;
            } else {
                s3_iq_drop++;
            }
            s3_iq_ok++;
        }
        if ((s3_iq_ok % 64u) == 0u) {
            vTaskDelay(1);
        }
    }
}

#endif /* HOTRC_S3_H */
