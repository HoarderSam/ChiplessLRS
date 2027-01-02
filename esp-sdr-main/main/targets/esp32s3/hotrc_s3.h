#ifndef HOTRC_S3_H
#define HOTRC_S3_H

/* HotRC DS600 V3 (F-06AT-V01) chipless GFSK receiver for ESP32-S3 / T-Display-S3.
 * Core 0: continuous IQ capture (initial 2441 MHz, 16 MSps, 2 MHz RX filter).
 * Core 1 (dual-core builds only): FM discriminator + Q8 edge-tracking PLL over
 *         the FULL 1024 us burst, then LT8910 125 kbps 4->32 DSSS decoder +
 *         CRC-16/CCITT-ref verification + 6 x 11-bit RC channel unpacking
 *         (pwm_us = raw + 400). Unicore builds run both tasks on core 0.
 * BIND button: GPIO0 (BOOT). */

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"

#define HOTRC_S3_BURST_N        16384u
#define HOTRC_S3_MAX_BITS        1280u
#define HOTRC_S3_HDR_MAX_ERR        4u
#define HOTRC_S3_SYM_MAX_ERR        5u
#define HOTRC_S3_PKT_BYTES         13u   /* len(1) + type(1) + payload(9) + crc16(2) */
#define HOTRC_S3_PKT_NIBS          26u   /* 26 x 32 = 832 bits (832 us) */
#define HOTRC_S3_PKT_BITS       (HOTRC_S3_PKT_NIBS * 32u)
#define HOTRC_S3_SYNC_OFFSET      260u   /* 8 x 32 sync + 4-bit raw 0x5 trailer */
#define HOTRC_S3_PWM_OFFSET_US    400u
#define HOTRC_S3_MIN_AVG           80u   /* skip decode on pure noise (matches C3/ESP32) */
/* Diagnostic: park on 2441 MHz without hopping to isolate decoder/RF from
 * FHSS phase. Set to 0 for normal candidate hopping. */
#define HOTRC_S3_FIXED_FREQ         1
/* LO offset in kHz. Narrow-H report shows carriers at nominal -236 kHz.
 * Set to -236 to center the signal; 0 keeps LO at nominal. */
#define HOTRC_S3_FOFS_KHZ           0

#include "hotrc_dsss.h"

/* Keep the S3 names as aliases while both targets use the portable decoder. */
#define HOTRC_S3_NIB_CW             hotrc_dsss_nib_cw
typedef hotrc_dsss_frame_t hotrc_s3_frame_t;
#define hotrc_s3_extract_bits       hotrc_dsss_extract_bits
#define hotrc_s3_get_u32            hotrc_dsss_get_u32
#define hotrc_s3_crc16              hotrc_dsss_crc16
#define hotrc_s3_best_nib           hotrc_dsss_best_nib
#define hotrc_s3_decode_nib_track   hotrc_dsss_decode_nib_track
#define hotrc_s3_try_decode_at      hotrc_dsss_try_decode_at
#define hotrc_s3_find_frame         hotrc_dsss_find_frame

static int8_t  s3_pp_buf[2][HOTRC_S3_BURST_N * 2];
static uint8_t s3_bits[HOTRC_S3_MAX_BITS];
static volatile int      s3_ready_idx = -1;
static volatile int      s3_ready_freq_mhz = 2441;
static volatile uint32_t s3_ready_ms  = 0;
static volatile uint32_t s3_ready_mean[2] = {0, 0};
static volatile uint32_t s3_iq_ok     = 0;
static volatile uint32_t s3_iq_drop   = 0;
static volatile uint32_t s3_cap_fail  = 0;
static volatile uint32_t s3_cap_us_max = 0;
static volatile uint32_t s3_retune_count = 0;
static volatile uint32_t s3_retune_us_max = 0;
static volatile uint32_t s3_decode_attempt = 0;
static volatile uint32_t s3_hdr_hit = 0;
static volatile uint32_t s3_best_hdr_err = 255;
static volatile int16_t  s3_iq_peak   = 0;
static volatile uint32_t s3_iq_mean   = 0;
static volatile int      s3_freq_mhz  = 2441;
static volatile int64_t  s3_last_pkt_us = 0;

static void hotrc_s3_state_cb(hotrc_link_state_t state, void *user) {
    (void)user;
    char msg[48];
    int n = snprintf(msg, sizeof(msg), "[HOTRC-S3] State -> %s\r\n", hotrc_state_name(state));
    if (n > 0) burst_serial_send(msg, (size_t)n);
}

static int hotrc_s3_retune_cb(void *user_ctx, uint32_t frequency_mhz) {
    (void)user_ctx;
    int64_t started_us = esp_timer_get_time();
    int rc = hotrc_esp_sdr_retune((unsigned)frequency_mhz);
    uint32_t elapsed_us = (uint32_t)(esp_timer_get_time() - started_us);
    s3_retune_count++;
    if (elapsed_us > s3_retune_us_max) s3_retune_us_max = elapsed_us;
    return rc;
}

static void hotrc_s3_demod_task(void *arg) {
    (void)arg;
    hotrc_wifi_sdr_ctx_t sdr;
    hotrc_rf_backend_t backend;
    hotrc_wifi_sdr_backend_init(&sdr, &backend, 16000000UL, 1000000UL);
    hotrc_wifi_sdr_backend_set_retune(&sdr, hotrc_s3_retune_cb, NULL);

    hotrc_rx_t rx;
    hotrc_rx_config_t rcfg;
    hotrc_rx_default_config(&rcfg);
    rcfg.backend = &backend;
    rcfg.on_state = hotrc_s3_state_cb;
#if HOTRC_S3_FIXED_FREQ
    /* Fixed-frequency diagnostic: do not configure hopping. The RX stays on
     * the initial 2441 MHz LO so decoder/RF can be tested without FHSS phase. */
    rcfg.protocol.configured = false;
    rcfg.protocol.hop_count = 0;
#else
    /* The default protocol left configured=false, so service_hop() returned
     * and the initial prepare_rx(2441) setup remained the only LO setting.
     * Enable the experimental candidate explicitly; H order and the 5 ms slot
     * remain candidate settings, not a validated over-air schedule. */
    rcfg.protocol = hotrc_ds600_v3_protocol;
#endif
    hotrc_rx_init(&rx, &rcfg);

    uint32_t last_print_ms = 0;
    uint32_t pkt_count = 0;
    uint32_t crc_fail_count = 0;
    bool last_pressed = false;
    uint8_t last_channel = sdr.current_channel;

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        bool pressed = (gpio_get_level(GPIO_NUM_0) == 0);
        if (pressed && !last_pressed) {
            hotrc_rx_start_bind(&rx, now_ms);
        }
        last_pressed = pressed;

        int idx = s3_ready_idx;
        if (idx >= 0) {
            int frame_freq_mhz = s3_ready_freq_mhz;
            uint32_t frame_mean = s3_ready_mean[idx];
            s3_ready_idx = -1;
            /* Skip the expensive DSSS search on pure noise. The capture
             * task preempts the demod task on UNICORE; decoding noise wastes
             * tens of ms and starves capture and hop scheduling. */
            if (frame_mean < HOTRC_S3_MIN_AVG) {
                /* fall through to hop poll without decoding */
            } else {
            s3_decode_attempt++;
            unsigned nbits = hotrc_s3_extract_bits(s3_pp_buf[idx], HOTRC_S3_BURST_N,
                                                   s3_bits, HOTRC_S3_MAX_BITS);
            hotrc_s3_frame_t frame;
            uint32_t crc_before = crc_fail_count;
            uint32_t pkt_before = pkt_count;
            if (hotrc_s3_find_frame(s3_bits, nbits, &frame, &crc_fail_count)) {
                int64_t now_us = esp_timer_get_time();
                long dt_ms = (s3_last_pkt_us > 0) ? (long)((now_us - s3_last_pkt_us) / 1000LL) : 0L;
                s3_last_pkt_us = now_us;
                pkt_count++;

                char sync_str[16] = "";
                if (frame.has_sync) {
                    snprintf(sync_str, sizeof(sync_str), " sync=%08lX", (unsigned long)frame.sync_word);
                }
                char chline[192];
                int cn = snprintf(chline, sizeof(chline),
                                  "[CH] %dM dt=%ldms err=%u/%u%s CH1=%u CH2=%u CH3=%u CH4=%u CH5=%u CH6=%u\r\n",
                                  frame_freq_mhz, dt_ms,
                                  (unsigned)frame.err_sum, (unsigned)frame.err_max,
                                  sync_str,
                                  (unsigned)frame.pwm_us[0], (unsigned)frame.pwm_us[1],
                                  (unsigned)frame.pwm_us[2], (unsigned)frame.pwm_us[3],
                                  (unsigned)frame.pwm_us[4], (unsigned)frame.pwm_us[5]);
                if (cn > 0) burst_serial_send(chline, (size_t)cn);
            } else {
                /* Track header hits (CRC fail or success) and best header
                 * error to distinguish "no header" from "header but bad CRC". */
                if (crc_fail_count > crc_before) s3_hdr_hit++;
                /* Scan for minimum 0xA nibble error across all positions. */
                if (nbits >= HOTRC_S3_PKT_BITS) {
                    uint32_t best = 32;
                    for (unsigned p = 0; p + HOTRC_S3_PKT_BITS <= nbits; p++) {
                        uint32_t w = hotrc_s3_get_u32(s3_bits, p);
                        uint32_t e = (uint32_t)__builtin_popcount(w ^ hotrc_dsss_nib_cw[0xAu]);
                        if (e < best) best = e;
                        if (best == 0) break;
                    }
                    if (best < s3_best_hdr_err) s3_best_hdr_err = best;
                }
                (void)pkt_before;
            }
            }
        } else {
            vTaskDelay(1);
        }

        /* Hop scheduling must not depend on a buffer/packet being ready.
         * Refresh time after decoding so a long decode cannot delay the poll. */
        now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
#if HOTRC_S3_FIXED_FREQ
        /* Fixed diagnostic: no hopping, stay on initial LO. */
        (void)rx;
#else
        hotrc_rx_poll(&rx, now_ms);
#endif
        /* Do not discard ready IQ here. Each buffer carries the frequency
         * of its own capture and remains decodable after an LO retune. */
        if (sdr.current_channel != last_channel) {
            last_channel = sdr.current_channel;
            s3_freq_mhz = (int)(HOTRC_V3_CHANNEL_BASE_MHZ + last_channel);
        }

        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char line[320];
            int n = snprintf(line, sizeof(line),
                             "[STAT] %dM fofs=%d IQ=%lu drop=%lu cap_fail=%lu cap_us=%lu pk=%d avg=%lu ok=%lu crc_fail=%lu dec=%lu hdr=%lu best=%lu retune=%lu retune_us=%lu lpf=%d\r\n",
                             (int)s3_freq_mhz, s3_fofs,
                             (unsigned long)s3_iq_ok,
                             (unsigned long)s3_iq_drop,
                             (unsigned long)s3_cap_fail,
                             (unsigned long)s3_cap_us_max,
                             (int)s3_iq_peak,
                             (unsigned long)s3_iq_mean,
                             (unsigned long)pkt_count,
                             (unsigned long)crc_fail_count,
                             (unsigned long)s3_decode_attempt,
                             (unsigned long)s3_hdr_hit,
                             (unsigned long)s3_best_hdr_err,
                             (unsigned long)s3_retune_count,
                             (unsigned long)s3_retune_us_max,
                             rx_filter);
            if (n > 0) burst_serial_send(line, (size_t)n);
            s3_iq_peak = 0;
            s3_iq_mean = 0;
            s3_cap_us_max = 0;
            s3_retune_us_max = 0;
        }
    }
}

static void hotrc_s3_run(void) {
    gpio_reset_pin(GPIO_NUM_0);
    gpio_set_direction(GPIO_NUM_0, GPIO_MODE_INPUT);
    gpio_set_pull_mode(GPIO_NUM_0, GPIO_PULLUP_ONLY);

    hotrc_s3_quiet = true;
    /* app_main() prepared the default channel first. Re-prepare the complete
     * RX/gain setup at the HotRC channel instead of only changing the LO. */
    s3_fofs = HOTRC_S3_FOFS_KHZ;
    frequency_mhz = 2441;
    rx_ready = false;
    prepare_rx();
    /* rx_bandwidth_dcap() takes MHz, not Hz. Keep the result: rx_filter=-1
     * would leave the PHY filter untouched during every capture. */
    rx_filter = rx_bandwidth_dcap(2);

#if HOTRC_S3_FIXED_FREQ
    const char *banner = "[HOTRC-S3] Chipless RX ready. BIND=GPIO0, initial=2441MHz, FIXED (no hop) for decoder test\r\n";
#else
    const char *banner = "[HOTRC-S3] Chipless RX ready. BIND=GPIO0, initial=2441MHz, FHSS=candidate 12ch\r\n";
#endif
    burst_serial_send(banner, strlen(banner));

    /* CONFIG_FREERTOS_UNICORE=y leaves only core 0. Never request core 1
     * in that configuration: xTaskCreatePinnedToCore() then asserts and resets
     * the chip. Keep the demodulator on core 1 only for multicore builds. */
#if defined(CONFIG_FREERTOS_UNICORE) && CONFIG_FREERTOS_UNICORE
    xTaskCreate(hotrc_s3_demod_task, "hotrc_demod", 8192, NULL, 5, NULL);
#elif defined(CONFIG_FREERTOS_NUMBER_OF_CORES) && (CONFIG_FREERTOS_NUMBER_OF_CORES > 1)
    xTaskCreatePinnedToCore(hotrc_s3_demod_task, "hotrc_demod", 8192, NULL, 5, NULL, 1);
#else
    xTaskCreate(hotrc_s3_demod_task, "hotrc_demod", 8192, NULL, 5, NULL);
#endif

    int wr_idx = 0;
    static const int fofs_tbl[3] = {0, 200, -200};
    int fofs_idx = 0;
    uint32_t last_fofs_ms = 0;
    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        /* Crystal offset confirmed ~0 kHz by [BITS] test:
         * fofs=+200 -> pure FF, fofs=-200 -> pure 00, fofs=0 -> balanced bitstream. */
        (void)fofs_tbl; (void)fofs_idx; (void)last_fofs_ms;

        int64_t capture_started_us = esp_timer_get_time();
        unsigned capture_freq_mhz = 0;
        bool capture_ok = capture_with_frequency(HOTRC_S3_BURST_N, 6, 0, &capture_freq_mhz);
        uint32_t capture_elapsed_us = (uint32_t)(esp_timer_get_time() - capture_started_us);
        if (capture_elapsed_us > s3_cap_us_max) s3_cap_us_max = capture_elapsed_us;
        if (!capture_ok) s3_cap_fail++;
        if (capture_ok) {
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
                s3_ready_freq_mhz = (int)capture_freq_mhz;
                s3_ready_mean[wr_idx] = m;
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
