#ifndef HOTRC_C3_H
#define HOTRC_C3_H

/* HotRC DS600 V3 diagnostic receiver for ESP32-C3.
 *
 * The C3 has one CPU core, so unlike hotrc_s3.h this loop does not try to
 * capture and demodulate on separate cores. The dump engine fills CAPTURE_IQ;
 * after capture_run() returns, the same portable DSSS decoder used by S3 is
 * run on the CPU. CAPTURE_IQ holds 24000 pairs = 1.5 ms at 16 MS/s, enough for
 * a complete 1092 us HotRC frame (including its SyncWord).
 *
 * This is deliberately a serial diagnostic first: no PWM, BIND or FHSS is
 * claimed here. GPIO assignment and servo failsafe must be added separately. */

#include <stdio.h>
#include <string.h>
#include "hotrc_dsss.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HOTRC_C3_BURST_N       24000u
#define HOTRC_C3_MAX_BITS       1600u
#define HOTRC_C3_MIN_AVG          80u
#define HOTRC_C3_FREQ_MHZ       2441

static int8_t  hotrc_c3_pp_buf[HOTRC_C3_BURST_N * 2];
static uint8_t hotrc_c3_bits[HOTRC_C3_MAX_BITS];

static void hotrc_c3_run(void) {
    uint32_t last_print_ms = 0;
    uint32_t pkt_count = 0;
    uint32_t crc_fail_count = 0;
    uint32_t iq_ok_cnt = 0;
    int16_t iq_peak = 0;
    uint32_t iq_mean = 0;
    int64_t last_pkt_us = 0;

    /* app_main() prepares the default channel first. Re-prepare after moving
     * to the known HotRC channel so the LO and gain are actually configured
     * for 2441 MHz rather than merely changing a software variable. */
    frequency_mhz = HOTRC_C3_FREQ_MHZ;
    rx_ready = false;
    prepare_rx();
    rx_filter = rx_bandwidth_dcap(2000000);

    const char *banner =
        "[HOTRC-C3] DSSS diagnostic RX ready. Freq=2441MHz, 16MSps; PWM/BIND not enabled\r\n";
    burst_serial_send(banner, strlen(banner));

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        capture_t cap;

        /* capture_run() uses the C3 two-bank dump engine. Apply the same
         * 2 MHz baseband filter as the S3 path around the snapshot. */
        rx_filter_apply();
        capture_run(HOTRC_C3_BURST_N, &cap);
        rx_filter_restore();

        if (cap.pairs >= 16000u) {
            const unsigned n = cap.pairs;
            int32_t sum_i = 0, sum_q = 0;
            unsigned cnt = 0;

            /* Fast DC estimate; the full buffer is converted below. */
            for (unsigned j = 0; j < n; j += 16) {
                uint32_t w = CAPTURE_IQ[j];
                int16_t si = (int16_t)((w & 0x3FFu) << 6) >> 6;
                int16_t sq = (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
                sum_i += si;
                sum_q += sq;
                cnt++;
            }
            int16_t dc_i = (int16_t)(sum_i / (int32_t)cnt);
            int16_t dc_q = (int16_t)(sum_q / (int32_t)cnt);

            uint32_t sum_abs = 0;
            int16_t pk = iq_peak;
            for (unsigned j = 0; j < n; j++) {
                uint32_t w = CAPTURE_IQ[j];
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
                hotrc_c3_pp_buf[2 * j] = (int8_t)oi;
                hotrc_c3_pp_buf[2 * j + 1] = (int8_t)oq;
            }
            iq_peak = pk;
            uint32_t mean = sum_abs / (n * 2u);
            if (mean > iq_mean) iq_mean = mean;
            iq_ok_cnt++;

            /* Avoid spending the single CPU core on pure noise. The threshold
             * is intentionally low; it can be tuned from [STAT] avg values. */
            if (mean >= HOTRC_C3_MIN_AVG) {
                unsigned nbits = hotrc_dsss_extract_bits(hotrc_c3_pp_buf, n,
                                                          hotrc_c3_bits,
                                                          HOTRC_C3_MAX_BITS);
                hotrc_dsss_frame_t frame;
                if (hotrc_dsss_find_frame(hotrc_c3_bits, nbits, &frame,
                                          &crc_fail_count)) {
                    int64_t frame_us = esp_timer_get_time();
                    long dt_ms = (last_pkt_us > 0)
                        ? (long)((frame_us - last_pkt_us) / 1000LL) : 0L;
                    last_pkt_us = frame_us;
                    pkt_count++;

                    char sync_str[16] = "";
                    if (frame.has_sync) {
                        snprintf(sync_str, sizeof(sync_str), " sync=%08lX",
                                 (unsigned long)frame.sync_word);
                    }
                    char chline[192];
                    int cn = snprintf(chline, sizeof(chline),
                                      "[CH] %dM dt=%ldms err=%u/%u%s CH1=%u CH2=%u CH3=%u CH4=%u CH5=%u CH6=%u\r\n",
                                      HOTRC_C3_FREQ_MHZ, dt_ms,
                                      (unsigned)frame.err_sum, (unsigned)frame.err_max,
                                      sync_str,
                                      (unsigned)frame.pwm_us[0], (unsigned)frame.pwm_us[1],
                                      (unsigned)frame.pwm_us[2], (unsigned)frame.pwm_us[3],
                                      (unsigned)frame.pwm_us[4], (unsigned)frame.pwm_us[5]);
                    if (cn > 0) burst_serial_send(chline, (size_t)cn);
                }
            }
        }

        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char line[192];
            int n = snprintf(line, sizeof(line),
                             "[STAT] %dM IQ=%lu pk=%d avg=%lu ok=%lu crc_fail=%lu\r\n",
                             HOTRC_C3_FREQ_MHZ, (unsigned long)iq_ok_cnt, (int)iq_peak,
                             (unsigned long)iq_mean, (unsigned long)pkt_count,
                             (unsigned long)crc_fail_count);
            if (n > 0) burst_serial_send(line, (size_t)n);
            iq_peak = 0;
            iq_mean = 0;
        }

        /* Keep the IDLE task and USB serial responsive without going deaf for
         * a long time on the single-core C3. */
        if ((iq_ok_cnt & 31u) == 0u) vTaskDelay(1);
    }
}

#endif /* HOTRC_C3_H */
