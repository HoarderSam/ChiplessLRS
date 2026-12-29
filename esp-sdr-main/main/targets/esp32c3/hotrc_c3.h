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
#define HOTRC_C3_TDMA_WAKE_US  49750u
#define HOTRC_C3_TDMA_RESET_US 250000u
#define HOTRC_C3_DUPLICATE_WINDOW_US 10000u

/* Packed-C3 IQ adapter for the portable DSP. It performs exactly the same
 * scaling, DC removal, FM discrimination and edge PLL as
 * hotrc_dsss_extract_bits(), but reads the 10-bit I/Q words directly from the
 * RF dump. This avoids a 48 KB int8 copy in BSS. */
static unsigned hotrc_c3_extract_bits(const uint32_t *iq, size_t n,
                                      int16_t dc_i, int16_t dc_q,
                                      uint8_t *out, unsigned max_bits) {
    const int32_t sps_q8 = 4096;
    const int32_t half_sps_q8 = 2048;
    int16_t i_hist = 0, q_hist = 0;
    int16_t prev_i = 0, prev_q = 0;
    int32_t dc_est = 0;
    int32_t phase_q8 = 0;
    uint8_t prev_sign = 0;
    unsigned nb = 0;

    for (size_t k = 0; k < n && nb < max_bits; k++) {
        uint32_t w = iq[k];
        int16_t raw_i = (int16_t)((w & 0x3FFu) << 6) >> 6;
        int16_t raw_q = (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
        int16_t si = (int16_t)(raw_i - dc_i);
        int16_t sq = (int16_t)(raw_q - dc_q);
        int16_t oi = si >> 2;
        int16_t oq = sq >> 2;
        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;

        int16_t cur_i = (int16_t)((oi + i_hist) >> 1);
        int16_t cur_q = (int16_t)((oq + q_hist) >> 1);
        i_hist = oi;
        q_hist = oq;

        int32_t fm = (int32_t)prev_i * (int32_t)cur_q -
                     (int32_t)prev_q * (int32_t)cur_i;
        prev_i = cur_i;
        prev_q = cur_q;

        dc_est += ((fm << 8) - dc_est) >> 10;
        int32_t metric = fm - (dc_est >> 8);
        uint8_t cur_sign = (metric > 0) ? 1u : 0u;

        if (cur_sign != prev_sign) {
            if (phase_q8 > half_sps_q8) {
                phase_q8 += (sps_q8 - phase_q8) >> 1;
            } else {
                phase_q8 >>= 1;
            }
            prev_sign = cur_sign;
        }

        int32_t prev_phase = phase_q8;
        phase_q8 += 256;
        if (prev_phase < half_sps_q8 && phase_q8 >= half_sps_q8) {
            out[nb++] = cur_sign;
        }
        while (phase_q8 >= sps_q8) phase_q8 -= sps_q8;
    }
    return nb;
}

static bool hotrc_c3_same_payload(const hotrc_dsss_frame_t *a,
                                  const hotrc_dsss_frame_t *b) {
    if (a->crc_rx != b->crc_rx) return false;
    for (unsigned ch = 0; ch < HOTRC_CHANNEL_COUNT; ch++) {
        if (a->raw[ch] != b->raw[ch]) return false;
    }
    return true;
}

static bool hotrc_c3_is_duplicate(const hotrc_dsss_frame_t *last,
                                  const hotrc_dsss_frame_t *cur,
                                  int64_t last_air_us, int64_t cur_air_us) {
    if (last_air_us <= 0) return false;
    int64_t delta = (cur_air_us >= last_air_us)
        ? cur_air_us - last_air_us : last_air_us - cur_air_us;
    /* Live packets are about 59.75 ms apart. A shorter window rejects
     * overlapping captures of the same packet without hiding normal repeats. */
    return delta <= HOTRC_C3_DUPLICATE_WINDOW_US &&
           hotrc_c3_same_payload(last, cur);
}

static void hotrc_c3_run(void) {
    uint32_t last_print_ms = 0;
    uint32_t pkt_count = 0;
    uint32_t dup_count = 0;
    uint32_t crc_fail_count = 0;
    uint32_t cap_fail_count = 0;
    uint32_t cap_elapsed_max = 0;
    uint32_t iq_ok_cnt = 0;
    int16_t iq_peak = 0;
    uint32_t iq_mean = 0;
    int64_t last_pkt_us = 0;       /* TDMA reference; may be reset */
    int64_t last_valid_air_us = 0; /* last unique frame for dt */
    int64_t last_seen_air_us = 0;  /* duplicate history; never reset by TDMA */
    hotrc_dsss_frame_t last_frame;
    bool have_last_frame = false;

    /* The reserved C3 RF block contains 32768 words. The capture uses the
     * first 24000; its unused tail is scratch for the 1600-bit decoder buffer.
     * Keeping this buffer out of BSS is required by sram_guard.ld. */
    uint8_t *bits = (uint8_t *)(CAPTURE_IQ + HOTRC_C3_BURST_N);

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
        int64_t now_us = esp_timer_get_time();
        uint32_t now_ms = (uint32_t)(now_us / 1000ULL);

        /* The live captures show a 59.75 ms superframe. After a valid frame,
         * sleep through the dead gap and resume searching shortly before the
         * next expected frame. This avoids spending the single C3 core on
         * noise while retaining a wide window for timing error. */
        if (last_pkt_us > 0) {
            int64_t elapsed_us = now_us - last_pkt_us;
            if (elapsed_us < 0) {
                last_pkt_us = 0;
            } else if (elapsed_us < HOTRC_C3_TDMA_WAKE_US) {
                vTaskDelay(1);
                continue;
            } else if (elapsed_us > HOTRC_C3_TDMA_RESET_US) {
                last_pkt_us = 0;
            }
        }

        capture_t cap;

        /* capture_run() uses the C3 two-bank dump engine. Apply the same
         * 2 MHz baseband filter as the S3 path around the snapshot. */
        rx_filter_apply();
        capture_run(HOTRC_C3_BURST_N, &cap);
        rx_filter_restore();

        int64_t cap_end_us = esp_timer_get_time();
        uint32_t cap_elapsed = (uint32_t)(cap_end_us - cap.start_us);
        if (cap_elapsed > cap_elapsed_max) cap_elapsed_max = cap_elapsed;
        if (cap.pairs < 16000u) cap_fail_count++;

        if (cap.pairs >= 16000u) {
            const unsigned n = cap.pairs;
            int32_t sum_i = 0, sum_q = 0;
            unsigned cnt = 0;

            /* Fast DC estimate; packed samples are demodulated below. */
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

            }
            iq_peak = pk;
            uint32_t mean = sum_abs / (n * 2u);
            if (mean > iq_mean) iq_mean = mean;
            iq_ok_cnt++;

            /* Avoid spending the single CPU core on pure noise. The threshold
             * is intentionally low; it can be tuned from [STAT] avg values. */
            if (mean >= HOTRC_C3_MIN_AVG) {
                unsigned nbits = hotrc_c3_extract_bits(CAPTURE_IQ, n, dc_i, dc_q,
                                                        bits, HOTRC_C3_MAX_BITS);
                hotrc_dsss_frame_t frame;
                if (hotrc_dsss_find_frame(bits, nbits, &frame,
                                          &crc_fail_count)) {
                    /* 1 bit = 1 us at the 1 Mbps air rate. Use the estimated
                     * on-air header position, not the later CPU decode time,
                     * for dt and TDMA tracking. */
                    int64_t frame_air_us = cap.start_us + (int64_t)frame.base_bit;
                    bool duplicate = have_last_frame &&
                        hotrc_c3_is_duplicate(&last_frame, &frame,
                                              last_seen_air_us, frame_air_us);

                    /* Keep duplicate history independent of TDMA resets. */
                    last_frame = frame;
                    last_seen_air_us = frame_air_us;
                    have_last_frame = true;

                    if (duplicate) {
                        dup_count++;
                    } else {
                        long dt_ms = 0;
                        if (last_valid_air_us > 0 && frame_air_us >= last_valid_air_us) {
                            dt_ms = (long)((frame_air_us - last_valid_air_us) / 1000LL);
                        }
                        if (last_valid_air_us == 0 || frame_air_us > last_valid_air_us) {
                            last_valid_air_us = frame_air_us;
                        }
                        if (last_pkt_us == 0 || frame_air_us >= last_pkt_us) {
                            last_pkt_us = frame_air_us;
                        }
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
        }

        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char line[192];
            int n = snprintf(line, sizeof(line),
                             "[STAT] %dM IQ=%lu pk=%d avg=%lu ok=%lu dup=%lu crc_fail=%lu cap_fail=%lu cap_us=%lu\r\n",
                             HOTRC_C3_FREQ_MHZ, (unsigned long)iq_ok_cnt, (int)iq_peak,
                             (unsigned long)iq_mean, (unsigned long)pkt_count,
                             (unsigned long)dup_count, (unsigned long)crc_fail_count,
                             (unsigned long)cap_fail_count, (unsigned long)cap_elapsed_max);
            if (n > 0) burst_serial_send(line, (size_t)n);
            iq_peak = 0;
            iq_mean = 0;
            cap_elapsed_max = 0;
        }

        /* Keep the IDLE task and USB serial responsive without going deaf for
         * a long time on the single-core C3. */
        if ((iq_ok_cnt & 31u) == 0u) vTaskDelay(1);
    }
}

#endif /* HOTRC_C3_H */
