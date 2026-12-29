#ifndef HOTRC_ESP32_H
#define HOTRC_ESP32_H

/* Bounded HotRC DS600 V3 diagnostic for the classic ESP32 snapshot backend.
 *
 * This header is included by targets/esp32/receiver.c after acquire_iq(),
 * samples, frequency_mhz, rx_ready, prepare_rx(), rx_filter and reply() have
 * been defined.  It deliberately does not implement a ring or a second core.
 * A full SyncWord + payload frame is 1092 us, while the longest snapshot is
 * about 1024 us at 16 MS/s.  The portable decoder therefore uses the 832-bit
 * payload (len/type/payload/CRC), for which SyncWord is optional.
 *
 * No PWM, BIND, FHSS or servo attachment is enabled here. */

#include <stdio.h>
#include <string.h>

#include "hotrc_dsss_iq10.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define HOTRC_ESP32_CAPTURE_N       16380u
#define HOTRC_ESP32_MAX_BITS        1600u
#define HOTRC_ESP32_MIN_AVG         80u
#define HOTRC_ESP32_FREQ_MHZ        2441u
#define HOTRC_ESP32_DEFAULT_MS      5000u
#define HOTRC_ESP32_MAX_MS          60000u

/* Only the decoded-bit buffer needs static storage.  IQ remains in the RF
 * aperture and is consumed directly by the packed IQ10 adapter. */
static uint8_t hotrc_esp32_bits[HOTRC_ESP32_MAX_BITS];

static inline int16_t hotrc_esp32_raw_i(uint32_t word)
{
    return hotrc_dsss_iq10_i(word);
}

static inline int16_t hotrc_esp32_raw_q(uint32_t word)
{
    return hotrc_dsss_iq10_q(word);
}

static void hotrc_esp32_measure(const uint32_t *iq, unsigned n,
                                int16_t *dc_i, int16_t *dc_q,
                                int16_t *peak, uint32_t *mean)
{
    int32_t sum_i = 0, sum_q = 0;
    unsigned count = 0;
    for (unsigned j = 0; j < n; j += 16) {
        sum_i += hotrc_esp32_raw_i(iq[j]);
        sum_q += hotrc_esp32_raw_q(iq[j]);
        count++;
    }
    *dc_i = (int16_t)(sum_i / (int32_t)count);
    *dc_q = (int16_t)(sum_q / (int32_t)count);

    uint32_t sum_abs = 0;
    int16_t maximum = 0;
    for (unsigned j = 0; j < n; j++) {
        int16_t si = (int16_t)(hotrc_esp32_raw_i(iq[j]) - *dc_i);
        int16_t sq = (int16_t)(hotrc_esp32_raw_q(iq[j]) - *dc_q);
        int32_t ai = si < 0 ? -si : si;
        int32_t aq = sq < 0 ? -sq : sq;
        if (ai > maximum) maximum = (int16_t)ai;
        if (aq > maximum) maximum = (int16_t)aq;
        sum_abs += (uint32_t)(ai + aq);
    }
    *peak = maximum;
    *mean = sum_abs / (n * 2u);
}

static void hotrc_esp32_run(unsigned duration_ms)
{
    const unsigned saved_frequency = frequency_mhz;
    frequency_mhz = HOTRC_ESP32_FREQ_MHZ;
    rx_ready = false;
    prepare_rx();

    uint32_t iq_ok = 0, packets = 0, crc_fail = 0, cap_fail = 0;
    int16_t peak = 0;
    uint32_t mean_max = 0, cap_us_max = 0;
    uint32_t last_print_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
    const int64_t deadline = esp_timer_get_time() + (int64_t)duration_ms * 1000LL;
    bool stopped = false;

    char banner[224];
    int banner_len = snprintf(
        banner, sizeof(banner),
        "[HOTRC-ESP32] snapshot RX ready. Freq=2441MHz rate=16MSps pairs=%u payload=832us; gaps expected; PWM/BIND/FHSS=off lpf=%d\r\n",
        HOTRC_ESP32_CAPTURE_N, rx_filter);
    if (banner_len > 0) burst_serial_send(banner, (size_t)banner_len < sizeof(banner) ? (size_t)banner_len : sizeof(banner) - 1);

    while (esp_timer_get_time() < deadline) {
        /* Any host byte/newline is a bounded diagnostic stop request. */
        if (burst_serial_stop_requested()) {
            stopped = true;
            break;
        }

        unsigned capture_us = 0;
        bool captured = acquire_iq(HOTRC_ESP32_CAPTURE_N, 0, 0, &capture_us);
        if (!captured) {
            cap_fail++;
        } else {
            iq_ok++;
            if (capture_us > cap_us_max) cap_us_max = capture_us;

            int16_t dc_i = 0, dc_q = 0, peak_now = 0;
            uint32_t mean = 0;
            hotrc_esp32_measure(samples, HOTRC_ESP32_CAPTURE_N, &dc_i, &dc_q, &peak_now, &mean);
            if (peak_now > peak) peak = peak_now;
            if (mean > mean_max) mean_max = mean;

            if (mean >= HOTRC_ESP32_MIN_AVG) {
                unsigned nbits = hotrc_dsss_extract_iq10_bits(
                    samples, HOTRC_ESP32_CAPTURE_N, dc_i, dc_q,
                    hotrc_esp32_bits, HOTRC_ESP32_MAX_BITS);
                hotrc_dsss_frame_t frame;
                if (hotrc_dsss_find_frame(hotrc_esp32_bits, nbits, &frame, &crc_fail)) {
                    packets++;
                    char sync[16] = "";
                    if (frame.has_sync) {
                        snprintf(sync, sizeof(sync), " sync=%08lX", (unsigned long)frame.sync_word);
                    }
                    char channels[224];
                    int length = snprintf(
                        channels, sizeof(channels),
                        "[CH] 2441M base=%u err=%u/%u%s CH1=%u CH2=%u CH3=%u CH4=%u CH5=%u CH6=%u\r\n",
                        (unsigned)frame.base_bit, (unsigned)frame.err_sum, (unsigned)frame.err_max, sync,
                        (unsigned)frame.pwm_us[0], (unsigned)frame.pwm_us[1], (unsigned)frame.pwm_us[2],
                        (unsigned)frame.pwm_us[3], (unsigned)frame.pwm_us[4], (unsigned)frame.pwm_us[5]);
                    if (length > 0) burst_serial_send(channels, (size_t)length < sizeof(channels) ? (size_t)length : sizeof(channels) - 1);
                }
            }
        }

        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000LL);
        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char status[192];
            int length = snprintf(
                status, sizeof(status),
                "[STAT] 2441M IQ=%lu pk=%lu avg=%lu ok=%lu crc_fail=%lu cap_fail=%lu cap_us=%lu lpf=%d\r\n",
                (unsigned long)iq_ok, (unsigned long)peak, (unsigned long)mean_max,
                (unsigned long)packets, (unsigned long)crc_fail, (unsigned long)cap_fail,
                (unsigned long)cap_us_max, rx_filter);
            if (length > 0) burst_serial_send(status, (size_t)length < sizeof(status) ? (size_t)length : sizeof(status) - 1);
            peak = 0;
            mean_max = cap_us_max = 0;
        }

        /* Let the idle task and UART driver run between bounded snapshots. */
        if (!captured || (iq_ok & 15u) == 0u) vTaskDelay(1);
    }

    char end[160];
    int end_len = snprintf(end, sizeof(end),
                           "HOTRCEND stopped=%u IQ=%lu ok=%lu crc_fail=%lu cap_fail=%lu\r\n",
                           stopped ? 1u : 0u, (unsigned long)iq_ok, (unsigned long)packets,
                           (unsigned long)crc_fail, (unsigned long)cap_fail);
    if (end_len > 0) burst_serial_send(end, (size_t)end_len < sizeof(end) ? (size_t)end_len : sizeof(end) - 1);

    /* Return the generic burst command interface to its previous LO. */
    frequency_mhz = saved_frequency;
    rx_ready = false;
    prepare_rx();
}

static bool hotrc_esp32_command(char *line)
{
    if (!strcmp(line, "HOTRC?")) {
        reply("HOTRC 2441 16000000 16380 832 snapshot PWM=off BIND=off FHSS=off\n");
        return true;
    }

    unsigned duration = HOTRC_ESP32_DEFAULT_MS;
    char extra;
    if (strcmp(line, "HOTRC")) {
        if (sscanf(line, "HOTRC %u %c", &duration, &extra) != 1 ||
            duration < 1 || duration > HOTRC_ESP32_MAX_MS) {
            if (!strncmp(line, "HOTRC", 5)) {
                reply("ERR hotrc_args\n");
                return true;
            }
            return false;
        }
    }
    hotrc_esp32_run(duration);
    return true;
}

#endif /* HOTRC_ESP32_H */
