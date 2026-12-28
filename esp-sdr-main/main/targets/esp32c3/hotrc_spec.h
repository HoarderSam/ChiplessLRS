#ifndef HOTRC_SPEC_H
#define HOTRC_SPEC_H

/* Standalone vertical ASCII waterfall spectrogram for ESP32-C3 (2420..2460 MHz).
 * Does not touch hotrc_rx/ or arduino/hotrc_rx/. */

static void hotrc_spec_run(void) {
    static const char ramp[] = " .:-=+*#%@";
    const int n_ch = 41; /* 2420..2460 MHz, 1 MHz step */
    const int f_start = 2420;
    const unsigned burst_n = 256; /* 16 us @ 16 MSps (div 6) */

    rx_bandwidth_dcap(2000000); /* 2 MHz RX filter */

    const char *hdr =
        "\r\n[SPEC] 2420..2460 MHz vertical waterfall (1 MHz/col, 2 MHz BW)\r\n"
        "2420      2430      2440      2450      2460\r\n"
        "|----+----|----+----|----+----|----+----|\r\n";
    burst_serial_send(hdr, strlen(hdr));

    uint32_t row_cnt = 0;
    while (1) {
        char line[64];
        for (int i = 0; i < n_ch; i++) {
            tune_rx(f_start + i);
            unsigned elapsed_us = 0;
            uint32_t pwr = 0;
            if (acquire_iq(burst_n, 6, &elapsed_us)) {
                int32_t sum_i = 0, sum_q = 0;
                for (unsigned j = 0; j < burst_n; j++) {
                    uint32_t w = IQ_BUFFER[j];
                    sum_i += (int16_t)((w & 0x3FFu) << 6) >> 6;
                    sum_q += (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
                }
                int16_t dc_i = (int16_t)(sum_i / (int32_t)burst_n);
                int16_t dc_q = (int16_t)(sum_q / (int32_t)burst_n);
                uint32_t sum_abs = 0;
                for (unsigned j = 0; j < burst_n; j++) {
                    uint32_t w = IQ_BUFFER[j];
                    int16_t si = (int16_t)(((int16_t)((w & 0x3FFu) << 6) >> 6) - dc_i);
                    int16_t sq = (int16_t)(((int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6) - dc_q);
                    if (si < 0) si = -si;
                    if (sq < 0) sq = -sq;
                    sum_abs += (uint32_t)(si + sq);
                }
                pwr = sum_abs / (burst_n * 2);
            }
            /* Map avg magnitude (~60..240) to ASCII ramp [0..9] for crisp contrast */
            int level = (pwr > 60u) ? (int)((pwr - 60u) / 20u) : 0;
            if (level < 0) level = 0;
            if (level > 9) level = 9;
            line[i] = ramp[level];
        }
        line[n_ch] = '\r';
        line[n_ch + 1] = '\n';
        burst_serial_send(line, (size_t)(n_ch + 2));

        row_cnt++;
        if ((row_cnt % 25u) == 0u) {
            const char *ruler =
                "2420      2430      2440      2450      2460\r\n"
                "|----+----|----+----|----+----|----+----|\r\n";
            burst_serial_send(ruler, strlen(ruler));
        }
        vTaskDelay(1);
    }
}

#endif /* HOTRC_SPEC_H */
