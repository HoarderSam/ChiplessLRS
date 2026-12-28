#ifndef HOTRC_S3_H
#define HOTRC_S3_H

/* Dual-core HotRC DS600 V3 chipless GFSK receiver for ESP32-S3 / T-Display-S3.
 * Core 0: continuous IQ capture (2441 MHz, 16 MSps, 2 MHz RX filter).
 * Core 1: FM discriminator + Q8 edge-tracking PLL over the FULL 1024 us burst,
 *         then full-burst 32-word RM(1,5) / PN31 (x^5+x^3+1) codeword decoder.
 * BIND button: GPIO0 (BOOT). */

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"

#define HOTRC_S3_BURST_N   16384u
#define HOTRC_S3_MAX_BITS   1280u
#define HOTRC_S3_MAX_HITS     36u
#define HOTRC_S3_MAX_CW_ERR    3u

/* Exact 32-word codebook discovered from live 2441 MHz captures:
 * cw[m] = 0x10B8E11A ^ span[m], where span[1..31] are all 31 cyclic shifts
 * of the degree-5 m-sequence (x^5 + x^3 + 1, poly 0x29) with b30 = 0.
 * Pairwise Hamming distance between ANY two distinct codewords is 16/32. */
static const uint32_t HOTRC_S3_CW[32] = {
    0x10B8E11Au, 0x5203FE2Eu, 0xD775C046u, 0x95CEDF72u,
    0x79B20D66u, 0x3B091252u, 0xBE7F2C3Au, 0xFCC4330Eu,
    0x47DB078Au, 0x056018BEu, 0x801626D6u, 0xC2AD39E2u,
    0x2ED1EBF6u, 0x6C6AF4C2u, 0xE91CCAAAu, 0xABA7D59Eu,
    0x66868813u, 0x243D9727u, 0xA14BA94Fu, 0xE3F0B67Bu,
    0x0F8C646Fu, 0x4D377B5Bu, 0xC8414533u, 0x8AFA5A07u,
    0x31E56E83u, 0x735E71B7u, 0xF6284FDFu, 0xB49350EBu,
    0x58EF82FFu, 0x1A549DCBu, 0x9F22A3A3u, 0xDD99BC97u,
};

typedef struct {
    uint16_t pos;
    uint8_t  sym;
    uint8_t  err;
} hotrc_s3_cw_hit_t;

static int8_t  s3_pp_buf[2][HOTRC_S3_BURST_N * 2];
static uint8_t s3_bits[HOTRC_S3_MAX_BITS];
static hotrc_s3_cw_hit_t s3_hits[HOTRC_S3_MAX_HITS];
static volatile int      s3_ready_idx = -1;
static volatile uint32_t s3_ready_ms  = 0;
static volatile uint32_t s3_iq_ok     = 0;
static volatile uint32_t s3_iq_drop   = 0;
static volatile int16_t  s3_iq_peak   = 0;
static volatile uint32_t s3_iq_mean   = 0;
static volatile int      s3_freq_mhz  = 2441;
static volatile int64_t  s3_last_pkt_us = 0;

static unsigned hotrc_s3_extract_bits(const int8_t *iq, size_t n, uint8_t *out, unsigned max_bits) {
    /* 16 MSps / 1 Mbps = 16.0 samples per symbol (Q8 = 4096, half = 2048). */
    const int32_t sps_q8      = 4096;
    const int32_t half_sps_q8 = 2048;
    int16_t i_hist = 0, q_hist = 0;
    int16_t prev_i = 0, prev_q = 0;
    int32_t dc_est = 0;
    int32_t phase_q8 = 0;
    uint8_t prev_sign = 0;
    unsigned nb = 0;

    for (size_t k = 0; k < n && nb < max_bits; k++) {
        int16_t raw_i = (int16_t)iq[2 * k];
        int16_t raw_q = (int16_t)iq[2 * k + 1];

        int16_t cur_i = (int16_t)((raw_i + i_hist) >> 1);
        int16_t cur_q = (int16_t)((raw_q + q_hist) >> 1);
        i_hist = raw_i;
        q_hist = raw_q;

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
        while (phase_q8 >= sps_q8) {
            phase_q8 -= sps_q8;
        }
    }
    return nb;
}

static uint32_t hotrc_s3_get_u32(const uint8_t *bits, unsigned pos) {
    uint32_t w = 0;
    for (unsigned k = 0; k < 32u; k++) {
        w = (w << 1) | (uint32_t)(bits[pos + k] & 1u);
    }
    return w;
}

static uint8_t hotrc_s3_get_u8(const uint8_t *bits, unsigned pos) {
    uint8_t b = 0;
    for (unsigned k = 0; k < 8u; k++) {
        b = (uint8_t)((b << 1) | (bits[pos + k] & 1u));
    }
    return b;
}

static unsigned hotrc_s3_scan_cw(const uint8_t *bits, unsigned nbits,
                                 hotrc_s3_cw_hit_t *hits, unsigned max_hits) {
    unsigned nh = 0;
    if (nbits < 32u || max_hits == 0u) return 0;

    for (unsigned pos = 0; pos + 32u <= nbits && nh < max_hits; ) {
        uint32_t w = hotrc_s3_get_u32(bits, pos);
        uint8_t best_e = 255u;
        uint8_t best_m = 0u;
        for (uint8_t m = 0; m < 32u; m++) {
            uint8_t e = (uint8_t)__builtin_popcount(w ^ HOTRC_S3_CW[m]);
            if (e < best_e) {
                best_e = e;
                best_m = m;
                if (e == 0u) break;
            }
        }
        if (best_e <= HOTRC_S3_MAX_CW_ERR) {
            /* Refine over pos..pos+5 to lock onto the exact bit boundary. */
            unsigned best_pos = pos;
            for (unsigned p2 = pos + 1u; p2 <= pos + 5u && p2 + 32u <= nbits; p2++) {
                uint32_t w2 = hotrc_s3_get_u32(bits, p2);
                for (uint8_t m2 = 0; m2 < 32u; m2++) {
                    uint8_t e2 = (uint8_t)__builtin_popcount(w2 ^ HOTRC_S3_CW[m2]);
                    if (e2 < best_e) {
                        best_e = e2;
                        best_m = m2;
                        best_pos = p2;
                    }
                }
            }
            hits[nh].pos = (uint16_t)best_pos;
            hits[nh].sym = best_m;
            hits[nh].err = best_e;
            nh++;
            pos = best_pos + 26u;
        } else {
            pos++;
        }
    }
    return nh;
}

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

    uint32_t last_print_ms = 0;
    uint32_t pkt_count = 0;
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
            s3_ready_idx = -1;
            unsigned nbits = hotrc_s3_extract_bits(s3_pp_buf[idx], HOTRC_S3_BURST_N,
                                                   s3_bits, HOTRC_S3_MAX_BITS);
            unsigned nh = hotrc_s3_scan_cw(s3_bits, nbits, s3_hits, HOTRC_S3_MAX_HITS);

            if (nh >= 2u || (nh == 1u && s3_hits[0].err == 0u)) {
                int64_t now_us = esp_timer_get_time();
                long dt_ms = (s3_last_pkt_us > 0) ? (long)((now_us - s3_last_pkt_us) / 1000LL) : 0L;
                s3_last_pkt_us = now_us;
                pkt_count++;

                static char pktline[384];
                int pn = snprintf(pktline, sizeof(pktline),
                                  "[PKT] %dM dt=%ldms avg=%lu n=%u bits=%u:",
                                  (int)s3_freq_mhz, dt_ms, (unsigned long)s3_iq_mean, nh, nbits);
                for (unsigned i = 0; i < nh && pn < (int)sizeof(pktline) - 16; i++) {
                    if (s3_hits[i].err == 0u) {
                        pn += snprintf(pktline + pn, sizeof(pktline) - (size_t)pn,
                                       " @%u:%02u", (unsigned)s3_hits[i].pos, (unsigned)s3_hits[i].sym);
                    } else {
                        pn += snprintf(pktline + pn, sizeof(pktline) - (size_t)pn,
                                       " @%u:%02u(%u)", (unsigned)s3_hits[i].pos,
                                       (unsigned)s3_hits[i].sym, (unsigned)s3_hits[i].err);
                    }
                }
                if (pn < (int)sizeof(pktline) - 3) {
                    pktline[pn++] = '\r';
                    pktline[pn++] = '\n';
                }
                burst_serial_send(pktline, (size_t)pn);

                if (nh >= 2u) {
                    static char hexline[288];
                    unsigned first_pos = s3_hits[0].pos;
                    unsigned last_end  = s3_hits[nh - 1u].pos + 32u;
                    unsigned avail     = (nbits > first_pos) ? ((nbits - first_pos) / 8u) : 0u;
                    unsigned span_b    = (last_end > first_pos) ? ((last_end - first_pos + 7u) / 8u) : 0u;
                    unsigned show_b    = span_b + 8u;
                    if (show_b > avail) show_b = avail;
                    if (show_b > 64u)   show_b = 64u;

                    int hn = snprintf(hexline, sizeof(hexline), "[HEX]");
                    if (first_pos >= 32u) {
                        hn += snprintf(hexline + hn, sizeof(hexline) - (size_t)hn,
                                       " pre=%02X%02X%02X%02X",
                                       hotrc_s3_get_u8(s3_bits, first_pos - 32u),
                                       hotrc_s3_get_u8(s3_bits, first_pos - 24u),
                                       hotrc_s3_get_u8(s3_bits, first_pos - 16u),
                                       hotrc_s3_get_u8(s3_bits, first_pos - 8u));
                    }
                    hn += snprintf(hexline + hn, sizeof(hexline) - (size_t)hn, " len=%u:", show_b);
                    for (unsigned bi = 0; bi < show_b && hn < (int)sizeof(hexline) - 6; bi++) {
                        hn += snprintf(hexline + hn, sizeof(hexline) - (size_t)hn,
                                       " %02X", hotrc_s3_get_u8(s3_bits, first_pos + bi * 8u));
                    }
                    if (hn < (int)sizeof(hexline) - 3) {
                        hexline[hn++] = '\r';
                        hexline[hn++] = '\n';
                    }
                    burst_serial_send(hexline, (size_t)hn);
                }
            }
            hotrc_rx_poll(&rx, now_ms);
        } else {
            vTaskDelay(1);
        }

        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char line[128];
            int n = snprintf(line, sizeof(line),
                             "[STAT] %dM fofs=%d IQ=%lu drop=%lu pk=%d avg=%lu pkts=%lu\r\n",
                             (int)s3_freq_mhz, s3_fofs,
                             (unsigned long)s3_iq_ok,
                             (unsigned long)s3_iq_drop,
                             (int)s3_iq_peak,
                             (unsigned long)s3_iq_mean,
                             (unsigned long)pkt_count);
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
