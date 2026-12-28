#ifndef HOTRC_S3_H
#define HOTRC_S3_H

/* Dual-core HotRC DS600 V3 (F-06AT-V01) chipless GFSK receiver for ESP32-S3 / T-Display-S3.
 * Core 0: continuous IQ capture (2441 MHz, 16 MSps, 2 MHz RX filter).
 * Core 1: FM discriminator + Q8 edge-tracking PLL over the FULL 1024 us burst,
 *         then LT8910 125 kbps 4->32 DSSS decoder + CRC-16/CCITT-ref verification
 *         + 6 x 11-bit RC channel unpacking (pwm_us = raw + 400).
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

/* Exact 16-symbol LT8910 125 kbps 4->32 DSSS codebook (nibbles 0x0..0xF).
 * Derived from the rank-5 RM(1,5)/PN31 (x^5+x^3+1, poly 0x29) codebook and
 * verified 100% across all 9 baseline states + CH1/CH2 sweeps via CRC-16.
 * Every pair of distinct codewords has exact Hamming distance 16/32. */
static const uint32_t HOTRC_S3_NIB_CW[16] = {
    0x5203FE2Eu, /* 0x0 (m= 1) */
    0xBE7F2C3Au, /* 0x1 (m= 6) */
    0x0F8C646Fu, /* 0x2 (m=20) */
    0xC8414533u, /* 0x3 (m=22) */
    0xD775C046u, /* 0x4 (m= 2) */
    0xABA7D59Eu, /* 0x5 (m=15) */
    0x58EF82FFu, /* 0x6 (m=28) */
    0x95CEDF72u, /* 0x7 (m= 3) */
    0x79B20D66u, /* 0x8 (m= 4) */
    0x10B8E11Au, /* 0x9 (m= 0) */
    0xB49350EBu, /* 0xA (m=27) */
    0x243D9727u, /* 0xB (m=17) */
    0x66868813u, /* 0xC (m=16) */
    0x6C6AF4C2u, /* 0xD (m=13) */
    0x47DB078Au, /* 0xE (m= 8) */
    0xE91CCAAAu, /* 0xF (m=14) */
};

typedef struct {
    uint16_t raw[HOTRC_CHANNEL_COUNT];
    uint16_t pwm_us[HOTRC_CHANNEL_COUNT];
    uint32_t sync_word;
    uint16_t crc_rx;
    uint16_t base_bit;
    uint8_t  err_sum;
    uint8_t  err_max;
    uint8_t  pad;
    bool     has_sync;
} hotrc_s3_frame_t;

static int8_t  s3_pp_buf[2][HOTRC_S3_BURST_N * 2];
static uint8_t s3_bits[HOTRC_S3_MAX_BITS];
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

static uint16_t hotrc_s3_crc16(const uint8_t *data, size_t len) {
    /* LT8910 hardware CRC-16/CCITT: poly=0x1021, refin=true, refout=true (0x8408), init=0x0000. */
    uint16_t crc = 0x0000u;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i];
        for (unsigned k = 0; k < 8u; k++) {
            if (crc & 1u) crc = (uint16_t)((crc >> 1) ^ 0x8408u);
            else crc >>= 1;
        }
    }
    return crc;
}

static uint8_t hotrc_s3_best_nib(const uint8_t *bits, unsigned pos, uint8_t *out_err) {
    uint32_t w = hotrc_s3_get_u32(bits, pos);
    uint8_t best_e = 255u;
    uint8_t best_n = 0u;
    for (uint8_t n = 0; n < 16u; n++) {
        uint8_t e = (uint8_t)__builtin_popcount(w ^ HOTRC_S3_NIB_CW[n]);
        if (e < best_e) {
            best_e = e;
            best_n = n;
            if (e == 0u) break;
        }
    }
    *out_err = best_e;
    return best_n;
}

static bool hotrc_s3_decode_nib_track(const uint8_t *bits, unsigned nbits,
                                      unsigned cur, uint8_t max_err,
                                      uint8_t *out_nib, uint8_t *out_err, unsigned *out_next) {
    uint8_t best_e = 255u;
    uint8_t best_n = 0u;
    unsigned best_p = cur;
    static const int8_t offs[3] = {0, -1, 1};
    for (unsigned oi = 0; oi < 3u; oi++) {
        int cand = (int)cur + offs[oi];
        if (cand < 0 || (unsigned)cand + 32u > nbits) continue;
        uint8_t e = 0u;
        uint8_t n = hotrc_s3_best_nib(bits, (unsigned)cand, &e);
        if (e < best_e) {
            best_e = e;
            best_n = n;
            best_p = (unsigned)cand;
            if (e == 0u) break;
        }
    }
    if (best_e > max_err) return false;
    *out_nib = best_n;
    *out_err = best_e;
    *out_next = best_p + 32u;
    return true;
}

static bool hotrc_s3_try_decode_at(const uint8_t *bits, unsigned nbits,
                                   unsigned base, hotrc_s3_frame_t *out,
                                   bool *out_hdr_hit) {
    uint8_t nibs[HOTRC_S3_PKT_NIBS];
    uint8_t err_sum = 0u;
    uint8_t err_max = 0u;
    unsigned cur = base;

    for (unsigned k = 0; k < HOTRC_S3_PKT_NIBS; k++) {
        uint8_t e = 0u;
        uint8_t n = 0u;
        uint8_t lim = (k < 4u) ? HOTRC_S3_HDR_MAX_ERR : HOTRC_S3_SYM_MAX_ERR;
        unsigned next = cur;
        if (!hotrc_s3_decode_nib_track(bits, nbits, cur, lim, &n, &e, &next)) {
            return false;
        }
        /* Reject non-0x0A80 headers immediately before decoding payload. */
        if (k == 0u && n != 0xAu) return false;
        if (k == 1u && n != 0x0u) return false;
        if (k == 2u && n != 0x0u) return false;
        if (k == 3u && n != 0x8u) return false;
        if (k == 3u && out_hdr_hit) *out_hdr_hit = true;
        nibs[k] = n;
        err_sum = (uint8_t)(err_sum + e);
        if (e > err_max) err_max = e;
        cur = next;
    }

    uint8_t pkt[HOTRC_S3_PKT_BYTES];
    for (unsigned bi = 0; bi < HOTRC_S3_PKT_BYTES; bi++) {
        pkt[bi] = (uint8_t)(nibs[2u * bi] | (uint8_t)(nibs[2u * bi + 1u] << 4));
    }
    uint16_t crc_rx = (uint16_t)pkt[11] | (uint16_t)((uint16_t)pkt[12] << 8);
    uint16_t crc_calc = hotrc_s3_crc16(pkt, 11u);
    if (crc_calc != crc_rx) return false;

    uint64_t lo = 0u;
    for (unsigned bi = 0; bi < 8u; bi++) {
        lo |= (uint64_t)pkt[2u + bi] << (8u * bi);
    }
    uint8_t hi = pkt[10];
    uint8_t pad = (uint8_t)(hi >> 2);
    if (pad != 0u) return false;

    out->raw[0] = (uint16_t)(lo & 0x7FFu);
    out->raw[1] = (uint16_t)((lo >> 11) & 0x7FFu);
    out->raw[2] = (uint16_t)((lo >> 22) & 0x7FFu);
    out->raw[3] = (uint16_t)((lo >> 33) & 0x7FFu);
    out->raw[4] = (uint16_t)((lo >> 44) & 0x7FFu);
    out->raw[5] = (uint16_t)(((lo >> 55) & 0x1FFu) | (((uint16_t)(hi & 0x03u)) << 9));
    for (unsigned ch = 0; ch < HOTRC_CHANNEL_COUNT; ch++) {
        uint16_t us = (uint16_t)(out->raw[ch] + HOTRC_S3_PWM_OFFSET_US);
        if (us < HOTRC_PWM_MIN_US) us = HOTRC_PWM_MIN_US;
        if (us > HOTRC_PWM_MAX_US) us = HOTRC_PWM_MAX_US;
        out->pwm_us[ch] = us;
    }
    out->crc_rx   = crc_rx;
    out->base_bit = (uint16_t)base;
    out->err_sum  = err_sum;
    out->err_max  = err_max;
    out->pad      = pad;
    out->has_sync = false;
    out->sync_word = 0u;

    /* Opportunistically decode the 4-byte LT8910 SyncWord (s0..s7) if captured. */
    if (base >= HOTRC_S3_SYNC_OFFSET) {
        unsigned scur = base - HOTRC_S3_SYNC_OFFSET;
        uint8_t snibs[8];
        bool ok = true;
        for (unsigned k = 0; k < 8u; k++) {
            uint8_t e = 0u, n = 0u;
            unsigned next = scur;
            if (!hotrc_s3_decode_nib_track(bits, nbits, scur, HOTRC_S3_SYM_MAX_ERR, &n, &e, &next)) {
                ok = false;
                break;
            }
            snibs[k] = n;
            scur = next;
        }
        if (ok) {
            uint32_t sw = 0u;
            for (unsigned bi = 0; bi < 4u; bi++) {
                uint8_t sb = (uint8_t)(snibs[2u * bi] | (uint8_t)(snibs[2u * bi + 1u] << 4));
                sw = (sw << 8) | (uint32_t)sb;
            }
            out->sync_word = sw;
            out->has_sync = true;
        }
    }
    return true;
}

static bool hotrc_s3_find_frame(const uint8_t *bits, unsigned nbits,
                                hotrc_s3_frame_t *out, uint32_t *out_crc_fail) {
    if (nbits < HOTRC_S3_PKT_BITS) return false;

    for (unsigned pos = 0; pos + HOTRC_S3_PKT_BITS <= nbits; ) {
        uint32_t w = hotrc_s3_get_u32(bits, pos);
        uint8_t e = (uint8_t)__builtin_popcount(w ^ HOTRC_S3_NIB_CW[0xAu]);
        if (e <= HOTRC_S3_HDR_MAX_ERR) {
            /* Lock onto the minimum-error alignment of s8 (0xA) within pos..pos+5. */
            unsigned best_pos = pos;
            uint8_t best_e = e;
            for (unsigned p2 = pos + 1u; p2 <= pos + 5u && p2 + HOTRC_S3_PKT_BITS <= nbits; p2++) {
                uint8_t e2 = (uint8_t)__builtin_popcount(hotrc_s3_get_u32(bits, p2) ^ HOTRC_S3_NIB_CW[0xAu]);
                if (e2 < best_e) {
                    best_e = e2;
                    best_pos = p2;
                }
            }
            bool hdr_hit = false;
            if (hotrc_s3_try_decode_at(bits, nbits, best_pos, out, &hdr_hit)) {
                return true;
            }
            if (hdr_hit && out_crc_fail) (*out_crc_fail)++;
            pos = best_pos + 24u;
        } else {
            pos++;
        }
    }
    return false;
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
    uint32_t crc_fail_count = 0;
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
            hotrc_s3_frame_t frame;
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
                                  (int)s3_freq_mhz, dt_ms,
                                  (unsigned)frame.err_sum, (unsigned)frame.err_max,
                                  sync_str,
                                  (unsigned)frame.pwm_us[0], (unsigned)frame.pwm_us[1],
                                  (unsigned)frame.pwm_us[2], (unsigned)frame.pwm_us[3],
                                  (unsigned)frame.pwm_us[4], (unsigned)frame.pwm_us[5]);
                if (cn > 0) burst_serial_send(chline, (size_t)cn);
            }
            hotrc_rx_poll(&rx, now_ms);
        } else {
            vTaskDelay(1);
        }

        if (now_ms - last_print_ms >= 500) {
            last_print_ms = now_ms;
            char line[144];
            int n = snprintf(line, sizeof(line),
                             "[STAT] %dM fofs=%d IQ=%lu drop=%lu pk=%d avg=%lu ok=%lu crc_fail=%lu\r\n",
                             (int)s3_freq_mhz, s3_fofs,
                             (unsigned long)s3_iq_ok,
                             (unsigned long)s3_iq_drop,
                             (int)s3_iq_peak,
                             (unsigned long)s3_iq_mean,
                             (unsigned long)pkt_count,
                             (unsigned long)crc_fail_count);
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
