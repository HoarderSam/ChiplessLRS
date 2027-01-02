#ifndef HOTRC_S3_H
#define HOTRC_S3_H

/* HotRC DS600 V3 (F-06AT-V01) chipless GFSK receiver for ESP32-S3 / T-Display-S3.
 * Direct DSSS path: 16 MSps IQ10 capture -> FM discriminator + Q8 edge-tracking
 * PLL -> LT8910 125 kbps 4->32 DSSS decoder + CRC-16/CCITT-ref verification +
 * 6 x 11-bit RC channel unpacking (pwm_us = raw + 400).
 *
 * Two receive modes:
 *  - Phase-locked FHSS (default): search 2441 MHz until one CRC-valid payload
 *    decodes. The decoder's base_bit gives the payload time in the capture
 *    window; from that anchor the next slot is predicted with the candidate H
 *    table (4.9795 ms slot) and the LO is tuned and the capture window placed
 *    150 us before the predicted payload. Every decode re-anchors phase and
 *    refines the slot period. Direction is flipped after repeated misses and
 *    the lock is dropped after two flips (back to search).
 *  - HOTRC_S3_FIXED_FREQ=1: diagnostic park on 2441 MHz with the dual-buffer
 *    capture loop, used to isolate decoder/RF from FHSS timing.
 *
 * BIND button: GPIO0 (BOOT). */

#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"
#include "hotrc_slot_track.h"

#define HOTRC_S3_BURST_N        16384u
#define HOTRC_S3_MAX_BITS        1280u
#define HOTRC_S3_HDR_MAX_ERR        4u
#define HOTRC_S3_SYM_MAX_ERR        5u
#define HOTRC_S3_PKT_BYTES         13u   /* len(1) + type(1) + payload(9) + crc16(2) */
#define HOTRC_S3_PKT_NIBS          26u   /* 26 x 32 = 832 bits (832 us) */
#define HOTRC_S3_PKT_BITS       (HOTRC_S3_PKT_NIBS * 32u)
#define HOTRC_S3_SYNC_OFFSET      260u   /* 8 x 32 sync + 4-bit raw 0x5 trailer */
#define HOTRC_S3_PWM_OFFSET_US    400u
#define HOTRC_S3_MIN_AVG           80u   /* skip decode on pure noise */
/* Diagnostic: park on 2441 MHz without hopping. 0 = phase-locked FHSS. */
#define HOTRC_S3_FIXED_FREQ         0
/* Phase-locked FHSS mode (default when FIXED_FREQ is 0). */
#define HOTRC_S3_PLL_MODE           1
/* LO offset in kHz. Fixed tests decoded with 0; narrow_H carrier offset is
 * attributed to the transmitter/formula, not to the ESP32 LO. */
#define HOTRC_S3_FOFS_KHZ           0
/* Capture trigger lead before the predicted payload start. A 16384-pair
 * capture covers 1024 us; the 832-bit payload decodes when the window starts
 * 10..190 us before it, so 100 us centres the +/-90 us tolerance. */
#define HOTRC_S3_PAYLOAD_LEAD_US  100
/* Latest start offset relative to the predicted payload that can still decode. */
#define HOTRC_S3_LATEST_START_US   10
#define HOTRC_S3_SEARCH_FREQ_MHZ 2441

#include "hotrc_dsss.h"
#if HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ
#include "hotrc_dsss_iq10.h"
#endif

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

#if HOTRC_S3_FIXED_FREQ || !HOTRC_S3_PLL_MODE
static int8_t  s3_pp_buf[2][HOTRC_S3_BURST_N * 2];
#endif
static uint8_t s3_bits[HOTRC_S3_MAX_BITS];
#if HOTRC_S3_FIXED_FREQ || !HOTRC_S3_PLL_MODE
/* Fixed-diagnostic dual-task hand-off buffers. */
static volatile int      s3_ready_idx = -1;
static volatile int      s3_ready_freq_mhz = 2441;
static volatile uint32_t s3_ready_ms  = 0;
static volatile uint32_t s3_ready_mean[2] = {0, 0};
#endif
static volatile uint32_t s3_iq_ok     = 0;
static volatile uint32_t s3_iq_drop   = 0;
static volatile uint32_t s3_cap_fail  = 0;
static volatile uint32_t s3_cap_us_max = 0;
static volatile uint32_t s3_retune_count = 0;
static volatile uint32_t s3_retune_us_max = 0;
static volatile uint32_t s3_decode_attempt = 0;
static volatile uint32_t s3_hdr_hit = 0;
static volatile uint32_t s3_best_hdr_err = 255;
static volatile uint32_t s3_dec_us_max = 0;
static volatile int16_t  s3_iq_peak   = 0;
static volatile uint32_t s3_iq_mean   = 0;
static volatile int      s3_freq_mhz  = 2441;
static volatile int64_t  s3_last_pkt_us = 0;
/* Phase-lock diagnostics. */
static volatile int      s3_pll_locked = 0;
static volatile int      s3_pll_dir = 1;
static volatile int64_t  s3_pll_T_q4 = HOTRC_SLOT_T_INIT_Q4;
static volatile int32_t  s3_pll_err_q4 = 0;
static volatile uint32_t s3_pll_miss = 0;
static volatile uint32_t s3_pll_flip = 0;
static volatile int      s3_pll_ch = -1;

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

#if HOTRC_S3_FIXED_FREQ || !HOTRC_S3_PLL_MODE
/* DC-remove and scale one IQ10 snapshot to int8 I/Q, returning mean |I|+|Q|. */
static uint32_t hotrc_s3_pp(const uint32_t *iq, int8_t *dst) {
    int32_t sum_i = 0, sum_q = 0;
    for (unsigned j = 0; j < HOTRC_S3_BURST_N; j += 8) {
        uint32_t w = iq[j];
        sum_i += (int16_t)((w & 0x3FFu) << 6) >> 6;
        sum_q += (int16_t)(((w >> 10) & 0x3FFu) << 6) >> 6;
    }
    int16_t dc_i = (int16_t)(sum_i / (int32_t)(HOTRC_S3_BURST_N / 8));
    int16_t dc_q = (int16_t)(sum_q / (int32_t)(HOTRC_S3_BURST_N / 8));

    uint32_t sum_abs = 0;
    int16_t pk = s3_iq_peak;
    for (unsigned j = 0; j < HOTRC_S3_BURST_N; j++) {
        uint32_t w = iq[j];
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
    return sum_abs / (HOTRC_S3_BURST_N * 2u);
}
#endif /* HOTRC_S3_FIXED_FREQ || !HOTRC_S3_PLL_MODE */

/* Minimum 0xA header nibble error over the capture (noise vs signal check). */
static uint32_t hotrc_s3_best_hdr(const uint8_t *bits, unsigned nbits) {
    if (nbits < HOTRC_S3_PKT_BITS) return 255;
    uint32_t best = 32;
    for (unsigned p = 0; p + HOTRC_S3_PKT_BITS <= nbits; p++) {
        uint32_t w = hotrc_s3_get_u32(bits, p);
        uint32_t e = (uint32_t)__builtin_popcount(w ^ hotrc_dsss_nib_cw[0xAu]);
        if (e < best) best = e;
        if (best == 0) break;
    }
    return best;
}

#if HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ
/* Single-pass IQ10 -> DSSS bit extraction for the phase-locked path.
 * Same per-sample math as hotrc_dsss_extract_iq10_bits() (shared
 * hotrc_dsss_extract_sample), plus the mean-|I|+|Q| noise gate, so a slot
 * budget pays for one 16384-sample pass rather than conversion plus decode. */
static unsigned hotrc_s3_iq10_bits(const uint32_t *iq, uint8_t *out, unsigned max_bits,
                                   uint32_t *mean_out) {
    int32_t sum_i = 0, sum_q = 0;
    for (unsigned j = 0; j < HOTRC_S3_BURST_N; j += 8) {
        int16_t ri = hotrc_dsss_iq10_i(iq[j]);
        int16_t rq = hotrc_dsss_iq10_q(iq[j]);
        sum_i += ri;
        sum_q += rq;
    }
    int16_t dc_i = (int16_t)(sum_i / (int32_t)(HOTRC_S3_BURST_N / 8));
    int16_t dc_q = (int16_t)(sum_q / (int32_t)(HOTRC_S3_BURST_N / 8));

    hotrc_dsss_extract_state_t state;
    hotrc_dsss_extract_reset(&state);
    uint32_t sum_abs = 0;
    int16_t pk = s3_iq_peak;
    unsigned nb = 0;
    /* 16 samples per emitted bit for 16384 samples yields at most 1024 bits,
     * below max_bits (1280): the loop always visits every sample, so the
     * noise metric covers the whole capture. */
    for (unsigned j = 0; j < HOTRC_S3_BURST_N; j++) {
        uint32_t w = iq[j];
        int16_t si = (int16_t)(hotrc_dsss_iq10_i(w) - dc_i);
        int16_t sq = (int16_t)(hotrc_dsss_iq10_q(w) - dc_q);
        int16_t ai = (si < 0) ? -si : si;
        int16_t aq = (sq < 0) ? -sq : sq;
        if (ai > pk) pk = ai;
        if (aq > pk) pk = aq;
        sum_abs += (uint32_t)(ai + aq);
        int16_t oi = si >> 2;
        int16_t oq = sq >> 2;
        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;
        uint8_t bit;
        if (hotrc_dsss_extract_sample(&state, (int8_t)oi, (int8_t)oq, &bit)) {
            if (nb < max_bits) out[nb] = bit;
            nb++;
        }
    }
    s3_iq_peak = pk;
    if (mean_out) *mean_out = sum_abs / (HOTRC_S3_BURST_N * 2u);
    return nb < max_bits ? nb : max_bits;
}
#endif /* HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ */

static void hotrc_s3_print_ch(int freq_mhz, const hotrc_s3_frame_t *frame,
                              long dt_ms, uint32_t pkt_count) {
    char sync_str[16] = "";
    if (frame->has_sync) {
        snprintf(sync_str, sizeof(sync_str), " sync=%08lX", (unsigned long)frame->sync_word);
    }
    char chline[192];
    int cn = snprintf(chline, sizeof(chline),
                      "[CH] %dM dt=%ldms err=%u/%u%s CH1=%u CH2=%u CH3=%u CH4=%u CH5=%u CH6=%u\r\n",
                      freq_mhz, dt_ms,
                      (unsigned)frame->err_sum, (unsigned)frame->err_max,
                      sync_str,
                      (unsigned)frame->pwm_us[0], (unsigned)frame->pwm_us[1],
                      (unsigned)frame->pwm_us[2], (unsigned)frame->pwm_us[3],
                      (unsigned)frame->pwm_us[4], (unsigned)frame->pwm_us[5]);
    (void)pkt_count;
    if (cn > 0) burst_serial_send(chline, (size_t)cn);
}

#if HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ

static uint8_t hotrc_s3_hop_index(uint8_t rf_channel) {
    for (unsigned i = 0; i < hotrc_ds600_v3_protocol.hop_count; i++) {
        if (hotrc_ds600_v3_protocol.hop_channels[i] == rf_channel) return (uint8_t)i;
    }
    return 0;
}

/* One fast scheduled capture and decode at the predicted slot. Returns true
 * when a CRC-valid frame was decoded. No sentinel fill/scan here: it would
 * delay the trigger after the wait target was computed. The capture's done
 * bit is the completion check. */
static bool hotrc_s3_pll_capture(hotrc_s3_frame_t *frame, uint32_t *mean_out) {
    int64_t trig_us = 0;
    int64_t cap_start = esp_timer_get_time();
    bool ok = hotrc_burst_capture(HOTRC_S3_BURST_N, &trig_us);
    uint32_t cap_us = (uint32_t)(esp_timer_get_time() - cap_start);
    if (cap_us > s3_cap_us_max) s3_cap_us_max = cap_us;
    if (!ok) {
        s3_cap_fail++;
        return false;
    }
    int64_t dec_start = esp_timer_get_time();
    uint32_t mean = 0;
    unsigned nbits = hotrc_s3_iq10_bits(IQ_BUFFER, s3_bits, HOTRC_S3_MAX_BITS, &mean);
    if (mean > s3_iq_mean) s3_iq_mean = mean;
    if (mean_out) *mean_out = mean;
    s3_iq_ok++;
    if (mean < HOTRC_S3_MIN_AVG) return false;

    s3_decode_attempt++;
    uint32_t crc_fail = 0;
    bool found = hotrc_s3_find_frame(s3_bits, nbits, frame, &crc_fail);
    uint32_t dec_us = (uint32_t)(esp_timer_get_time() - dec_start);
    if (dec_us > s3_dec_us_max) s3_dec_us_max = dec_us;
    if (crc_fail) {
        s3_hdr_hit += crc_fail;
    } else if (!found) {
        uint32_t best = hotrc_s3_best_hdr(s3_bits, nbits);
        if (best < s3_best_hdr_err) s3_best_hdr_err = best;
    }
    if (found) {
        /* Payload start relative to the trigger time: one bit is 1 us at the
         * 1 Mbps chip rate. A constant capture latency cancels in relative
         * slot predictions. */
        s3_last_pkt_us = trig_us + frame->base_bit;
    }
    return found;
}

static void hotrc_s3_report(uint32_t now_ms, uint32_t *last_print_ms,
                            uint32_t pkt_count, uint32_t crc_fail_count) {
    if (now_ms - *last_print_ms < 500) return;
    *last_print_ms = now_ms;
    char line[420];
    int n = snprintf(line, sizeof(line),
                     "[STAT] %dM fofs=%d IQ=%lu drop=%lu cap_fail=%lu cap_us=%lu pk=%d avg=%lu ok=%lu crc_fail=%lu dec=%lu hdr=%lu best=%lu retune=%lu retune_us=%lu lpf=%d lock=%d dir=%d ch=%d T=%ld err=%ld miss=%lu flip=%lu dec_us=%lu\r\n",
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
                     rx_filter,
                     (int)s3_pll_locked, (int)s3_pll_dir, (int)s3_pll_ch,
                     (long)s3_pll_T_q4, (long)s3_pll_err_q4,
                     (unsigned long)s3_pll_miss, (unsigned long)s3_pll_flip,
                     (unsigned long)s3_dec_us_max);
    if (n > 0) burst_serial_send(line, (size_t)n);
    s3_iq_peak = 0;
    s3_iq_mean = 0;
    s3_cap_us_max = 0;
    s3_retune_us_max = 0;
    s3_dec_us_max = 0;
    s3_iq_drop = 0;
}

static void hotrc_s3_pll_loop(void) {
    hotrc_slot_track_t track;
    hotrc_slot_track_init(&track, hotrc_ds600_v3_protocol.hop_count);
    const uint8_t search_ch = (uint8_t)(HOTRC_S3_SEARCH_FREQ_MHZ - (int)HOTRC_V3_CHANNEL_BASE_MHZ);
    const uint8_t search_idx = hotrc_s3_hop_index(search_ch);

    uint32_t last_print_ms = 0;
    uint32_t pkt_count = 0;
    uint32_t crc_fail_count = 0;
    uint32_t printed = 0;
    int64_t prev_payload_us = 0;
    int tuned_mhz = HOTRC_S3_SEARCH_FREQ_MHZ;
    bool need_search_tune = false;
    bool last_pressed = false;

    /* Hold the 2 MHz RX filter for the whole session: per-burst I2C filter
     * writes cost milliseconds and would collide with slot timing. */
    hotrc_rx_filter_hold(true);

    while (1) {
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        bool pressed = (gpio_get_level(GPIO_NUM_0) == 0);
        if (pressed && !last_pressed) need_search_tune = true; /* BIND resets to search */
        last_pressed = pressed;
        if (need_search_tune) {
            if (tuned_mhz != HOTRC_S3_SEARCH_FREQ_MHZ) {
                if (hotrc_esp_sdr_retune(HOTRC_S3_SEARCH_FREQ_MHZ) == 0) {
                    tuned_mhz = HOTRC_S3_SEARCH_FREQ_MHZ;
                    s3_freq_mhz = tuned_mhz;
                }
            }
            track.locked = false;
            need_search_tune = false;
        }

        if (rx_recalibration_stale()) {
            /* A PHY DC-table rebuild invalidates the gain tables the fast
             * capture path relies on. Pay the full prepare_rx() once and
             * drop the lock so search starts from a clean RX state. */
            prepare_rx();
            track.locked = false;
            need_search_tune = true;
            continue;
        }

        if (!track.locked) {
            /* Search: continuous fast captures on 2441 until a CRC-valid
             * payload decodes, then anchor the slot phase from base_bit. */
            if (tuned_mhz != HOTRC_S3_SEARCH_FREQ_MHZ &&
                hotrc_esp_sdr_retune(HOTRC_S3_SEARCH_FREQ_MHZ) == 0) {
                tuned_mhz = HOTRC_S3_SEARCH_FREQ_MHZ;
                s3_freq_mhz = tuned_mhz;
            }
            hotrc_s3_frame_t frame;
            uint32_t mean = 0;
            bool ok = hotrc_s3_pll_capture(&frame, &mean);
            if ((s3_iq_ok & 63u) == 0u) vTaskDelay(1);
            if (ok) {
                int64_t payload_us = s3_last_pkt_us;
                int64_t p_q4 = payload_us * 16;
                hotrc_slot_track_acquire(&track, search_idx, p_q4);
                crc_fail_count = 0;
                long dt_ms = prev_payload_us ? (long)((payload_us - prev_payload_us) / 1000LL) : 0L;
                prev_payload_us = payload_us;
                pkt_count++;
                if (printed < 5u || (pkt_count % 20u) == 0u) {
                    printed++;
                    hotrc_s3_print_ch(tuned_mhz, &frame, dt_ms, pkt_count);
                }
            }
            s3_pll_locked = track.locked ? 1 : 0;
            s3_pll_dir = track.dir;
            s3_pll_T_q4 = track.T_q4;
            s3_pll_err_q4 = track.last_err_q4;
            s3_pll_miss = track.misses;
            s3_pll_flip = track.flips;
            s3_pll_ch = track.locked ? (int)search_idx : -1;
            now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
            hotrc_s3_report(now_ms, &last_print_ms, pkt_count, crc_fail_count);
            continue;
        }

        /* Phase-locked hopping: predict the next slot on the H table. */
        uint8_t next_ch = hotrc_ds600_v3_protocol.hop_channels[track.next_ch];
        int next_mhz = (int)HOTRC_V3_CHANNEL_BASE_MHZ + next_ch;
        if (next_mhz != tuned_mhz) {
            int64_t rt_start = esp_timer_get_time();
            int rc = hotrc_esp_sdr_retune((unsigned)next_mhz);
            uint32_t rt_us = (uint32_t)(esp_timer_get_time() - rt_start);
            s3_retune_count++;
            if (rt_us > s3_retune_us_max) s3_retune_us_max = rt_us;
            if (rc == 0) {
                tuned_mhz = next_mhz;
                s3_freq_mhz = next_mhz;
            }
        }

        int64_t payload_q4 = track.next_q4;
        int64_t trigger_q4 = payload_q4 - (int64_t)HOTRC_S3_PAYLOAD_LEAD_US * 16;
        int64_t latest_q4 = payload_q4 - (int64_t)HOTRC_S3_LATEST_START_US * 16;
        int64_t now_us = esp_timer_get_time();
        int64_t now_q4 = now_us * 16;

        if (now_q4 > latest_q4) {
            /* Too late for this slot: count a miss and move on (the miss
             * may flip the direction or drop the lock). */
            if (!hotrc_slot_track_skip(&track, 1)) need_search_tune = true;
        } else {
            if (now_q4 < trigger_q4) {
                int64_t wait_us = (trigger_q4 - now_q4) / 16;
                esp_rom_delay_us((uint32_t)wait_us);
            }
            hotrc_s3_frame_t frame;
            uint32_t mean = 0;
            bool ok = hotrc_s3_pll_capture(&frame, &mean);
            if (ok) {
                int64_t payload_us = s3_last_pkt_us;
                int64_t p_q4 = payload_us * 16;
                /* A far-off decode is a near-miss, not a phase anchor: the
                 * slot counts as missed toward a direction flip. */
                if (hotrc_slot_track_decode(&track, track.next_step, track.next_ch, p_q4)) {
                    hotrc_slot_track_advance(&track, 1);
                } else if (!hotrc_slot_track_skip(&track, 1)) {
                    need_search_tune = true;
                }
                long dt_ms = prev_payload_us ? (long)((payload_us - prev_payload_us) / 1000LL) : 0L;
                prev_payload_us = payload_us;
                pkt_count++;
                if (printed < 5u || (pkt_count % 20u) == 0u) {
                    printed++;
                    hotrc_s3_print_ch(next_mhz, &frame, dt_ms, pkt_count);
                }
            } else {
                /* Header hit with bad CRC is still a miss for phase locking. */
                if (!hotrc_slot_track_skip(&track, 1)) need_search_tune = true;
            }
        }

        s3_pll_locked = track.locked ? 1 : 0;
        s3_pll_dir = track.dir;
        s3_pll_T_q4 = track.T_q4;
        s3_pll_err_q4 = track.last_err_q4;
        s3_pll_miss = track.misses;
        s3_pll_flip = track.flips;
        s3_pll_ch = track.locked ? (int)track.next_ch : -1;
        now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        hotrc_s3_report(now_ms, &last_print_ms, pkt_count, crc_fail_count);
    }
}
#endif /* HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ */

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
    rcfg.protocol = hotrc_ds600_v3_protocol;
#endif
    hotrc_rx_init(&rx, &rcfg);

#if HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ
    (void)rx;
    hotrc_s3_pll_loop();
    return;
#else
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
                if (hotrc_s3_find_frame(s3_bits, nbits, &frame, &crc_fail_count)) {
                    int64_t now_us = esp_timer_get_time();
                    long dt_ms = (s3_last_pkt_us > 0) ? (long)((now_us - s3_last_pkt_us) / 1000LL) : 0L;
                    s3_last_pkt_us = now_us;
                    pkt_count++;
                    hotrc_s3_print_ch(frame_freq_mhz, &frame, dt_ms, pkt_count);
                } else {
                    if (crc_fail_count > crc_before) s3_hdr_hit++;
                    uint32_t best = hotrc_s3_best_hdr(s3_bits, nbits);
                    if (best < s3_best_hdr_err) s3_best_hdr_err = best;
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
#endif /* HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ */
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
#elif HOTRC_S3_PLL_MODE
    const char *banner = "[HOTRC-S3] Chipless RX ready. BIND=GPIO0, search=2441MHz, phase-locked FHSS 12ch\r\n";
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

#if HOTRC_S3_PLL_MODE && !HOTRC_S3_FIXED_FREQ
    /* The demod task owns RX timing in phase-locked mode; this task idles. */
    while (1) {
        vTaskDelay(1000);
    }
#else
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
            uint32_t m = hotrc_s3_pp(IQ_BUFFER, s3_pp_buf[wr_idx]);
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
#endif
}

#endif /* HOTRC_S3_H */
