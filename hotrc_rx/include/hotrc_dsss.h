#ifndef HOTRC_DSSS_H
#define HOTRC_DSSS_H

/* Portable HotRC DS600 V3 LT8910 125 kbps 4->32 DSSS decoder.
 * The RF capture frontend is platform-specific; this file contains only
 * integer DSP, frame parsing, CRC-16 and RC channel unpacking.
 * Verified against live captures and host tests; see docs/HOTRC_DS600_V3_PROTOCOL.md. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "hotrc_rx.h"

#define HOTRC_DSSS_HDR_MAX_ERR       4u
#define HOTRC_DSSS_SYM_MAX_ERR       5u
#define HOTRC_DSSS_PKT_BYTES        13u   /* len + type + 9B payload + CRC16 */
#define HOTRC_DSSS_PKT_NIBS         26u   /* 26 x 32 = 832 bits */
#define HOTRC_DSSS_PKT_BITS         (HOTRC_DSSS_PKT_NIBS * 32u)
#define HOTRC_DSSS_SYNC_OFFSET      260u  /* 8 x 32 sync + 4-bit raw trailer */
#define HOTRC_DSSS_PWM_OFFSET_US    400u

/* Exact 16-symbol LT8910 125 kbps 4->32 DSSS codebook (nibbles 0x0..0xF).
 * Derived from the rank-5 RM(1,5)/PN31 (x^5+x^3+1, poly 0x29) codebook and
 * verified 100% across all 9 baseline states + CH1/CH2 sweeps via CRC-16.
 * Every pair of distinct codewords has exact Hamming distance 16/32. */
static const uint32_t hotrc_dsss_nib_cw[16] = {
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
} hotrc_dsss_frame_t;


typedef struct {
    int16_t i_hist, q_hist;
    int16_t prev_i, prev_q;
    int32_t dc_est;
    int32_t phase_q8;
    uint8_t prev_sign;
} hotrc_dsss_extract_state_t;

static inline void hotrc_dsss_extract_reset(hotrc_dsss_extract_state_t *state) {
    *state = (hotrc_dsss_extract_state_t){0};
}

/* Process one int8 I/Q pair.  Returns true when the edge PLL emits a bit.
 * Keeping this sample-level operation shared makes packed-IQ adapters use
 * exactly the same discriminator and edge tracking as the int8 frontend. */
static inline bool hotrc_dsss_extract_sample(hotrc_dsss_extract_state_t *state,
                                              int8_t raw_i, int8_t raw_q,
                                              uint8_t *out_bit) {
    /* 16 MSps / 1 Mbps = 16.0 samples per symbol (Q8 = 4096, half = 2048). */
    const int32_t sps_q8      = 4096;
    const int32_t half_sps_q8 = 2048;
    int16_t cur_i = (int16_t)(((int16_t)raw_i + state->i_hist) >> 1);
    int16_t cur_q = (int16_t)(((int16_t)raw_q + state->q_hist) >> 1);
    state->i_hist = raw_i;
    state->q_hist = raw_q;

    int32_t fm = (int32_t)state->prev_i * (int32_t)cur_q -
                 (int32_t)state->prev_q * (int32_t)cur_i;
    state->prev_i = cur_i;
    state->prev_q = cur_q;

    /* Multiplication avoids the undefined behaviour of left-shifting a
     * negative FM value while retaining the original Q8 accumulator. */
    state->dc_est += ((fm * 256) - state->dc_est) >> 10;
    int32_t metric = fm - (state->dc_est >> 8);
    uint8_t cur_sign = (metric > 0) ? 1u : 0u;

    if (cur_sign != state->prev_sign) {
        if (state->phase_q8 > half_sps_q8) {
            state->phase_q8 += (sps_q8 - state->phase_q8) >> 1;
        } else {
            state->phase_q8 >>= 1;
        }
        state->prev_sign = cur_sign;
    }

    int32_t prev_phase = state->phase_q8;
    state->phase_q8 += 256;
    bool emit = prev_phase < half_sps_q8 && state->phase_q8 >= half_sps_q8;
    if (emit) *out_bit = cur_sign;
    while (state->phase_q8 >= sps_q8) {
        state->phase_q8 -= sps_q8;
    }
    return emit;
}

static inline unsigned hotrc_dsss_extract_bits(const int8_t *iq, size_t n, uint8_t *out, unsigned max_bits) {
    hotrc_dsss_extract_state_t state;
    hotrc_dsss_extract_reset(&state);
    unsigned nb = 0;
    for (size_t k = 0; k < n && nb < max_bits; k++) {
        uint8_t bit;
        if (hotrc_dsss_extract_sample(&state, iq[2 * k], iq[2 * k + 1], &bit)) {
            out[nb++] = bit;
        }
    }
    return nb;
}

static uint32_t hotrc_dsss_get_u32(const uint8_t *bits, unsigned pos) {
    uint32_t w = 0;
    for (unsigned k = 0; k < 32u; k++) {
        w = (w << 1) | (uint32_t)(bits[pos + k] & 1u);
    }
    return w;
}

static uint16_t hotrc_dsss_crc16(const uint8_t *data, size_t len) {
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

static uint8_t hotrc_dsss_best_nib(const uint8_t *bits, unsigned pos, uint8_t *out_err) {
    uint32_t w = hotrc_dsss_get_u32(bits, pos);
    uint8_t best_e = 255u;
    uint8_t best_n = 0u;
    for (uint8_t n = 0; n < 16u; n++) {
        uint8_t e = (uint8_t)__builtin_popcount(w ^ hotrc_dsss_nib_cw[n]);
        if (e < best_e) {
            best_e = e;
            best_n = n;
            if (e == 0u) break;
        }
    }
    *out_err = best_e;
    return best_n;
}

static bool hotrc_dsss_decode_nib_track(const uint8_t *bits, unsigned nbits,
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
        uint8_t n = hotrc_dsss_best_nib(bits, (unsigned)cand, &e);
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

static bool hotrc_dsss_try_decode_at(const uint8_t *bits, unsigned nbits,
                                   unsigned base, hotrc_dsss_frame_t *out,
                                   bool *out_hdr_hit) {
    uint8_t nibs[HOTRC_DSSS_PKT_NIBS];
    uint8_t err_sum = 0u;
    uint8_t err_max = 0u;
    unsigned cur = base;

    for (unsigned k = 0; k < HOTRC_DSSS_PKT_NIBS; k++) {
        uint8_t e = 0u;
        uint8_t n = 0u;
        uint8_t lim = (k < 4u) ? HOTRC_DSSS_HDR_MAX_ERR : HOTRC_DSSS_SYM_MAX_ERR;
        unsigned next = cur;
        if (!hotrc_dsss_decode_nib_track(bits, nbits, cur, lim, &n, &e, &next)) {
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

    uint8_t pkt[HOTRC_DSSS_PKT_BYTES];
    for (unsigned bi = 0; bi < HOTRC_DSSS_PKT_BYTES; bi++) {
        pkt[bi] = (uint8_t)(nibs[2u * bi] | (uint8_t)(nibs[2u * bi + 1u] << 4));
    }
    uint16_t crc_rx = (uint16_t)pkt[11] | (uint16_t)((uint16_t)pkt[12] << 8);
    uint16_t crc_calc = hotrc_dsss_crc16(pkt, 11u);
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
        uint16_t us = (uint16_t)(out->raw[ch] + HOTRC_DSSS_PWM_OFFSET_US);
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
    if (base >= HOTRC_DSSS_SYNC_OFFSET) {
        unsigned scur = base - HOTRC_DSSS_SYNC_OFFSET;
        uint8_t snibs[8];
        bool ok = true;
        for (unsigned k = 0; k < 8u; k++) {
            uint8_t e = 0u, n = 0u;
            unsigned next = scur;
            if (!hotrc_dsss_decode_nib_track(bits, nbits, scur, HOTRC_DSSS_SYM_MAX_ERR, &n, &e, &next)) {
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

static bool hotrc_dsss_find_frame(const uint8_t *bits, unsigned nbits,
                                hotrc_dsss_frame_t *out, uint32_t *out_crc_fail) {
    if (nbits < HOTRC_DSSS_PKT_BITS) return false;

    for (unsigned pos = 0; pos + HOTRC_DSSS_PKT_BITS <= nbits; ) {
        uint32_t w = hotrc_dsss_get_u32(bits, pos);
        uint8_t e = (uint8_t)__builtin_popcount(w ^ hotrc_dsss_nib_cw[0xAu]);
        if (e <= HOTRC_DSSS_HDR_MAX_ERR) {
            /* Lock onto the minimum-error alignment of s8 (0xA) within pos..pos+5. */
            unsigned best_pos = pos;
            uint8_t best_e = e;
            for (unsigned p2 = pos + 1u; p2 <= pos + 5u && p2 + HOTRC_DSSS_PKT_BITS <= nbits; p2++) {
                uint8_t e2 = (uint8_t)__builtin_popcount(hotrc_dsss_get_u32(bits, p2) ^ hotrc_dsss_nib_cw[0xAu]);
                if (e2 < best_e) {
                    best_e = e2;
                    best_pos = p2;
                }
            }
            bool hdr_hit = false;
            if (hotrc_dsss_try_decode_at(bits, nbits, best_pos, out, &hdr_hit)) {
                return true;
            }
            if (hdr_hit && out_crc_fail) (*out_crc_fail)++;
            /* A false header candidate must not hide a real header a few bits
             * later. Advancing by 24 bits can skip a valid frame entirely. */
            pos++;
        } else {
            pos++;
        }
    }
    return false;
}


#endif /* HOTRC_DSSS_H */
