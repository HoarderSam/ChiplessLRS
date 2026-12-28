#ifndef HOTRC_GFSK_DEMOD_H
#define HOTRC_GFSK_DEMOD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hotrc_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Fixed-point software GFSK demodulator + LT89xx SyncWord correlator
 * for Chipless WiFi-SDR reception of HotRC DS600 V3 (F-06A).
 *
 * Pure integer math (no FPU required) so it runs smoothly on classic ESP32.
 *
 * Pipeline:
 *   int8 IQ pairs -> FM discriminator (i[n-1]*q[n] - q[n-1]*i[n])
 *                 -> DC offset tracking + slicer
 *                 -> symbol sampling
 *                 -> 32-bit SyncWord match (with Hamming tolerance)
 *                 -> length byte (0x0A) + 10-byte payload -> hotrc_raw_packet_t
 */

typedef struct {
    uint32_t sample_rate_hz;     /* IQ sample rate, e.g. 4000000 */
    uint32_t symbol_rate_bps;    /* LT89xx data rate, e.g. 1000000 */
    uint32_t sync_word;          /* 32-bit SyncWord (e.g. 0x12345678 for BIND) */
    uint8_t  max_sync_errors;    /* Max allowed bit errors in SyncWord (0..4) */
    uint8_t  expected_len;       /* Expected LT89xx payload length (10 bytes) */
} hotrc_gfsk_cfg_t;

typedef struct {
    hotrc_gfsk_cfg_t cfg;
    uint32_t         sps;            /* Integer samples per symbol */
    uint32_t         sps_counter;    /* Legacy phase counter */
    int32_t          sps_q8;         /* Fractional samples per symbol (Q8) */
    int32_t          phase_q8;       /* Current PLL symbol phase (Q8) */
    uint8_t          prev_sign;      /* Previous FM metric sign for edge PLL */
    int16_t          prev_i;
    int16_t          prev_q;
    int16_t          i_hist[3];      /* Short matched-filter history for I */
    int16_t          q_hist[3];      /* Short matched-filter history for Q */
    int32_t          dc_est;         /* Q8 DC offset estimate */
    uint32_t         shift_reg;      /* Sliding 32-bit SyncWord register */
    bool             in_frame;       /* True after SyncWord matched */
    uint8_t          bit_pos;        /* 0..7 within current byte */
    uint8_t          cur_byte;
    uint8_t          frame_len;      /* Length byte read from FIFO header */
    uint8_t          byte_idx;       /* Current payload byte index */
    bool             got_len_byte;
    uint8_t          buf[HOTRC_MAX_PACKET_LEN];
    uint8_t          rf_channel;
    uint32_t         sync_hits;      /* Total SyncWord matches */
    uint32_t         len_rejects;    /* Matches rejected by length byte */
    uint8_t          last_len;       /* Last seen length byte after SyncWord */
} hotrc_gfsk_demod_t;

/** Populate GFSK demodulator config with safe defaults for HotRC DS600 V3. */
void hotrc_gfsk_default_cfg(hotrc_gfsk_cfg_t *cfg);

/** Initialize demodulator state. Returns 0 on success, negative on error. */
int hotrc_gfsk_init(hotrc_gfsk_demod_t *d, const hotrc_gfsk_cfg_t *cfg);

/** Update active SyncWord (e.g. switch from BIND 0x12345678 to TX SyncWord). */
void hotrc_gfsk_set_sync_word(hotrc_gfsk_demod_t *d, uint32_t sync_word);

/** Reset frame hunter state (keep config). */
void hotrc_gfsk_reset(hotrc_gfsk_demod_t *d);

/**
 * Feed interleaved int8 IQ samples [I0, Q0, I1, Q1, ...] into the demodulator.
 *
 * Returns true if a complete packet matching `sync_word` and `expected_len`
 * was recovered and written to `out_pkt`.
 */
bool hotrc_gfsk_feed_iq(hotrc_gfsk_demod_t *d,
                        const int8_t *iq,
                        size_t iq_pair_count,
                        uint32_t now_ms,
                        hotrc_raw_packet_t *out_pkt);

/**
 * Feed a single already-sliced bit (MSB-first) into the SyncWord/frame parser.
 * Returns true when a complete packet is ready in `out_pkt`.
 */
bool hotrc_gfsk_feed_bit(hotrc_gfsk_demod_t *d,
                         uint8_t bit,
                         uint32_t now_ms,
                         hotrc_raw_packet_t *out_pkt);

#ifdef __cplusplus
}
#endif

#endif /* HOTRC_GFSK_DEMOD_H */
