#include "hotrc_gfsk_demod.h"

#include <string.h>

static uint8_t popcount32(uint32_t x)
{
    uint8_t n = 0;
    while (x) {
        x &= (x - 1);
        n++;
    }
    return n;
}

void hotrc_gfsk_default_cfg(hotrc_gfsk_cfg_t *cfg)
{
    if (!cfg) {
        return;
    }
    cfg->sample_rate_hz  = 4000000UL;
    cfg->symbol_rate_bps = 1000000UL;
    cfg->sync_word       = ((uint32_t)HOTRC_V3_BIND_SYNC_HIGH << 16) | HOTRC_V3_BIND_SYNC_LOW;
    cfg->max_sync_errors = 2;
    cfg->expected_len    = HOTRC_V3_FRAME_LEN;
}

void hotrc_gfsk_reset(hotrc_gfsk_demod_t *d)
{
    if (!d) {
        return;
    }
    d->sps_counter  = 0;
    d->phase_q8     = 0;
    d->prev_sign    = 0;
    d->prev_i       = 0;
    d->prev_q       = 0;
    memset(d->i_hist, 0, sizeof(d->i_hist));
    memset(d->q_hist, 0, sizeof(d->q_hist));
    d->dc_est       = 0;
    d->shift_reg    = 0;
    d->in_frame     = false;
    d->bit_pos      = 0;
    d->cur_byte     = 0;
    d->frame_len    = 0;
    d->byte_idx     = 0;
    d->got_len_byte = false;
    memset(d->buf, 0, sizeof(d->buf));
}

int hotrc_gfsk_init(hotrc_gfsk_demod_t *d, const hotrc_gfsk_cfg_t *cfg)
{
    if (!d || !cfg || cfg->symbol_rate_bps == 0 || cfg->sample_rate_hz < cfg->symbol_rate_bps) {
        return -1;
    }
    memset(d, 0, sizeof(*d));
    d->cfg = *cfg;
    d->sps = cfg->sample_rate_hz / cfg->symbol_rate_bps;
    if (d->sps == 0) {
        d->sps = 1;
    }
    d->sps_q8 = (int32_t)(((uint64_t)cfg->sample_rate_hz << 8) / cfg->symbol_rate_bps);
    if (d->sps_q8 < 256) {
        d->sps_q8 = 256;
    }
    return 0;
}

void hotrc_gfsk_set_sync_word(hotrc_gfsk_demod_t *d, uint32_t sync_word)
{
    if (!d) {
        return;
    }
    d->cfg.sync_word = sync_word;
    d->in_frame      = false;
    d->shift_reg     = 0;
}

bool hotrc_gfsk_feed_bit(hotrc_gfsk_demod_t *d,
                         uint8_t bit,
                         uint32_t now_ms,
                         hotrc_raw_packet_t *out_pkt)
{
    bit &= 1;

    if (!d->in_frame) {
        d->shift_reg = (d->shift_reg << 1) | bit;
        uint8_t errs = popcount32(d->shift_reg ^ d->cfg.sync_word);
        if (errs <= d->cfg.max_sync_errors) {
            d->sync_hits++;
            d->in_frame     = true;
            d->bit_pos      = 0;
            d->cur_byte     = 0;
            d->byte_idx     = 0;
            d->frame_len    = 0;
            d->got_len_byte = false;
        }
        return false;
    }

    d->cur_byte = (uint8_t)((d->cur_byte << 1) | bit);
    d->bit_pos++;
    if (d->bit_pos < 8) {
        return false;
    }
    d->bit_pos = 0;

    if (!d->got_len_byte) {
        d->last_len = d->cur_byte;
        d->got_len_byte = true;
        if (d->cfg.expected_len == 0) {
            /* Raw live-channel capture mode: collect bytes 44..55 after SyncWord
             * (frame bytes 48..59 in ds600_2441.cs8 where CH1..CH6 change live). */
            d->frame_len = 56;
            d->byte_idx = 1;
            d->cur_byte = 0;
            return false;
        }
        d->frame_len = d->cur_byte;
        if (d->frame_len == 0 ||
            d->frame_len > HOTRC_MAX_PACKET_LEN ||
            d->frame_len != d->cfg.expected_len) {
            /* False sync match — resume hunting */
            d->len_rejects++;
            d->in_frame = false;
        }
        d->cur_byte = 0;
        return false;
    }

    if (d->cfg.expected_len == 0) {
        if (d->byte_idx >= 44 && d->byte_idx < 56) {
            d->buf[d->byte_idx - 44] = d->cur_byte;
        }
        d->byte_idx++;
        d->cur_byte = 0;
        if (d->byte_idx >= d->frame_len) {
            if (out_pkt) {
                memset(out_pkt, 0, sizeof(*out_pkt));
                memcpy(out_pkt->data, d->buf, 12);
                out_pkt->len        = 12;
                out_pkt->rf_channel = d->rf_channel;
                out_pkt->rssi_dbm   = -60;
                out_pkt->rx_time_ms = now_ms;
            }
            d->in_frame = false;
            return true;
        }
        return false;
    }

    d->buf[d->byte_idx++] = d->cur_byte;
    d->cur_byte = 0;

    if (d->byte_idx >= d->frame_len) {
        if (out_pkt) {
            memset(out_pkt, 0, sizeof(*out_pkt));
            memcpy(out_pkt->data, d->buf, d->frame_len);
            out_pkt->len        = d->frame_len;
            out_pkt->rf_channel = d->rf_channel;
            out_pkt->rssi_dbm   = -60;
            out_pkt->rx_time_ms = now_ms;
        }
        d->in_frame = false;
        return true;
    }

    return false;
}

bool hotrc_gfsk_feed_iq(hotrc_gfsk_demod_t *d,
                        const int8_t *iq,
                        size_t iq_pair_count,
                        uint32_t now_ms,
                        hotrc_raw_packet_t *out_pkt)
{
    if (!d || !iq || iq_pair_count == 0) {
        return false;
    }

    int32_t half_sps_q8 = d->sps_q8 >> 1;

    for (size_t n = 0; n < iq_pair_count; n++) {
        int16_t raw_i = (int16_t)iq[2 * n];
        int16_t raw_q = (int16_t)iq[2 * n + 1];

        /* 2-tap matched filter suppresses HF noise without closing the bit eye */
        int16_t cur_i = (int16_t)((raw_i + d->i_hist[0]) >> 1);
        int16_t cur_q = (int16_t)((raw_q + d->q_hist[0]) >> 1);
        d->i_hist[0] = raw_i;
        d->q_hist[0] = raw_q;

        /* FM quadrature discriminator: imag(s[n] * conj(s[n-1])) */
        int32_t fm = (int32_t)d->prev_i * (int32_t)cur_q -
                     (int32_t)d->prev_q * (int32_t)cur_i;
        d->prev_i = cur_i;
        d->prev_q = cur_q;

        /* Slow DC tracking in Q8 (adapts to carrier frequency offset) */
        d->dc_est += ((fm << 8) - d->dc_est) >> 10;
        int32_t metric = fm - (d->dc_est >> 8);
        uint8_t cur_sign = (metric > 0) ? 1 : 0;

        /* Edge-tracking PLL: on every zero-crossing pull phase smoothly toward 0
         * so the sampling instant (sps_q8 / 2) locks to the center of the bit eye. */
        if (cur_sign != d->prev_sign) {
            if (d->phase_q8 > half_sps_q8) {
                /* Slightly late transition: pull toward next symbol start */
                d->phase_q8 += (d->sps_q8 - d->phase_q8) >> 1;
            } else {
                /* Slightly early transition: pull toward current symbol start */
                d->phase_q8 >>= 1;
            }
            d->prev_sign = cur_sign;
        }

        int32_t prev_phase = d->phase_q8;
        d->phase_q8 += 256; /* +1.0 sample in Q8 */

        if (prev_phase < half_sps_q8 && d->phase_q8 >= half_sps_q8) {
            if (hotrc_gfsk_feed_bit(d, cur_sign, now_ms, out_pkt)) {
                while (d->phase_q8 >= d->sps_q8) {
                    d->phase_q8 -= d->sps_q8;
                }
                return true;
            }
        }
        while (d->phase_q8 >= d->sps_q8) {
            d->phase_q8 -= d->sps_q8;
        }
    }

    return false;
}
