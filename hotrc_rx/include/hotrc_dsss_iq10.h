#ifndef HOTRC_DSSS_IQ10_H
#define HOTRC_DSSS_IQ10_H

/* Packed IQ10 input adapter for the portable HotRC DSSS decoder.
 *
 * ESP-SDR stores one complex sample in a 32-bit word: signed I in bits 0..9
 * and signed Q in bits 10..19.  This adapter performs only ADC-to-int8
 * scaling and DC removal.  The shared sample-level FM discriminator, edge
 * tracker, DSSS decoder, CRC and channel unpacking remain in hotrc_dsss.h.
 * No full-size int8 IQ copy is needed on the classic ESP32.
 */
#include <stddef.h>
#include <stdint.h>

#include "hotrc_dsss.h"

/* Explicit sign extension avoids relying on an implementation-defined right
 * shift of a negative value.  The hardware fields are signed 10-bit values. */
static inline int16_t hotrc_dsss_iq10_i(uint32_t word) {
    int16_t value = (int16_t)(word & 0x3FFu);
    return (value & 0x200) ? (int16_t)(value - 0x400) : value;
}

static inline int16_t hotrc_dsss_iq10_q(uint32_t word) {
    int16_t value = (int16_t)((word >> 10) & 0x3FFu);
    return (value & 0x200) ? (int16_t)(value - 0x400) : value;
}

static inline unsigned hotrc_dsss_extract_iq10_bits(const uint32_t *iq, size_t n,
                                                     int16_t dc_i, int16_t dc_q,
                                                     uint8_t *out, unsigned max_bits) {
    hotrc_dsss_extract_state_t state;
    hotrc_dsss_extract_reset(&state);
    unsigned nb = 0;

    for (size_t k = 0; k < n && nb < max_bits; k++) {
        uint32_t w = iq[k];
        int16_t raw_i = hotrc_dsss_iq10_i(w);
        int16_t raw_q = hotrc_dsss_iq10_q(w);
        int16_t si = (int16_t)(raw_i - dc_i);
        int16_t sq = (int16_t)(raw_q - dc_q);
        int16_t oi = si >> 2;
        int16_t oq = sq >> 2;
        if (oi > 127) oi = 127; else if (oi < -128) oi = -128;
        if (oq > 127) oq = 127; else if (oq < -128) oq = -128;

        uint8_t bit;
        if (hotrc_dsss_extract_sample(&state, (int8_t)oi, (int8_t)oq, &bit)) {
            out[nb++] = bit;
        }
    }
    return nb;
}

#endif /* HOTRC_DSSS_IQ10_H */
