#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hotrc_gfsk_demod.h"
#include "hotrc_rx.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static void append_byte_bits(uint8_t *bits, size_t *pos, uint8_t b)
{
    for (int i = 7; i >= 0; i--) {
        bits[(*pos)++] = (uint8_t)((b >> i) & 1);
    }
}

int main(void)
{
    const uint32_t fs   = 4000000UL;
    const uint32_t br   = 1000000UL;
    const uint32_t sps  = fs / br;
    const uint32_t sync = 0xE4090139UL; /* Captured TX SyncWord (reg 0x27=0xE409, reg 0x24=0x0139) */
    const uint8_t  neutral[10] = { 0x80, 0x38, 0x64, 0x22, 0x96, 0xB0, 0x84, 0x25, 0x2C, 0x01 };

    /* 1. Build bit stream: preamble + SyncWord + len(0x0A) + 10-byte payload */
    uint8_t bits[256];
    size_t nbits = 0;
    append_byte_bits(bits, &nbits, 0xAA);
    append_byte_bits(bits, &nbits, 0xAA);
    append_byte_bits(bits, &nbits, (uint8_t)(sync >> 24));
    append_byte_bits(bits, &nbits, (uint8_t)(sync >> 16));
    append_byte_bits(bits, &nbits, (uint8_t)(sync >> 8));
    append_byte_bits(bits, &nbits, (uint8_t)(sync & 0xFF));
    append_byte_bits(bits, &nbits, 0x0A);
    for (int i = 0; i < 10; i++) {
        append_byte_bits(bits, &nbits, neutral[i]);
    }

    /* 2. Modulate into int8 interleaved IQ (simple FSK, deviation = 250 kHz) */
    const double dev_hz = 250000.0;
    int8_t iq[256 * 4 * 2];
    size_t npairs = nbits * sps;
    double phase = 0.0;
    for (size_t b = 0; b < nbits; b++) {
        double freq = bits[b] ? dev_hz : -dev_hz;
        double dphase = 2.0 * M_PI * freq / (double)fs;
        for (uint32_t s = 0; s < sps; s++) {
            size_t idx = b * sps + s;
            iq[2 * idx]     = (int8_t)lround(100.0 * cos(phase));
            iq[2 * idx + 1] = (int8_t)lround(100.0 * sin(phase));
            phase += dphase;
        }
    }

    /* 3. Demodulate IQ -> raw packet */
    hotrc_gfsk_cfg_t gcfg;
    hotrc_gfsk_default_cfg(&gcfg);
    gcfg.sample_rate_hz  = fs;
    gcfg.symbol_rate_bps = br;
    gcfg.sync_word       = sync;
    gcfg.max_sync_errors = 1;
    gcfg.expected_len    = 10;

    hotrc_gfsk_demod_t demod;
    assert(hotrc_gfsk_init(&demod, &gcfg) == 0);

    hotrc_raw_packet_t pkt;
    bool got = hotrc_gfsk_feed_iq(&demod, iq, npairs, 500, &pkt);
    assert(got);
    assert(pkt.len == 10);
    assert(memcmp(pkt.data, neutral, 10) == 0);

    /* 4. Feed recovered packet into hotrc_rx decoder */
    hotrc_rx_t rx;
    hotrc_rx_config_t rcfg;
    hotrc_rx_default_config(&rcfg);
    assert(hotrc_rx_init(&rx, &rcfg) == 0);
    assert(hotrc_rx_process_packet(&rx, &pkt, 500));
    assert(hotrc_rx_is_linked(&rx));

    hotrc_channels_t ch;
    assert(hotrc_rx_get_channels(&rx, &ch));
    assert(ch.valid);

    printf("hotrc_gfsk_demod host tests PASSED (CH1..CH6: %u %u %u %u %u %u)\n",
           ch.raw[0], ch.raw[1], ch.raw[2], ch.raw[3], ch.raw[4], ch.raw[5]);
    return 0;
}
