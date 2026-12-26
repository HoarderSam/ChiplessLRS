/* See elrs_link.h. Follows FHSS.cpp and OTA.cpp of ExpressLRS 3.5.5. */
#include "elrs_link.h"

#define CHANNELS 80
#define OTA_VERSION 3

void elrs_hop_sequence(const uint8_t uid[4], uint8_t sequence[ELRS_HOPS]) {
    uint32_t seed = ((uint32_t)uid[0] << 24 | (uint32_t)uid[1] << 16 | (uint32_t)uid[2] << 8 | uid[3]) ^ OTA_VERSION;
    for (uint8_t *block = sequence; block < sequence + ELRS_HOPS; block += CHANNELS) {
        for (unsigned i = 0; i < CHANNELS; i++) block[i] = (uint8_t)i;
        block[0] = ELRS_SYNC_CHANNEL;
        block[ELRS_SYNC_CHANNEL] = 0;
        for (unsigned i = 1; i < CHANNELS; i++) {
            seed = (214013u * seed + 2531011u) & 0x7fffffffu;
            unsigned j = (seed >> 16) % (CHANNELS - 1) + 1;
            uint8_t t = block[i];
            block[i] = block[j];
            block[j] = t;
        }
    }
}

/* first replaces data[0]: the packet type, and for RC packets the slot. */
static unsigned crc14(const uint8_t data[8], const uint8_t uid[4], unsigned first) {
    unsigned crc = ((unsigned)uid[2] << 8 | uid[3]) ^ OTA_VERSION;
    for (unsigned i = 0; i < 7; i++) {
        crc ^= (i ? data[i] : first) << 6;
        for (unsigned b = 0; b < 8; b++) crc = crc & 0x2000 ? crc << 1 ^ 0x2e57 : crc << 1;
        crc &= 0x3fff;
    }
    return crc;
}

int elrs_check(const uint8_t data[8], const uint8_t uid[4], unsigned hop) {
    const unsigned kind = data[0] & 3, want = (unsigned)(data[0] >> 2) << 8 | data[7];
    for (unsigned slot = 0; slot <= (kind ? 0 : hop); slot++) {
        if (crc14(data, uid, kind | slot << 2) == want) return (int)slot;
    }
    return -1;
}

void elrs_link_stats(uint8_t data[8], const uint8_t uid[4], unsigned quality, unsigned weakness_dbm, int snr_db) {
    data[0] = 3; /* telemetry */
    data[1] = 1; /* link statistics */
    data[2] = data[3] = (uint8_t)(weakness_dbm & 127);
    data[3] |= 128; /* the model matches */
    data[4] = (uint8_t)(quality & 127);
    data[5] = (uint8_t)(int8_t)(snr_db * 4);
    data[6] = 0;
    const unsigned crc = crc14(data, uid, 3);
    data[0] |= (uint8_t)(crc >> 8 << 2);
    data[7] = (uint8_t)crc;
}

/* The rounding of crsf_protocol.h, by way of the CRSF scale: 172 to 1811 is 988 to 2012 us. */
static unsigned scale(unsigned x, unsigned in_min, unsigned in_max, unsigned out_min, unsigned out_max) {
    return ((x - in_min) * (out_max - out_min) * 2 / (in_max - in_min) + out_min * 2 + 1) / 2;
}
static uint16_t crsf_us(unsigned crsf) {
    return (uint16_t)scale(crsf, 172, 1811, 988, 2012);
}
static unsigned steps_crsf(unsigned value, unsigned top) {
    return value * (1792 - 191) / top + 191;
}

void elrs_channels_crsf(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                        uint16_t crsf[ELRS_CHANNELS]) {
    const uint64_t bits = data[1] | data[2] << 8 | (uint64_t)data[3] << 16 | (uint64_t)data[4] << 24 |
                          (uint64_t)data[5] << 32;
    for (unsigned i = 0; i < 4; i++) crsf[i] = (uint16_t)(scale((unsigned)(bits >> 10 * i) & 1023, 0, 1023, 172, 1811));
    crsf[4] = (uint16_t)(data[6] >> 7 ? 1792 : 191);
    if (hybrid) {
        const unsigned index = data[6] >> 3 & 7, value = data[6] & 7;
        if (index >= 6)
            crsf[11] = (uint16_t)(steps_crsf(data[6] & 15, 15));
        else
            crsf[5 + index] = (uint16_t)(!value ? 191 : value == 5 ? 1792 : value > 5 ? 992 : value * 240 + 391);
    } else {
        const unsigned index = ((nonce & 7) + (nonce >> 3 & 1)) % 8;
        const unsigned top = denominator > 1 && denominator < 8 ? 63 : 127; /* a telemetry bit takes one */
        if (index < 7) crsf[5 + index] = (uint16_t)(steps_crsf(data[6] & top, top));
    }
}

void elrs_channels(const uint8_t data[8], uint8_t nonce, unsigned denominator, bool hybrid,
                   uint16_t us[ELRS_CHANNELS]) {
    uint16_t crsf[ELRS_CHANNELS] = {0};
    elrs_channels_crsf(data, nonce, denominator, hybrid, crsf);
    for (unsigned i = 0; i < ELRS_CHANNELS; i++)
        if (crsf[i]) us[i] = crsf_us(crsf[i]);
}
