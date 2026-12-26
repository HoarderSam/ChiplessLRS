/* See crsf.h. Follows SerialCRSF.cpp and crsf_protocol.h of ExpressLRS 3.5.5. */
#include "crsf.h"

#include <string.h>

#define RATE_250HZ  7    /* expresslrs_RFrates_e */
#define SENSITIVITY (-108) /* dBm, of ExpressLRS at 250 Hz */

/* Address, length, type, the payload that is already there, checksum of the type and payload. */
static void finish(uint8_t *frame, unsigned size, uint8_t type) {
    frame[0] = 0xc8;
    frame[1] = (uint8_t)(size - 2);
    frame[2] = type;
    uint8_t crc = 0;
    for (unsigned i = 2; i < size - 1; i++) {
        crc ^= frame[i];
        for (unsigned b = 0; b < 8; b++) crc = (uint8_t)(crc & 0x80 ? crc << 1 ^ 0xd5 : crc << 1);
    }
    frame[size - 1] = crc;
}

void crsf_channels_frame(uint8_t frame[CRSF_CHANNELS_FRAME], const uint16_t channel[CRSF_CHANNELS]) {
    memset(frame, 0, CRSF_CHANNELS_FRAME);
    for (unsigned bit = 0; bit < 11 * CRSF_CHANNELS; bit++)
        frame[3 + bit / 8] |= (uint8_t)((channel[bit / 11] >> bit % 11 & 1) << bit % 8);
    finish(frame, CRSF_CHANNELS_FRAME, 0x16);
}

void crsf_link_frame(uint8_t frame[CRSF_LINK_FRAME], int dbm, unsigned quality, int snr_db) {
    memset(frame, 0, CRSF_LINK_FRAME); /* one antenna, transmitter power and downlink unknown */
    frame[3] = (uint8_t)-dbm;
    frame[5] = (uint8_t)quality;
    frame[6] = (uint8_t)(int8_t)snr_db;
    frame[8] = RATE_250HZ;
    finish(frame, CRSF_LINK_FRAME, 0x14);
}

void crsf_link_channels(uint16_t channel[CRSF_CHANNELS], int dbm, unsigned quality) {
    dbm = dbm < SENSITIVITY ? SENSITIVITY : dbm > -50 ? -50 : dbm;
    const unsigned part[2] = {quality * 1023 / 100, (unsigned)(dbm - SENSITIVITY) * 1023 / (unsigned)(-50 - SENSITIVITY)};
    for (unsigned i = 0; i < 2; i++) channel[14 + i] = (uint16_t)((part[i] * (1811 - 172) * 2 / 1023 + 2 * 172 + 1) / 2);
}
