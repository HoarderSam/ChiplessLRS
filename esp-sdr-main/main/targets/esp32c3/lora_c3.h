/* ExpressLRS 2.4 GHz LoRa decoder for SF6 (250 Hz) on chips without FPU or vector unit. Works
 * on raw 16 MS/s samples of the ESP32-C3 with integers only. Portable C, tested on the PC with
 * recordings. The channel must lie 4 MHz above the tuned frequency.
 *
 * Time is counted in 1/13 of a sample: a chip is 256 units, a symbol 16384, a microsecond 208. */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define LORA_BYTES     8
#define LORA_US        208
#define LORA_SYMBOL    16384
#define LORA_PREAMBLE  14
#define LORA_DATA      22

typedef struct {
    int32_t start;            /* where the preamble begins, in time units from the first sample */
    int32_t cfo;              /* carrier offset, 1/256 of a bin (12.7 kHz) */
    uint8_t data[LORA_BYTES]; /* dewhitened. The caller checks the CRC. */
    uint8_t symbols, fixed, failed;
    uint8_t quality;          /* mean share of the energy in the strongest bin, percent */
    int16_t level;            /* signal strength in 1/16 dB: the size in ADC counts less the gain */
} lora_packet_t;

/* mirrored: the chirps run the other way, see elrs_mirrored. Times and carrier offsets keep their
 * meaning. */
void lora_init(bool mirrored);
/* 10 log10(v) in 1/16 dB, within 0.3 dB. v must not be 0. */
int32_t lora_decibel(uint32_t v);
/* Is a preamble in this short record? If so, *boundary is the start of one of its symbols, off by
 * the carrier offset. */
bool lora_preamble(const uint32_t *iq, uint32_t n, int32_t *boundary);
/* Decode a packet from a symbol boundary that lora_preamble found, moved to the time of this
 * record. The record must hold the sync word, the downchirps and 11 data symbols. */
bool lora_find(const uint32_t *iq, uint32_t n, int32_t boundary, lora_packet_t *p);
/* Decode a packet that starts within about 12 chips of p->start and has p->cfo. Updates both.
 * The record must begin before the upchirps that follow the downchirps, 18.25 symbols in. */
bool lora_track(const uint32_t *iq, uint32_t n, lora_packet_t *p);
/* The data symbols of a packet, the inverse of the decoding. */
void lora_encode(const uint8_t data[LORA_BYTES], uint8_t symbols[LORA_DATA]);
