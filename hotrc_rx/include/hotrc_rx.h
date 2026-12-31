#ifndef HOTRC_RX_H
#define HOTRC_RX_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * HotRC DS600 V3 (F-06A) Chipless RC Receiver Library
 *
 * Designed to run on bare classic ESP32 (WROOM/WROVER) with a pluggable
 * RF backend (WiFi-SDR GFSK demodulator, nRF24/XN297, or mock/replay).
 *
 * NOTE: The HotRC DS600 V3 proprietary RF protocol constants (preamble/address,
 * CRC, channel packing) must be populated in `hotrc_protocol_config_t` after
 * Phase 0 reverse engineering of the F-06A. The DS600 hop table supplied here
 * is an experimental candidate from the offline SPI/spectral review, not a
 * validated over-air FHSS sequence or dwell-time measurement.
 * See `tools/hotrc_re/RE_GUIDE.md`.
 */

#define HOTRC_CHANNEL_COUNT      6
#define HOTRC_RAW_MIN            0
#define HOTRC_RAW_MAX            4095
#define HOTRC_RAW_CENTER         2048

#define HOTRC_PWM_MIN_US         500
#define HOTRC_PWM_MAX_US         2500
#define HOTRC_PWM_CENTER_US      1500

#define HOTRC_MAX_PACKET_LEN     32
#define HOTRC_MAX_HOP_CHANNELS   16
#define HOTRC_MAX_ADDR_LEN       5

#ifndef HOTRC_DEFAULT_BIND_GPIO
#if defined(CONFIG_IDF_TARGET_ESP32C3) || defined(ARDUINO_ESP32C3_DEV) || defined(CONFIG_IDF_TARGET_ESP32C2)
#define HOTRC_DEFAULT_BIND_GPIO       9      /* ESP32-C3/C2 BOOT button */
#else
#define HOTRC_DEFAULT_BIND_GPIO       0      /* ESP32 / ESP32-S3 BOOT button */
#endif
#endif
#define HOTRC_DEFAULT_FAILSAFE_MS     1000
#define HOTRC_DEFAULT_BIND_TIMEOUT_MS 15000

/* Recovered from HotRC DS600 V3 (F-06A, LT89xx 12MHz, SPI Mode 1 / CPHA=1) */
#define HOTRC_V3_FRAME_LEN            10
#define HOTRC_V3_HEADER_CTRL          0x80
#define HOTRC_V3_BIND_CHANNEL         0x1D   /* 2402 + 29 = 2431 MHz; RF validation pending */
#define HOTRC_V3_CHANNEL_BASE_MHZ     2402u  /* Nominal LO: 2402 + channel MHz */
#define HOTRC_V3_HOP_COUNT            12u
/* narrow_H: same-channel visits are 59.754 ms median. If one visit is a
 * full 12-channel cycle, the slot is 4.980 ms; 5 ms remains a candidate,
 * not a validated over-air dwell or hop order. */
#define HOTRC_V3_HOP_INTERVAL_MS      5u
#define HOTRC_V3_BIND_SYNC_HIGH       0x1234 /* LT89xx reg 0x27 */
#define HOTRC_V3_BIND_SYNC_LOW        0x5678 /* LT89xx reg 0x24 */
#define HOTRC_V3_FRAME_INTERVAL_MS    5      /* 200 Hz */

typedef enum {
    HOTRC_STATE_INIT = 0,
    HOTRC_STATE_SEARCHING,
    HOTRC_STATE_BINDING,
    HOTRC_STATE_LINKED,
    HOTRC_STATE_FAILSAFE
} hotrc_link_state_t;

typedef struct {
    uint16_t raw[HOTRC_CHANNEL_COUNT];     /* 12-bit value: 0..4095 */
    uint16_t pwm_us[HOTRC_CHANNEL_COUNT];  /* Pulse width: 500..2500 us */
    uint32_t timestamp_ms;                 /* Last valid packet time */
    uint8_t  rssi_pct;                     /* Estimated link quality 0..100 */
    bool     valid;                        /* True if data is from live link */
} hotrc_channels_t;

/**
 * Protocol parameters recovered from Phase 0 reverse engineering (F-06A).
 * `configured` enables the hop path when the candidate hop fields are present;
 * it does not by itself validate the complete over-air protocol.
 */
typedef struct {
    bool     configured;                           /* Hop/protocol fields populated; not RF validation */
    uint32_t symbol_rate_bps;                      /* e.g. 250000 / 1000000 */
    uint32_t deviation_hz;                         /* GFSK frequency deviation */
    uint8_t  packet_len;                           /* Bytes per payload */
    uint8_t  addr_len;                             /* 3..5 bytes */
    uint8_t  bind_addr[HOTRC_MAX_ADDR_LEN];        /* Address used during BIND */
    uint8_t  hop_count;                            /* Number of candidate FHSS channels */
    uint8_t  hop_channels[HOTRC_MAX_HOP_CHANNELS]; /* SPI channels; nominal LO = 2402 + channel MHz */
    uint16_t crc_poly;                             /* e.g. 0x1021 (CCITT) */
    uint16_t crc_init;                             /* e.g. 0xFFFF */
    uint8_t  scramble_seed;                        /* e.g. 0x71 for XN297-like */
    uint16_t hop_interval_ms;                      /* Candidate receiver hop interval (ms) */
} hotrc_protocol_config_t;

/**
 * Experimental DS600 hop configuration from the saved SPI table.
 *
 * The table is in SPI H-register order. It is not a validated TX hop order.
 * narrow_H directly observes all 12 nominal carriers at approximately nominal
 * -236 kHz and same-channel visits at 59.754 ms median. The related wide
 * tx_only analysis estimates 4.926 ms slots. The 5 ms interval is therefore
 * a candidate subdivision, not a validated RF dwell.
 * Assign this to hotrc_rx_config_t.protocol explicitly to enable the candidate
 * hopping path. The default configuration remains unconfigured/disabled.
 */
extern const hotrc_protocol_config_t hotrc_ds600_v3_protocol;

/**
 * Raw RF packet passed from a backend to the HotRC decoder.
 */
typedef struct {
    uint8_t  data[HOTRC_MAX_PACKET_LEN];
    uint8_t  len;
    uint8_t  rf_channel;
    int8_t   rssi_dbm;
    uint32_t rx_time_ms;
} hotrc_raw_packet_t;

/**
 * Pluggable RF front-end interface.
 * Implement this to connect:
 *  - ESP32 WiFi radio SDR + GFSK demodulator (chipless)
 *  - nRF24L01 / XN297 SPI transceiver
 *  - Replay / mock source for host tests and examples
 */
typedef struct {
    const char *name;
    void       *user_ctx;
    int  (*init)(void *user_ctx, const hotrc_protocol_config_t *proto);
    int  (*set_channel)(void *user_ctx, uint8_t rf_channel);
    bool (*poll_packet)(void *user_ctx, hotrc_raw_packet_t *out_pkt, uint32_t now_ms);
    void (*deinit)(void *user_ctx);
} hotrc_rf_backend_t;

typedef void (*hotrc_channels_cb_t)(const hotrc_channels_t *ch, void *user_ctx);
typedef void (*hotrc_state_cb_t)(hotrc_link_state_t state, void *user_ctx);

typedef struct {
    int                     bind_gpio;
    uint32_t                failsafe_timeout_ms;
    uint32_t                bind_timeout_ms;
    uint16_t                failsafe_raw[HOTRC_CHANNEL_COUNT];
    hotrc_protocol_config_t protocol;
    const hotrc_rf_backend_t *backend;
    hotrc_channels_cb_t     on_channels;
    hotrc_state_cb_t        on_state;
    void                   *cb_user_ctx;
} hotrc_rx_config_t;

typedef struct {
    hotrc_rx_config_t  cfg;
    hotrc_link_state_t state;
    hotrc_channels_t   channels;
    uint32_t           bind_start_ms;
    uint32_t           last_rx_ms;
    uint32_t           last_hop_ms;   /* Actual successful LO retune time */
    uint32_t           next_hop_ms;   /* Absolute next scheduled retune deadline */
    uint8_t            hop_idx;       /* Channel index for the next scheduled retune */
    uint32_t           packet_count;
    bool               hop_started;
    bool               initialized;
} hotrc_rx_t;

/** Convert 12-bit HotRC raw value (0..4095) to PWM pulse width (500..2500 us). */
uint16_t hotrc_raw_to_us(uint16_t raw);

/** Convert PWM pulse width (500..2500 us) to 12-bit HotRC raw value (0..4095). */
uint16_t hotrc_us_to_raw(uint16_t us);

/** Populate config struct with safe defaults. */
void hotrc_rx_default_config(hotrc_rx_config_t *cfg);

/** Initialize receiver instance. Returns 0 on success, negative on error. */
int hotrc_rx_init(hotrc_rx_t *rx, const hotrc_rx_config_t *cfg);

/** Deinitialize receiver and release backend resources. */
void hotrc_rx_deinit(hotrc_rx_t *rx);

/** Enter BIND mode (called e.g. on BOOT button press at runtime). */
void hotrc_rx_start_bind(hotrc_rx_t *rx, uint32_t now_ms);

/** Cancel BIND mode and return to searching. */
void hotrc_rx_cancel_bind(hotrc_rx_t *rx);

/**
 * Poll receiver state machine. Call frequently from main loop or FreeRTOS task.
 * now_ms must be monotonic. For RF-aligned captures use the capture timestamp;
 * packet arrival alone is not a validated transmitter hop boundary.
 * Returns true if new valid channel data was decoded on this call.
 */
bool hotrc_rx_poll(hotrc_rx_t *rx, uint32_t now_ms);

/** Copy the latest channel snapshot. */
bool hotrc_rx_get_channels(const hotrc_rx_t *rx, hotrc_channels_t *out);

/** Get current link state. */
hotrc_link_state_t hotrc_rx_get_state(const hotrc_rx_t *rx);

/** True if link is currently active (HOTRC_STATE_LINKED). */
bool hotrc_rx_is_linked(const hotrc_rx_t *rx);

/** Human-readable name for a link state. */
const char *hotrc_state_name(hotrc_link_state_t state);

/**
 * Helper to inject/decode a single raw packet (also used by host tests).
 * Returns true if packet was accepted and decoded into `rx->channels`.
 */
bool hotrc_rx_process_packet(hotrc_rx_t *rx, const hotrc_raw_packet_t *pkt, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* HOTRC_RX_H */
