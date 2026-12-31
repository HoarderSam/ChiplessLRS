#ifndef HOTRC_WIFI_SDR_BACKEND_H
#define HOTRC_WIFI_SDR_BACKEND_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "hotrc_gfsk_demod.h"
#include "hotrc_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * WiFi-SDR GFSK Backend Adapter for hotrc_rx.
 *
 * Bridges a raw int8 IQ sample source (ESP-SDR ring_capture on ESP32-S3/C3,
 * a classic ESP32 PHY capture hook, or a replay buffer) to hotrc_rx via
 * `hotrc_rf_backend_t`.
 *
 * Usage:
 *   hotrc_wifi_sdr_ctx_t sdr;
 *   hotrc_rf_backend_t backend;
 *   hotrc_wifi_sdr_backend_init(&sdr, &backend, 4000000UL, 1000000UL);
 *   cfg.backend = &backend;
 *   hotrc_rx_init(&rx, &cfg);
 *
 *   // From your IQ capture ISR / DMA task:
 *   hotrc_wifi_sdr_feed_iq(&sdr, iq_buf, pair_count, now_ms);
 */

typedef int (*hotrc_wifi_sdr_retune_fn)(void *user_ctx, uint32_t frequency_mhz);

typedef struct {
    hotrc_gfsk_demod_t demod;
    uint8_t            current_channel;
    bool               has_packet;
    hotrc_raw_packet_t pending_pkt;
    uint32_t           sample_rate_hz;
    uint32_t           symbol_rate_bps;
    bool               initialized;
    void              *retune_ctx;
    hotrc_wifi_sdr_retune_fn retune;
} hotrc_wifi_sdr_ctx_t;

/**
 * Initialize the WiFi-SDR backend context and populate `out_backend`.
 * Defaults to HotRC DS600 V3 BIND SyncWord (0x12345678) and the HOTRC_V3_BIND_CHANNEL
 * software channel (0x1D / conditional 2431 MHz); RF validation is still pending.
 */
int hotrc_wifi_sdr_backend_init(hotrc_wifi_sdr_ctx_t *ctx,
                                hotrc_rf_backend_t *out_backend,
                                uint32_t sample_rate_hz,
                                uint32_t symbol_rate_bps);

/**
 * Override the ESP-SDR LO retune adapter (useful for host tests and other
 * ESP-SDR targets). The callback receives the absolute LO in MHz. If no
 * override is installed on ESP-IDF, the target's hotrc_esp_sdr_retune() hook
 * is used. The target adapter must serialize retuning with capture activity.
 * A missing retune adapter is an error, not a successful software-only channel
 * change.
 */
void hotrc_wifi_sdr_backend_set_retune(hotrc_wifi_sdr_ctx_t *ctx,
                                       hotrc_wifi_sdr_retune_fn retune,
                                       void *user_ctx);

/**
 * Switch the active 32-bit SyncWord (e.g. from BIND 0x12345678 to TX SyncWord).
 */
void hotrc_wifi_sdr_set_sync_word(hotrc_wifi_sdr_ctx_t *ctx, uint32_t sync_word);

/**
 * Feed interleaved int8 IQ pairs [I0, Q0, I1, Q1, ...] from the radio capture
 * into the GFSK demodulator. If a complete HotRC V3 frame is recovered, it is
 * queued for the next `hotrc_rx_poll()` call.
 *
 * Returns true if a new packet was queued.
 */
bool hotrc_wifi_sdr_feed_iq(hotrc_wifi_sdr_ctx_t *ctx,
                            const int8_t *iq,
                            size_t iq_pair_count,
                            uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* HOTRC_WIFI_SDR_BACKEND_H */
