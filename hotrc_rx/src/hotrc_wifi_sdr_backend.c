#include "hotrc_wifi_sdr_backend.h"

#include <string.h>

static int sdr_backend_init(void *user_ctx, const hotrc_protocol_config_t *proto)
{
    hotrc_wifi_sdr_ctx_t *ctx = (hotrc_wifi_sdr_ctx_t *)user_ctx;
    if (!ctx) {
        return -1;
    }

    hotrc_gfsk_cfg_t gcfg;
    hotrc_gfsk_default_cfg(&gcfg);
    if (ctx->sample_rate_hz > 0) {
        gcfg.sample_rate_hz = ctx->sample_rate_hz;
    }
    if (ctx->symbol_rate_bps > 0) {
        gcfg.symbol_rate_bps = ctx->symbol_rate_bps;
    }
    if (proto && proto->configured && proto->symbol_rate_bps > 0) {
        gcfg.symbol_rate_bps = proto->symbol_rate_bps;
    }

    ctx->current_channel = HOTRC_V3_BIND_CHANNEL;
    ctx->has_packet = false;
    ctx->initialized = true;
    return hotrc_gfsk_init(&ctx->demod, &gcfg);
}

static int sdr_backend_set_channel(void *user_ctx, uint8_t rf_channel)
{
    hotrc_wifi_sdr_ctx_t *ctx = (hotrc_wifi_sdr_ctx_t *)user_ctx;
    if (!ctx) {
        return -1;
    }
    ctx->current_channel = rf_channel;
    ctx->demod.rf_channel = rf_channel;
    /* Hardware LO retune hook goes here when integrated with ESP-SDR PHY driver. */
    return 0;
}

static bool sdr_backend_poll_packet(void *user_ctx, hotrc_raw_packet_t *out_pkt, uint32_t now_ms)
{
    (void)now_ms;
    hotrc_wifi_sdr_ctx_t *ctx = (hotrc_wifi_sdr_ctx_t *)user_ctx;
    if (!ctx || !ctx->has_packet) {
        return false;
    }
    if (out_pkt) {
        *out_pkt = ctx->pending_pkt;
    }
    ctx->has_packet = false;
    return true;
}

static void sdr_backend_deinit(void *user_ctx)
{
    hotrc_wifi_sdr_ctx_t *ctx = (hotrc_wifi_sdr_ctx_t *)user_ctx;
    if (!ctx) {
        return;
    }
    ctx->has_packet = false;
    ctx->initialized = false;
}

int hotrc_wifi_sdr_backend_init(hotrc_wifi_sdr_ctx_t *ctx,
                                hotrc_rf_backend_t *out_backend,
                                uint32_t sample_rate_hz,
                                uint32_t symbol_rate_bps)
{
    if (!ctx || !out_backend) {
        return -1;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->sample_rate_hz = sample_rate_hz;
    ctx->symbol_rate_bps = symbol_rate_bps;

    memset(out_backend, 0, sizeof(*out_backend));
    out_backend->name        = "wifi_sdr_gfsk";
    out_backend->user_ctx    = ctx;
    out_backend->init        = sdr_backend_init;
    out_backend->set_channel = sdr_backend_set_channel;
    out_backend->poll_packet = sdr_backend_poll_packet;
    out_backend->deinit      = sdr_backend_deinit;
    return 0;
}

void hotrc_wifi_sdr_set_sync_word(hotrc_wifi_sdr_ctx_t *ctx, uint32_t sync_word)
{
    if (!ctx) {
        return;
    }
    hotrc_gfsk_set_sync_word(&ctx->demod, sync_word);
}

bool hotrc_wifi_sdr_feed_iq(hotrc_wifi_sdr_ctx_t *ctx,
                            const int8_t *iq,
                            size_t iq_pair_count,
                            uint32_t now_ms)
{
    if (!ctx || !ctx->initialized || !iq || iq_pair_count == 0) {
        return false;
    }
    hotrc_raw_packet_t pkt;
    if (hotrc_gfsk_feed_iq(&ctx->demod, iq, iq_pair_count, now_ms, &pkt)) {
        ctx->pending_pkt = pkt;
        ctx->has_packet = true;
        return true;
    }
    return false;
}
