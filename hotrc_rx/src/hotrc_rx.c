#include "hotrc_rx.h"

#include <string.h>

/*
 * Candidate channel set recovered from the saved SPI H-register dump.
 * This is deliberately opt-in: the H-register order is not a validated
 * over-air hop order or direction. narrow_H directly observes all 12 nominal
 * carriers at approximately nominal -236 kHz, with same-channel visits at
 * 59.754 ms median; the related wide tx_only analysis estimates 4.926 ms
 * slots. The 5 ms interval is a candidate subdivision, not a validated RF
 * dwell or transmitter synchronization claim.
 */
const hotrc_protocol_config_t hotrc_ds600_v3_protocol = {
    .configured = true,
    .hop_count = HOTRC_V3_HOP_COUNT,
    .hop_channels = {
        0x09, 0x45, 0x13, 0x4F, 0x1D, 0x59,
        0x27, 0x63, 0x31, 0x6D, 0x3B, 0x72
    },
    .hop_interval_ms = HOTRC_V3_HOP_INTERVAL_MS
};

static void set_state(hotrc_rx_t *rx, hotrc_link_state_t next)
{
    if (rx->state == next) {
        return;
    }
    rx->state = next;
    if (rx->cfg.on_state) {
        rx->cfg.on_state(next, rx->cfg.cb_user_ctx);
    }
}

static void apply_failsafe(hotrc_rx_t *rx)
{
    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        uint16_t raw = rx->cfg.failsafe_raw[i];
        if (raw > HOTRC_RAW_MAX) {
            raw = HOTRC_RAW_MAX;
        }
        rx->channels.raw[i] = raw;
        rx->channels.pwm_us[i] = hotrc_raw_to_us(raw);
    }
    rx->channels.rssi_pct = 0;
    rx->channels.valid = false;
}

static uint8_t rssi_dbm_to_pct(int8_t dbm)
{
    if (dbm >= -45) {
        return 100;
    }
    if (dbm <= -95) {
        return 0;
    }
    return (uint8_t)((dbm + 95) * 2);
}

/**
 * Decode a 10-byte HotRC DS600 V3 (LT89xx FIFO) control frame.
 *
 * Recovered from F-06A SPI capture (CPHA=1, 200 Hz, FIFO len = 0x0A):
 *   byte[0]:    0x80 (control frame header)
 *   byte[1..9]: 6 x 12-bit channels packed little-endian (72 bits)
 *
 * Example captured neutral frame:
 *   80 38 64 22 96 B0 84 25 2C 01
 */
static bool decode_hotrc_v3_frame(const hotrc_raw_packet_t *pkt,
                                  bool *is_bind,
                                  uint16_t out_raw[HOTRC_CHANNEL_COUNT])
{
    if (pkt->len < HOTRC_V3_FRAME_LEN) {
        return false;
    }

    uint8_t header = pkt->data[0];
    if (header == 0xB5) {
        *is_bind = true;
        return true;
    }
    if (header != HOTRC_V3_HEADER_CTRL) {
        return false;
    }

    *is_bind = false;

    const uint8_t *b = &pkt->data[1];
    out_raw[0] = (uint16_t)(b[0] | ((b[1] & 0x0F) << 8));
    out_raw[1] = (uint16_t)(((b[1] >> 4) & 0x0F) | (b[2] << 4));
    out_raw[2] = (uint16_t)(b[3] | ((b[4] & 0x0F) << 8));
    out_raw[3] = (uint16_t)(((b[4] >> 4) & 0x0F) | (b[5] << 4));
    out_raw[4] = (uint16_t)(b[6] | ((b[7] & 0x0F) << 8));
    out_raw[5] = (uint16_t)(((b[7] >> 4) & 0x0F) | (b[8] << 4));

    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        if (out_raw[i] > HOTRC_RAW_MAX) {
            out_raw[i] = HOTRC_RAW_MAX;
        }
    }
    return true;
}

uint16_t hotrc_raw_to_us(uint16_t raw)
{
    if (raw > HOTRC_RAW_MAX) {
        raw = HOTRC_RAW_MAX;
    }
    uint32_t span = (uint32_t)(HOTRC_PWM_MAX_US - HOTRC_PWM_MIN_US);
    return (uint16_t)(HOTRC_PWM_MIN_US + ((uint32_t)raw * span + (HOTRC_RAW_MAX / 2)) / HOTRC_RAW_MAX);
}

uint16_t hotrc_us_to_raw(uint16_t us)
{
    if (us <= HOTRC_PWM_MIN_US) {
        return HOTRC_RAW_MIN;
    }
    if (us >= HOTRC_PWM_MAX_US) {
        return HOTRC_RAW_MAX;
    }
    uint32_t span = (uint32_t)(HOTRC_PWM_MAX_US - HOTRC_PWM_MIN_US);
    return (uint16_t)(((uint32_t)(us - HOTRC_PWM_MIN_US) * HOTRC_RAW_MAX + (span / 2)) / span);
}

void hotrc_rx_default_config(hotrc_rx_config_t *cfg)
{
    if (!cfg) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    /* Keep RF hopping opt-in; assign hotrc_ds600_v3_protocol explicitly. */
    cfg->bind_gpio = HOTRC_DEFAULT_BIND_GPIO;
    cfg->failsafe_timeout_ms = HOTRC_DEFAULT_FAILSAFE_MS;
    cfg->bind_timeout_ms = HOTRC_DEFAULT_BIND_TIMEOUT_MS;
    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        cfg->failsafe_raw[i] = HOTRC_RAW_CENTER;
    }
}

int hotrc_rx_init(hotrc_rx_t *rx, const hotrc_rx_config_t *cfg)
{
    if (!rx || !cfg) {
        return -1;
    }
    memset(rx, 0, sizeof(*rx));
    rx->cfg = *cfg;
    rx->state = HOTRC_STATE_INIT;
    apply_failsafe(rx);

    if (rx->cfg.backend && rx->cfg.backend->init) {
        int rc = rx->cfg.backend->init(rx->cfg.backend->user_ctx, &rx->cfg.protocol);
        if (rc != 0) {
            return rc;
        }
    }

    rx->initialized = true;
    set_state(rx, HOTRC_STATE_SEARCHING);
    return 0;
}

void hotrc_rx_deinit(hotrc_rx_t *rx)
{
    if (!rx || !rx->initialized) {
        return;
    }
    if (rx->cfg.backend && rx->cfg.backend->deinit) {
        rx->cfg.backend->deinit(rx->cfg.backend->user_ctx);
    }
    rx->initialized = false;
    rx->state = HOTRC_STATE_INIT;
}

void hotrc_rx_start_bind(hotrc_rx_t *rx, uint32_t now_ms)
{
    if (!rx || !rx->initialized) {
        return;
    }
    rx->bind_start_ms = now_ms;
    set_state(rx, HOTRC_STATE_BINDING);
}

void hotrc_rx_cancel_bind(hotrc_rx_t *rx)
{
    if (!rx || !rx->initialized) {
        return;
    }
    if (rx->state == HOTRC_STATE_BINDING) {
        set_state(rx, HOTRC_STATE_SEARCHING);
    }
}

bool hotrc_rx_process_packet(hotrc_rx_t *rx, const hotrc_raw_packet_t *pkt, uint32_t now_ms)
{
    if (!rx || !rx->initialized || !pkt) {
        return false;
    }

    bool is_bind = false;
    uint16_t raw[HOTRC_CHANNEL_COUNT];
    if (!decode_hotrc_v3_frame(pkt, &is_bind, raw)) {
        return false;
    }

    if (is_bind) {
        if (rx->state == HOTRC_STATE_BINDING) {
            /* Bind accepted — transition to searching/linked on next control frame */
            rx->last_rx_ms = now_ms;
            rx->packet_count++;
            set_state(rx, HOTRC_STATE_LINKED);
            return true;
        }
        return false;
    }

    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        rx->channels.raw[i] = raw[i];
        rx->channels.pwm_us[i] = hotrc_raw_to_us(raw[i]);
    }
    rx->channels.timestamp_ms = now_ms;
    rx->channels.rssi_pct = rssi_dbm_to_pct(pkt->rssi_dbm);
    rx->channels.valid = true;

    rx->last_rx_ms = now_ms;
    rx->packet_count++;

    set_state(rx, HOTRC_STATE_LINKED);

    if (rx->cfg.on_channels) {
        rx->cfg.on_channels(&rx->channels, rx->cfg.cb_user_ctx);
    }
    return true;
}

/*
 * Service the receiver-side hop schedule independently of packet reception.
 * Packet arrival must not reset this schedule: a packet timestamp describes
 * reception, not a validated transmitter hop boundary. Deadlines are absolute
 * so a late poll does not accumulate one-interval-per-poll timing drift.
 */
static void service_hop(hotrc_rx_t *rx, uint32_t now_ms)
{
    const hotrc_protocol_config_t *proto = &rx->cfg.protocol;
    if (rx->state == HOTRC_STATE_BINDING ||
        !proto->configured || proto->hop_count == 0 ||
        proto->hop_count > HOTRC_MAX_HOP_CHANNELS ||
        proto->hop_interval_ms == 0 ||
        !rx->cfg.backend || !rx->cfg.backend->set_channel) {
        return;
    }

    const uint32_t interval = proto->hop_interval_ms;
    if (!rx->hop_started) {
        /* Force the first attempt even when now_ms is near uint32_t wrap. */
        rx->hop_started = true;
        rx->hop_idx = 0;
        rx->next_hop_ms = now_ms;
    }

    if ((int32_t)(now_ms - rx->next_hop_ms) < 0) {
        return;
    }

    /* Include every elapsed interval when a poll was delayed. */
    const uint32_t steps = (now_ms - rx->next_hop_ms) / interval + 1u;
    const uint32_t offset = (steps - 1u) % proto->hop_count;
    const uint8_t selected =
        (uint8_t)((rx->hop_idx + offset) % proto->hop_count);

    if (rx->cfg.backend->set_channel(rx->cfg.backend->user_ctx,
                                     proto->hop_channels[selected]) != 0) {
        /* Retry the same channel at the next interval; do not skip it. */
        rx->hop_idx = selected;
        rx->next_hop_ms = now_ms + interval;
        return;
    }

    rx->hop_idx = (uint8_t)((selected + 1u) % proto->hop_count);
    rx->last_hop_ms = now_ms;
    rx->next_hop_ms += steps * interval;
}

bool hotrc_rx_poll(hotrc_rx_t *rx, uint32_t now_ms)
{
    if (!rx || !rx->initialized) {
        return false;
    }

    bool got_frame = false;

    if (rx->cfg.backend && rx->cfg.backend->poll_packet) {
        hotrc_raw_packet_t pkt;
        while (rx->cfg.backend->poll_packet(rx->cfg.backend->user_ctx, &pkt, now_ms)) {
            if (hotrc_rx_process_packet(rx, &pkt, now_ms)) {
                got_frame = true;
            }
        }
    }

    if (rx->state == HOTRC_STATE_BINDING) {
        if (rx->cfg.bind_timeout_ms > 0 &&
            (now_ms - rx->bind_start_ms) >= rx->cfg.bind_timeout_ms) {
            set_state(rx, HOTRC_STATE_SEARCHING);
        }
        return got_frame;
    }

    if (rx->state == HOTRC_STATE_LINKED) {
        if (rx->cfg.failsafe_timeout_ms > 0 &&
            (now_ms - rx->last_rx_ms) >= rx->cfg.failsafe_timeout_ms) {
            apply_failsafe(rx);
            set_state(rx, HOTRC_STATE_FAILSAFE);
        }
    }

    service_hop(rx, now_ms);

    return got_frame;
}

bool hotrc_rx_get_channels(const hotrc_rx_t *rx, hotrc_channels_t *out)
{
    if (!rx || !out) {
        return false;
    }
    *out = rx->channels;
    return rx->channels.valid;
}

hotrc_link_state_t hotrc_rx_get_state(const hotrc_rx_t *rx)
{
    return rx ? rx->state : HOTRC_STATE_INIT;
}

bool hotrc_rx_is_linked(const hotrc_rx_t *rx)
{
    return rx && rx->state == HOTRC_STATE_LINKED;
}

const char *hotrc_state_name(hotrc_link_state_t state)
{
    switch (state) {
        case HOTRC_STATE_INIT:      return "INIT";
        case HOTRC_STATE_SEARCHING: return "SEARCHING";
        case HOTRC_STATE_BINDING:   return "BINDING";
        case HOTRC_STATE_LINKED:    return "LINKED";
        case HOTRC_STATE_FAILSAFE:  return "FAILSAFE";
        default:                    return "UNKNOWN";
    }
}
