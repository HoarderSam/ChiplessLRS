#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "hotrc_rx.h"

static void pack_frame(uint8_t magic, const uint16_t raw[HOTRC_CHANNEL_COUNT], hotrc_raw_packet_t *pkt)
{
    memset(pkt, 0, sizeof(*pkt));
    pkt->data[0] = magic;
    uint8_t *b = &pkt->data[1];
    b[0] = (uint8_t)(raw[0] & 0xFF);
    b[1] = (uint8_t)(((raw[0] >> 8) & 0x0F) | ((raw[1] & 0x0F) << 4));
    b[2] = (uint8_t)((raw[1] >> 4) & 0xFF);
    b[3] = (uint8_t)(raw[2] & 0xFF);
    b[4] = (uint8_t)(((raw[2] >> 8) & 0x0F) | ((raw[3] & 0x0F) << 4));
    b[5] = (uint8_t)((raw[3] >> 4) & 0xFF);
    b[6] = (uint8_t)(raw[4] & 0xFF);
    b[7] = (uint8_t)(((raw[4] >> 8) & 0x0F) | ((raw[5] & 0x0F) << 4));
    b[8] = (uint8_t)((raw[5] >> 4) & 0xFF);

    uint8_t chk = 0;
    for (int i = 0; i < 10; i++) {
        chk ^= pkt->data[i];
    }
    pkt->data[10] = chk;
    pkt->len = 11;
    pkt->rssi_dbm = -60;
}

static int g_cb_count = 0;
static hotrc_link_state_t g_last_state = HOTRC_STATE_INIT;

static void on_ch(const hotrc_channels_t *ch, void *ctx)
{
    (void)ch;
    (void)ctx;
    g_cb_count++;
}

static void on_st(hotrc_link_state_t st, void *ctx)
{
    (void)ctx;
    g_last_state = st;
}

int main(void)
{
    /* 1. Scaling checks */
    assert(hotrc_raw_to_us(0) == 500);
    assert(hotrc_raw_to_us(4095) == 2500);
    assert(hotrc_raw_to_us(2048) >= 1499 && hotrc_raw_to_us(2048) <= 1501);
    assert(hotrc_us_to_raw(500) == 0);
    assert(hotrc_us_to_raw(2500) == 4095);

    /* 2. Init & default state */
    hotrc_rx_t rx;
    hotrc_rx_config_t cfg;
    hotrc_rx_default_config(&cfg);
    cfg.failsafe_timeout_ms = 500;
    cfg.bind_timeout_ms = 2000;
    cfg.on_channels = on_ch;
    cfg.on_state = on_st;

    assert(hotrc_rx_init(&rx, &cfg) == 0);
    assert(hotrc_rx_get_state(&rx) == HOTRC_STATE_SEARCHING);
    assert(g_last_state == HOTRC_STATE_SEARCHING);
    assert(!hotrc_rx_is_linked(&rx));

    /* 3. BIND flow */
    hotrc_rx_start_bind(&rx, 100);
    assert(hotrc_rx_get_state(&rx) == HOTRC_STATE_BINDING);

    uint16_t vals[HOTRC_CHANNEL_COUNT] = { 0, 1024, 2048, 3072, 4095, 1500 };
    hotrc_raw_packet_t pkt;
    pack_frame(0xB5, vals, &pkt);
    assert(hotrc_rx_process_packet(&rx, &pkt, 150));
    assert(hotrc_rx_get_state(&rx) == HOTRC_STATE_LINKED);

    /* 4. Control packet decode */
    pack_frame(0xA5, vals, &pkt);
    assert(hotrc_rx_process_packet(&rx, &pkt, 200));
    assert(g_cb_count == 1);

    hotrc_channels_t ch;
    assert(hotrc_rx_get_channels(&rx, &ch));
    for (int i = 0; i < HOTRC_CHANNEL_COUNT; i++) {
        assert(ch.raw[i] == vals[i]);
    }
    assert(ch.pwm_us[0] == 500);
    assert(ch.pwm_us[4] == 2500);
    assert(ch.rssi_pct == 70);

    /* 5. Failsafe timeout */
    hotrc_rx_poll(&rx, 750);
    assert(hotrc_rx_get_state(&rx) == HOTRC_STATE_FAILSAFE);
    assert(!hotrc_rx_get_channels(&rx, &ch));
    assert(ch.raw[0] == HOTRC_RAW_CENTER);

    hotrc_rx_deinit(&rx);
    printf("hotrc_rx host tests PASSED\n");
    return 0;
}
