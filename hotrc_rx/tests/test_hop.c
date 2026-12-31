#include <assert.h>
#include <stdint.h>
#include <stdio.h>

#include "hotrc_rx.h"
#include "hotrc_wifi_sdr_backend.h"

static uint32_t retuned_mhz[32];
static size_t retune_count;

static int record_retune(void *user_ctx, uint32_t frequency_mhz)
{
    (void)user_ctx;
    assert(retune_count < sizeof(retuned_mhz) / sizeof(retuned_mhz[0]));
    retuned_mhz[retune_count++] = frequency_mhz;
    return 0;
}

int main(void)
{
    const uint32_t interval = 5u;
    assert(hotrc_ds600_v3_protocol.configured);
    assert(hotrc_ds600_v3_protocol.hop_count == 12);
    assert(hotrc_ds600_v3_protocol.hop_interval_ms == interval);
    assert(hotrc_ds600_v3_protocol.hop_channels[0] == 0x09);
    assert(hotrc_ds600_v3_protocol.hop_channels[11] == 0x72);

    hotrc_wifi_sdr_ctx_t sdr;
    hotrc_rf_backend_t backend;
    assert(hotrc_wifi_sdr_backend_init(&sdr, &backend, 4000000UL, 1000000UL) == 0);
    hotrc_wifi_sdr_backend_set_retune(&sdr, record_retune, NULL);

    hotrc_rx_t rx;
    hotrc_rx_config_t cfg;
    hotrc_rx_default_config(&cfg);
    cfg.backend = &backend;
    cfg.protocol = hotrc_ds600_v3_protocol;
    assert(hotrc_rx_init(&rx, &cfg) == 0);

    /* The first poll tunes channel zero; later polls use absolute deadlines. */
    hotrc_rx_poll(&rx, 0);
    assert(retune_count == 1 && retuned_mhz[0] == 2411);
    hotrc_rx_poll(&rx, interval - 1u);
    assert(retune_count == 1);

    /* A received packet must not postpone the next scheduled retune. */
    const hotrc_raw_packet_t pkt = {
        .data = { 0x80, 0x38, 0x64, 0x22, 0x96, 0xB0, 0x84, 0x25, 0x2C, 0x01 },
        .len = HOTRC_V3_FRAME_LEN,
        .rssi_dbm = -60
    };
    assert(hotrc_rx_process_packet(&rx, &pkt, interval - 1u));
    sdr.pending_pkt = pkt;
    sdr.has_packet = true;
    assert(hotrc_rx_poll(&rx, interval));
    assert(retune_count == 2 && retuned_mhz[1] == 2471);
    hotrc_rx_poll(&rx, 2u * interval);
    assert(retune_count == 3 && retuned_mhz[2] == 2421);

    /* A delayed poll catches up to the current phase without accumulating drift. */
    hotrc_rx_poll(&rx, 4u * interval);
    assert(retune_count == 4 && retuned_mhz[3] == 2431);
    assert(rx.next_hop_ms == 5u * interval);

    hotrc_rx_deinit(&rx);

    /* The absolute deadline arithmetic also works across uint32_t wrap. */
    retune_count = 0;
    assert(hotrc_rx_init(&rx, &cfg) == 0);
    const uint32_t start = UINT32_MAX - (interval - 1u);
    hotrc_rx_poll(&rx, start);
    assert(retune_count == 1);
    hotrc_rx_poll(&rx, UINT32_MAX - 1u);
    assert(retune_count == 1);
    hotrc_rx_poll(&rx, 0);
    assert(retune_count == 2 && retuned_mhz[1] == 2471);
    hotrc_rx_deinit(&rx);

    /* Walk the complete saved H-register candidate table, then wrap to zero. */
    static const uint32_t expected_mhz[12] = {
        2411, 2471, 2421, 2481, 2431, 2491,
        2441, 2501, 2451, 2511, 2461, 2516
    };
    retune_count = 0;
    assert(hotrc_rx_init(&rx, &cfg) == 0);
    for (unsigned i = 0; i <= 12; i++) {
        hotrc_rx_poll(&rx, i * interval);
        assert(retune_count == i + 1u);
        assert(retuned_mhz[i] == expected_mhz[i % 12u]);
    }
    hotrc_rx_deinit(&rx);

    printf("hotrc_rx hop tests PASSED\n");
    return 0;
}
