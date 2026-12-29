/* ELRSHOP for the ESP32-C3: follow an ExpressLRS 3.x transmitter at 250 Hz. Included by
 * receiver.c. The commands, replies and automatic start are those of the ESP32-S3
 * (elrs_follow.h), except that only SF6 is supported. The channels go to a flight controller
 * as CRSF (elrs_output.h).
 *
 * One 160 MHz core does everything, so a packet is not recorded whole: 2 ms from the downchirps
 * to the end of the data are enough once its time is known.
 *
 * In the slots that the transmitter leaves free it answers with the link statistics (telemetry):
 *
 *   ELRSTLM?      ELRSTLM ON or ELRSTLM OFF
 *   ELRSTLM ON    answer, the default. Kept in flash, as is
 *   ELRSTLM OFF   only receive */
#include "elrs_link.h"
#include "elrs_uid.h"
#include "elrs_output.h"
#include "lora_c3.h"
#include "lora_tx.h"
#include "driver/gpio.h"
#include "hal/wdt_hal.h"
#include "soc/rtc.h"

#define FOLLOW_SLOT_US   4000
#define FOLLOW_HOP       4u
#define FOLLOW_SKIP_US   1330 /* from the start of a packet to the start of its capture */
#define FOLLOW_PAIRS     31900u
#define FOLLOW_LOOK      5100u /* 4 symbols */
#define FOLLOW_SETTLE_US 250
#define FOLLOW_HOLD_US   5000000 /* keep hopping this long without a packet */
#define FOLLOW_TRIAL     20u     /* packets that confirm a new lock. Before that, */
#define FOLLOW_TRIAL_US  200000  /* give up sooner: an alias 16 MHz away can look right once. */
#define FOLLOW_TLM_EARLY 200     /* us. The transmitter listens from the end of its last packet. */
#define FOLLOW_TLM_READY 150     /* us from receiving to sending, without the tuning */
#define FOLLOW_TLM_APART 16u     /* slots between answers: each one costs a control packet */
#define FOLLOW_TLM_FRESH 1000000 /* us. Answer only while packets arrive. */
/* Signal strength for lora_packet_t.level 0, in dBm. 100 mW at 1 m gave -4 dB there and would be
 * about -20 dBm between perfect antennas. 10 dB less are reported, to err on the weak side. */
#define FOLLOW_TLM_ZERO  (-26)
/* A transmitter with dynamic power turns itself down from 9.5 dB on at 250 Hz. Interference can
 * cost packets while the others look clean, so more than this is never reported. */
#define FOLLOW_TLM_SNR   8
#define FOLLOW_TLM_MEAN  32      /* packets */
#define FOLLOW_QUEUE     4096u
#define FOLLOW_DARK      25u
#define FOLLOW_HUNG_MS   2000u
/* A packet's carrier and its timing come from one crystal, and so do the LO and the clock here.
 * The carrier offset therefore gives the clock difference: 1/256 bin is 0.0203 ppm at 2442 MHz,
 * which moves a slot by 0.0169 time units. Without this the 16 ppm of a tested board lose the
 * packets after half a second of dropout. */
#define FOLLOW_DRIFT     17      /* time units * 1024 per slot and 1/256 bin */
/* User LED of the common ESP32-C3 SuperMini boards, lit when low. The XIAO has none. */
#define FOLLOW_LED_GPIO  8

typedef struct {
    const uint8_t *uid;
    unsigned denominator;
    uint8_t sequence[ELRS_HOPS];
    char queue[FOLLOW_QUEUE];
    unsigned head, tail;
    bool automatic, led_ours, midline, hybrid;
    bool counted; /* the whole nonce is known, not only its place in the dwell */
    wdt_hal_context_t watchdog;
    int64_t t; /* start of the packet with this nonce, in LORA_US */
    int32_t cfo, drift; /* drift: part of a time unit left over, 1/1024 */
    uint8_t nonce, index, channel;
    bool telemetry, answer; /* answer: this slot is for sending */
    unsigned unanswered;    /* slots since the last answer */
    uint8_t history[100], history_at, quality; /* which of the last captures held a packet */
    int64_t heard_us;
    int32_t level, share; /* running means of lora_packet_t.level and .quality, times 256 */
    unsigned retune_us, startup_us;
    unsigned slots, tried, valid, failed, locks, retune_max, startup_max, capture_us, decode_us, answers;
    int64_t acquire_us, busy_us, track_us;
} follow_t;
static follow_t follow;

static void follow_pump(follow_t *f) {
    unsigned at = f->tail % FOLLOW_QUEUE, n = f->head - f->tail;
    if (n > FOLLOW_QUEUE - at) n = FOLLOW_QUEUE - at;
    if (n > 63) n = 63; /* never a full packet, which would need an empty one after it */
    if (n) n = burst_serial_try_send(f->queue + at, n);
    if (n) f->midline = f->queue[at + n - 1] != '\n';
    f->tail += n;
}
static void follow_led(const follow_t *f, bool on) {
    if (f->led_ours) gpio_set_level(FOLLOW_LED_GPIO, !on);
}
static void follow_watchdog(follow_t *f, bool on) {
    wdt_hal_init(&f->watchdog, WDT_RWDT, 0, false);
    wdt_hal_write_protect_disable(&f->watchdog);
    if (on) {
        wdt_hal_config_stage(&f->watchdog, WDT_STAGE0, rtc_clk_slow_freq_get_hz() / 1000 * FOLLOW_HUNG_MS,
                             WDT_STAGE_ACTION_RESET_SYSTEM);
        wdt_hal_enable(&f->watchdog);
    } else
        wdt_hal_disable(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
static void follow_feed(follow_t *f) {
    wdt_hal_write_protect_disable(&f->watchdog);
    wdt_hal_feed(&f->watchdog);
    wdt_hal_write_protect_enable(&f->watchdog);
}
/* Telemetry ratio and switch mode, from a sync packet. */
static void follow_settings(follow_t *f, const uint8_t *d) {
    unsigned ratio = d[3] >> 1 & 7; /* 0 off, 1 is 1:128, 7 is 1:2 */
    f->denominator = ratio ? 1u << (8 - ratio) : 1;
    f->hybrid = d[3] & 1;
}
/* Has the host asked to stop? An automatic run leaves the input to the command parser. */
static bool follow_stop(const follow_t *f) {
    return f->automatic ? burst_serial_waiting() : burst_serial_stop_requested();
}
static void follow_line(follow_t *f, const char *s, unsigned n) {
    if (FOLLOW_QUEUE - (f->head - f->tail) < n + 1) { /* the host is not reading */
        if (!f->automatic) return;
        f->tail = f->head; /* keep the newest, for a host that connects later */
        if (f->midline) f->queue[f->head++ % FOLLOW_QUEUE] = '\n';
    }
    while (n--) f->queue[f->head++ % FOLLOW_QUEUE] = *s++;
}

/* Moves the receiver without the 20 ms calibration. The LO is 4 MHz below the channel. */
static void follow_tune(follow_t *f, unsigned channel) {
    if (channel == f->channel) return;
    const int64_t begin = esp_timer_get_time();
    f->channel = (uint8_t)channel;
    phy_set_freq(2396 + channel, 400);
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    esp_rom_delay_us(FOLLOW_SETTLE_US);
    const unsigned us = (unsigned)(esp_timer_get_time() - begin);
    if (us > f->retune_max) f->retune_max = us;
    if (us < 3000) f->retune_us = (7 * f->retune_us + us + 4) / 8;
}

/* Even counts of the telemetry ratio are the receiver's turn. */
static bool follow_silent(const follow_t *f, uint8_t nonce) {
    return f->denominator > 1 && nonce % f->denominator == 0;
}

/* Advance to the next packet that can still be reached. Returns when its capture must begin, or
 * with f->answer set when to send. */
static int64_t follow_next(follow_t *f) {
    const int64_t now = esp_timer_get_time();
    for (;;) {
        f->nonce++;
        f->drift -= f->cfo * FOLLOW_DRIFT;
        f->t += FOLLOW_SLOT_US * LORA_US + (f->drift >> 10);
        f->drift &= 1023;
        if (f->nonce % FOLLOW_HOP == 0) f->index = (f->index + 1) % ELRS_HOPS;
        f->unanswered++;
        const bool due = f->telemetry && f->counted && f->unanswered >= FOLLOW_TLM_APART &&
                         now - f->heard_us < FOLLOW_TLM_FRESH;
        if (follow_silent(f, f->nonce)) {
            const int64_t when = f->t / LORA_US - FOLLOW_TLM_EARLY;
            if (!due || when - FOLLOW_TLM_READY - f->retune_us < now) continue;
            f->answer = true;
            return when;
        }
        f->slots++;
        if (due && follow_silent(f, (uint8_t)(f->nonce + 1))) continue; /* no time for both */
        const int64_t when = f->t / LORA_US + FOLLOW_SKIP_US - f->startup_us;
        if (when - (f->sequence[f->index] != f->channel ? f->retune_us + 50 : 20) > now) return when;
    }
}

/* Receive the packet expected at f->t on the tuned channel. Returns -1, or its slot as elrs_check. */
static int follow_receive(follow_t *f, int64_t when, lora_packet_t *p) {
    capture_t c;
    do follow_pump(f);
    while (esp_timer_get_time() < when);
    const int64_t begin = esp_timer_get_time();
    capture_run(FOLLOW_PAIRS, &c);
    const int64_t done = esp_timer_get_time();
    f->tried++;
    const unsigned startup = (unsigned)(c.start_us - begin);
    if (startup > f->startup_max) f->startup_max = startup;
    if (startup < 300) f->startup_us = (7 * f->startup_us + startup + 4) / 8;
    if (done - begin > f->capture_us) f->capture_us = (unsigned)(done - begin);
    int slot = -1;
    if (c.pairs) {
        *p = (lora_packet_t){.start = (int32_t)(f->t - c.start_us * LORA_US), .cfo = f->cfo};
        if (lora_track(CAPTURE_IQ, c.pairs, p) && !p->failed) slot = elrs_check(p->data, f->uid, FOLLOW_HOP);
    } else
        f->failed++;
    /* RC packets are keyed with their place in the dwell, sync packets carry the counter. */
    if (slot > 0 && (unsigned)slot - 1 != f->nonce % FOLLOW_HOP) slot = -1;
    if (slot == 0 && (p->data[0] & 3) == 2) {
        if (p->data[1] != f->index || (p->data[2] ^ f->nonce) & (f->counted ? 255 : FOLLOW_HOP - 1))
            slot = -1;
        else {
            follow_settings(f, p->data);
            f->nonce = p->data[2];
            f->counted = true;
        }
    }
    const int64_t end = esp_timer_get_time();
    if (end - done > f->decode_us) f->decode_us = (unsigned)(end - done);
    f->busy_us += end - begin;
    if (slot < 0) return -1;
    f->cfo = p->cfo;
    p->start += (int32_t)(c.start_us * LORA_US - f->t); /* now relative to the expected time */
    return slot;
}

/* What the link statistics say: signal strength in dBm and signal to noise ratio. */
static int follow_dbm(const follow_t *f) {
    const int dbm = FOLLOW_TLM_ZERO + (int)(f->level >> 12);
    return dbm > -1 ? -1 : dbm < -127 ? -127 : dbm;
}
static int follow_snr(const follow_t *f) {
    /* Everything outside the strongest bin counts as noise. */
    int32_t share = f->share >> 8;
    share = share < 1 ? 1 : share > 99 ? 99 : share;
    const int32_t snr = (lora_decibel((uint32_t)share) - lora_decibel((uint32_t)(100 - share))) / 16;
    return snr > FOLLOW_TLM_SNR ? FOLLOW_TLM_SNR : (int)snr;
}

/* Send the link statistics at the given time on the tuned channel. */
static void follow_answer(follow_t *f, int64_t when) {
    uint8_t data[LORA_BYTES], symbols[LORA_DATA];
    f->answer = false;
    f->unanswered = 0;
    const int dbm = follow_dbm(f), snr = follow_snr(f);
    elrs_link_stats(data, f->uid, f->quality, (unsigned)-dbm, snr);
    lora_encode(data, symbols);
    const bool ready = lora_tx_begin(2400 + f->channel);
    do follow_pump(f);
    while (esp_timer_get_time() < when);
    const int64_t start = esp_timer_get_time();
    if (ready) lora_tx_packet(symbols, f->cfo, elrs_mirrored(f->uid));
    lora_tx_end();
    f->channel = 255; /* tune again */
    if (!ready) {
        f->telemetry = false;
        return;
    }
    f->answers++;
    char h[80];
    follow_line(f, h, (unsigned)snprintf(h, sizeof(h), "T %" PRId64 " %u %u %u %d %d\n", start, f->nonce, f->index,
                                         f->quality, dbm, snr));
}

/* Which hop was that packet on? The sequence visits the sync channel three times, and channels 16
 * and 32 MHz away fold onto it, which makes 15 places. Try the next packet of one after the other.
 * Another place can look right once by the same folding, so three packets must fit. */
static bool follow_place(follow_t *f) {
    uint8_t places[ELRS_HOPS / 16 + 1];
    unsigned count = 0, passed = 0, hits = 0, misses = 0, at = 0;
    const unsigned slots = f->slots, tried = f->tried;
    for (unsigned own = 1; own < 2; own--)
        for (unsigned i = 0; i < ELRS_HOPS && count < sizeof(places); i++)
            if (f->sequence[i] % 16 == ELRS_SYNC_CHANNEL % 16 && (f->sequence[i] == ELRS_SYNC_CHANNEL) == own)
                places[count++] = (uint8_t)i;
    for (unsigned i = 0; i < 40 && hits < 3; i++) {
        lora_packet_t p;
        f->index = (uint8_t)passed;
        const int64_t when = follow_next(f);
        passed = f->index;
        f->index = (uint8_t)((passed + places[at]) % ELRS_HOPS);
        follow_tune(f, f->sequence[f->index]);
        if (follow_receive(f, when, &p) >= 0) {
            f->t += p.start / 2;
            hits++;
        } else if (!hits || ++misses > 2) {
            hits = misses = 0;
            at = (at + 1) % count;
        }
    }
    f->slots = slots;
    f->tried = tried;
    return hits >= 3;
}

/* Wait on the sync channel for any packet of this link. A sync packet gives the place in the hop
 * sequence and the packet counter. After an RC packet follow_place finds the
 * place. Returns false when the run is over. */
static bool follow_acquire(follow_t *f, int64_t end) {
    const int64_t begin = esp_timer_get_time();
    bool locked = false;
    f->channel = 255;
    while (!locked) {
        const int64_t now = esp_timer_get_time();
        capture_t c;
        lora_packet_t p;
        int32_t boundary;
        if (now >= end || follow_stop(f)) break;
        follow_feed(f);
        follow_pump(f);
        output_link(f->heard_us, follow_dbm(f), f->quality, follow_snr(f));
        if (rx_recalibration_stale()) {
            rx_ready = false;
            f->channel = 255;
        }
        prepare_rx();
        follow_tune(f, ELRS_SYNC_CHANNEL);
        capture_run(FOLLOW_LOOK, &c);
        if (!c.pairs || !lora_preamble(CAPTURE_IQ, c.pairs, &boundary)) continue;
        /* The rest of this packet still has its sync word and data to come. */
        const int64_t looked = c.start_us;
        capture_run(FOLLOW_PAIRS, &c);
        if (!c.pairs) {
            f->failed++;
            continue;
        }
        if (!lora_find(CAPTURE_IQ, c.pairs, boundary + (int32_t)(looked - c.start_us) * LORA_US, &p)) continue;
        if (p.failed) continue;
        const uint8_t *d = p.data;
        const int slot = elrs_check(d, f->uid, FOLLOW_HOP);
        if (slot < 0) continue;
        f->cfo = p.cfo;
        f->t = c.start_us * LORA_US + p.start;
        if ((d[0] & 3) == 2) {
            if (d[4] != f->uid[1] || d[5] != f->uid[2] || d[1] >= ELRS_HOPS || f->sequence[d[1]] != ELRS_SYNC_CHANNEL)
                continue;
            follow_settings(f, d);
            f->index = d[1];
            f->nonce = d[2];
            f->counted = locked = true;
        } else if (slot > 0) {
            /* Until a sync packet comes only the place in the dwell is known. */
            f->nonce = (uint8_t)(slot - 1);
            f->denominator = f->nonce & 1 ? 2 : 1;
            f->counted = false;
            locked = follow_place(f);
        }
    }
    f->acquire_us += esp_timer_get_time() - begin;
    if (locked) {
        char h[64];
        f->locks++;
        follow_line(f, h, (unsigned)snprintf(h, sizeof(h), "HOPLOCK %" PRId64 " %u %u\n", f->t / LORA_US, f->nonce, f->index));
    }
    return locked;
}

/* Receive packets until none has come for too long. Returns false when the run is over. */
static bool follow_track(follow_t *f, int64_t end) {
    const int64_t begin = esp_timer_get_time();
    unsigned missed = 0, received_here = 0;
    int64_t heard = begin;
    bool more = true;
    for (;;) {
        const int64_t now = esp_timer_get_time();
        if (now - heard > (received_here < FOLLOW_TRIAL ? FOLLOW_TRIAL_US : FOLLOW_HOLD_US)) break;
        follow_feed(f);
        if (missed >= FOLLOW_DARK) follow_led(f, false);
        output_link(f->heard_us, follow_dbm(f), f->quality, follow_snr(f));
        if (now >= end || follow_stop(f)) {
            more = false;
            break;
        }
        const int64_t when = follow_next(f);
        follow_tune(f, f->sequence[f->index]);
        if (f->answer) {
            follow_answer(f, when);
            f->busy_us += esp_timer_get_time() - now;
            continue;
        }
        f->busy_us += esp_timer_get_time() - now;
        lora_packet_t p;
        const bool good = follow_receive(f, when, &p) >= 0;
        f->quality = (uint8_t)(f->quality + good - f->history[f->history_at]);
        f->history[f->history_at] = good;
        f->history_at = (uint8_t)((f->history_at + 1) % sizeof(f->history));
        if (!good) {
            missed++;
            continue;
        }
        const int64_t received = esp_timer_get_time();
        missed = 0;
        if (received_here) {
            f->level += (p.level * 256 - f->level) / (int32_t)FOLLOW_TLM_MEAN;
            f->share += (p.quality * 256 - f->share) / (int32_t)FOLLOW_TLM_MEAN;
        } else {
            f->level = p.level * 256;
            f->share = p.quality * 256;
        }
        received_here++;
        heard = f->heard_us = received;
        follow_led(f, true);
        if ((p.data[0] & 3) == 0) {
            /* Without the packet counter the switch in this packet is unknown. */
            uint16_t fresh[ELRS_CHANNELS] = {0};
            elrs_channels_crsf(p.data, f->nonce, f->denominator, f->hybrid, fresh);
            if (!f->counted) memset(fresh + 5, 0, sizeof(fresh) - 5 * sizeof(fresh[0]));
            output_packet(fresh, follow_dbm(f), f->quality);
        }
        f->valid++;
        char h[64];
        int k = snprintf(h, sizeof(h), "H %" PRId64 " %u %u ", (f->t + p.start) / LORA_US, f->nonce, f->index);
        for (unsigned j = 0; j < 2 * LORA_BYTES; j++)
            h[k++] = "0123456789abcdef"[j & 1 ? p.data[j / 2] & 15 : p.data[j / 2] >> 4];
        k += snprintf(h + k, sizeof(h) - k, " %u %u\n", p.fixed, p.quality);
        follow_line(f, h, (unsigned)k);
        f->t += p.start / 2;
        f->busy_us += esp_timer_get_time() - received;
    }
    f->track_us += esp_timer_get_time() - begin;
    follow_led(f, false);
    return more;
}

static bool elrs_telemetry_load(void) {
    nvs_handle_t nvs;
    uint8_t on = 1;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READONLY, &nvs) != ESP_OK) return true;
    if (nvs_get_u8(nvs, "telemetry", &on) != ESP_OK) on = 1;
    nvs_close(nvs);
    return on;
}
static bool elrs_telemetry_save(bool on) {
    nvs_handle_t nvs;
    if (nvs_open(ELRS_NVS_SPACE, NVS_READWRITE, &nvs) != ESP_OK) return false;
    esp_err_t e = nvs_set_u8(nvs, "telemetry", on);
    if (e == ESP_OK) e = nvs_commit(nvs);
    nvs_close(nvs);
    return e == ESP_OK;
}
static bool elrs_telemetry_command(const char *line) {
    if (!strcmp(line, "ELRSTLM?"))
        reply(elrs_telemetry_load() ? "ELRSTLM ON\n" : "ELRSTLM OFF\n");
    else if (!strcmp(line, "ELRSTLM ON") || !strcmp(line, "ELRSTLM OFF"))
        reply(elrs_telemetry_save(line[9] == 'N') ? "OK\n" : "ERR nvs\n");
    else
        return false;
    return true;
}

/* Zero seconds is an automatic run. Returns an error reply, or NULL. */
static const char *follow_run(const uint8_t uid[4], unsigned seconds) {
    follow_t *f = &follow;
    memset(f, 0, sizeof(*f));
    f->uid = uid;
    f->retune_us = 900;
    f->startup_us = 60;
    f->denominator = 1;
    f->automatic = !seconds;
    f->telemetry = elrs_telemetry_load();
    if (!output_begin()) return "ERR uart\n";
    lora_init(elrs_mirrored(uid));
    follow_watchdog(f, true);
    /* Leave the pin alone if a GPIO command drives it. */
    f->led_ours = burst_gpio_unused(FOLLOW_LED_GPIO);
    follow_led(f, false);
    if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_OUTPUT);
    elrs_hop_sequence(uid, f->sequence);
    const unsigned old_mhz = frequency_mhz;
    frequency_mhz = 2396 + ELRS_SYNC_CHANNEL;
    rx_ready = false;
    prepare_rx();
    const int64_t end = seconds ? esp_timer_get_time() + (int64_t)seconds * 1000000 : INT64_MAX;
    while (follow_acquire(f, end) && follow_track(f, end)) {}
    follow_watchdog(f, false);
    if (f->automatic) {
        if (f->midline) (void)burst_serial_try_send("\n", 1);
    } else {
        const int64_t deadline = esp_timer_get_time() + 500000;
        while (f->head != f->tail && esp_timer_get_time() < deadline) follow_pump(f);
        char h[160];
        snprintf(h, sizeof(h), "HOPEND %u %u %u %u %u %u %u %u %u %u %u %u\n", f->slots, f->tried, f->valid, f->failed,
                 f->locks, (unsigned)(f->acquire_us / 1000), f->retune_max, f->startup_max, f->capture_us, f->decode_us,
                 f->track_us ? (unsigned)(100 * f->busy_us / f->track_us) : 0, f->answers);
        reply(h);
    }
    memset(f->sequence, 0, sizeof(f->sequence));
    if (f->led_ours) gpio_set_direction(FOLLOW_LED_GPIO, GPIO_MODE_DISABLE);
    frequency_mhz = old_mhz;
    rx_ready = false;
    prepare_rx();
    return NULL;
}

static bool elrs_follow_command(const char *line) {
    if (strncmp(line, "ELRSHOP ", 8)) return false;
    uint8_t uid[4];
    unsigned sf = 0, seconds = 0;
    char extra;
    line += 8;
    const bool given = strlen(line) > 9 && line[8] == ' ' && elrs_hex(line, uid, 4);
    const char *error;
    if (sscanf(given ? line + 9 : line, "%u %u %c", &sf, &seconds, &extra) != 2 || sf != 6 || seconds < 1 || seconds > 3600)
        error = "ERR args\n";
    else if (!given && !elrs_uid_load(uid))
        error = "ERR uid\n";
    else if (burst_serial_port() != BURST_SERIAL_USB)
        error = "ERR transport\n";
    else
        error = follow_run(uid, seconds);
    if (error) reply(error);
    memset(uid, 0, sizeof(uid));
    return true;
}

/* burst_serial_idle: receive with the stored UID until a host sends something. */
static void elrs_autostart(void) {
    uint8_t uid[4];
    if (elrs_uid_load(uid)) (void)follow_run(uid, 0);
    memset(uid, 0, sizeof(uid));
}
