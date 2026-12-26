/* Two-bank capture for the ESP32-C3, up to 2 ms at 16 MS/s. Included by receiver.c.
 *
 * The dump engine runs as a ring of 16384 pairs in the lower half of the reserved block. Before
 * the ring wraps it is moved to the upper half, and stopped there before it comes round to the
 * place where it entered. The CPU cannot read the block meanwhile. The method is from the
 * ESP32-C3 reader by misaelzapata in this repository (esp32c3-reader/firmware/long_capture.h).
 *
 * Afterwards the samples are in time order from CAPTURE_IQ[0]: I in bits 0 to 9 and Q in bits
 * 10 to 19, both signed. */
#include "esp_attr.h"
#include "esp_cpu.h"

#define CAPTURE_IQ     ((uint32_t *)0x3fca0000)
#define CAPTURE_HALF   16384u
#define CAPTURE_SWITCH 15800u /* 36 us before the ring wraps */
#define CAPTURE_MAX    (CAPTURE_HALF + 15600u)
#define CAPTURE_MARK   0xa5c33c5au
#define CAPTURE_CTRL   0x60033d5cu
#define CAPTURE_INDEX  0x60033d60u

typedef struct {
    int64_t start_us;
    unsigned pairs; /* 0 if samples were lost */
} capture_t;

static void IRAM_ATTR capture_run(unsigned pairs, capture_t *c) {
    uint32_t *const iq = CAPTURE_IQ;
    const uint32_t ctrl = 1u << 16 | CAPTURE_HALF | 1u << 17; /* 16 MS/s ring */
    const uint32_t limit = (pairs / 16 + 200) * CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    const bool both = pairs > CAPTURE_SWITCH - 100;
    bool timeout = false;
    if (pairs > CAPTURE_MAX) pairs = CAPTURE_MAX;
    /* Marks show where the engine changed halves. */
    if (both)
        for (unsigned i = CAPTURE_SWITCH - 100; i < CAPTURE_HALF; i++) iq[i] = iq[i + CAPTURE_HALF] = CAPTURE_MARK;
    const unsigned irq = portSET_INTERRUPT_MASK_FROM_ISR();
    const uint32_t owner = REG_READ(SRAM_OWNER_REG), lower = (owner & ~15u) | 2u;
    REG_WRITE(CAPTURE_CTRL, 0);
    REG_WRITE(0x60033d90, (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(SRAM_OWNER_REG, lower);
    (void)REG_READ(SRAM_OWNER_REG);
    REG_WRITE(CAPTURE_CTRL, ctrl | 1u << 18);
    REG_WRITE(CAPTURE_CTRL, ctrl);
    const uint32_t begin = esp_cpu_get_cycle_count();
    REG_WRITE(CAPTURE_CTRL, ctrl | 1u << 31);
    c->start_us = esp_timer_get_time();
    const unsigned first = both ? CAPTURE_SWITCH : pairs;
    unsigned at;
    do at = REG_READ(CAPTURE_INDEX) & (CAPTURE_HALF - 1);
    while (at < first && !(timeout = esp_cpu_get_cycle_count() - begin > limit));
    if (both) {
        REG_WRITE(SRAM_OWNER_REG, lower | 8u);
        unsigned previous = at;
        bool wrapped = false;
        while (!timeout) {
            at = REG_READ(CAPTURE_INDEX) & (CAPTURE_HALF - 1);
            if (at < previous) wrapped = true;
            if (wrapped && at >= pairs - CAPTURE_HALF) break;
            previous = at;
            timeout = esp_cpu_get_cycle_count() - begin > limit;
        }
    }
    REG_WRITE(CAPTURE_CTRL, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    (void)REG_READ(SRAM_OWNER_REG);
    portCLEAR_INTERRUPT_MASK_FROM_ISR(irq);
    c->pairs = timeout ? 0 : pairs;
    if (!both || timeout) return;
    unsigned i = CAPTURE_SWITCH - 100;
    while (i < CAPTURE_HALF && iq[i] != CAPTURE_MARK) i++;
    for (; i < CAPTURE_HALF; i++) {
        if (iq[i + CAPTURE_HALF] == CAPTURE_MARK) c->pairs = 0;
        iq[i] = iq[i + CAPTURE_HALF];
    }
}
