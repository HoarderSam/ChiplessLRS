/* See lora_c3.h. Each chip is one sum over 20 samples, which filters and shifts the channel from
 * 4 MHz to zero at once. The sums sit on whole chips from the symbol start: a chirp that wraps
 * then keeps its phase, and a 64-point FFT collects all of its energy in one bin. That needs the
 * carrier offset and the time separately, which upchirps and downchirps together give. */
#include "lora_c3.h"

#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include "esp_attr.h"
#else
#define IRAM_ATTR
#endif

#define CHIPS   64
#define TURN    1024 /* table steps in a circle */
#define SPAN    20
#define DATA_AT (LORA_PREAMBLE + 2) /* symbols before the downchirps */

static int16_t cosine[TURN]; /* Q14 */
static uint8_t reversed[CHIPS];
static int32_t table_cfo;
static bool mirror; /* decode the conjugate, whose carrier offset is the negative one */
typedef struct { int16_t re, im; } ci16_t;
typedef struct { int32_t re, im; } ci32_t;
static ci16_t ups[CHIPS], downs[CHIPS], twiddle[CHIPS / 2];

static ci16_t unit(int32_t phase) {
    return (ci16_t){cosine[phase & (TURN - 1)], cosine[(phase - TURN / 4) & (TURN - 1)]};
}
static void set_cfo(int32_t cfo) {
    if (mirror) cfo = -cfo;
    if (cfo == table_cfo) return;
    table_cfo = cfo;
    for (int t = 0; t < CHIPS; t++) {
        const int chirp = 8 * t * t - 512 * t, carrier = -(cfo * t) / 16;
        ups[t] = unit(carrier - chirp);
        downs[t] = unit(carrier + chirp);
    }
}
void lora_init(bool mirrored) {
    mirror = mirrored;
    for (int i = 0; i < TURN; i++) cosine[i] = (int16_t)lrintf(16384 * cosf(6.2831853f * i / TURN));
    for (int i = 0; i < CHIPS; i++) {
        int r = 0;
        for (int b = 0; b < 6; b++) r |= (i >> b & 1) << (5 - b);
        reversed[i] = (uint8_t)r;
        if (i < CHIPS / 2) twiddle[i] = unit(-16 * i);
    }
    table_cfo = 1;
    set_cfo(0);
}

/* Decimation in frequency: natural order in, bit-reversed out. Inputs below 4096. */
static void IRAM_ATTR fft64(ci32_t *x) {
    for (int half = 32, stride = 1; half >= 4; half >>= 1, stride <<= 1)
        for (int k = 0; k < half; k++) {
            const int32_t wr = twiddle[k * stride].re, wi = twiddle[k * stride].im;
            for (ci32_t *a = x + k; a < x + CHIPS; a += 2 * half) {
                ci32_t *b = a + half;
                const int32_t re = a->re - b->re, im = a->im - b->im;
                a->re += b->re;
                a->im += b->im;
                b->re = (re * wr - im * wi) >> 14;
                b->im = (re * wi + im * wr) >> 14;
            }
        }
    for (ci32_t *a = x; a < x + CHIPS; a += 4) {
        const int32_t sr = a[0].re + a[2].re, si = a[0].im + a[2].im, dr = a[0].re - a[2].re, di = a[0].im - a[2].im;
        const int32_t tr = a[1].re + a[3].re, ti = a[1].im + a[3].im, er = a[1].re - a[3].re, ei = a[1].im - a[3].im;
        a[0] = (ci32_t){sr + tr, si + ti};
        a[1] = (ci32_t){sr - tr, si - ti};
        a[2] = (ci32_t){dr + ei, di - er};
        a[3] = (ci32_t){dr - ei, di + er};
    }
}

static uint32_t root(uint32_t v) {
    uint32_t r = 0;
    for (uint32_t bit = 1u << 30; bit; bit >>= 2) {
        if (v >= r + bit) {
            v -= r + bit;
            r = (r >> 1) + bit;
        } else
            r >>= 1;
    }
    return r;
}
static inline int32_t size(ci32_t v) { /* magnitude within 7% */
    const int32_t a = v.re < 0 ? -v.re : v.re, b = v.im < 0 ? -v.im : v.im;
    return a > b ? a + (3 * b >> 3) : b + (3 * a >> 3);
}

int32_t lora_decibel(uint32_t v) {
    const int top = 31 - __builtin_clz(v);
    const uint32_t part = top > 8 ? v >> (top - 8) : v << (8 - top); /* 256 to 511 */
    return (int32_t)((top * 256 + (int32_t)part - 256) * 49321 >> 18);
}
/* Receiver gain in 1/16 dB with an arbitrary zero, from the index in bits 20 to 27 of a sample.
 * Measured on one board with the packets of a transmitter at a fixed gain, every fourth index
 * from 2 to 78. The course between 30 and 34, where the front end switches, is assumed. */
static int32_t gain_level(uint32_t index) {
    const int32_t g = (int32_t)index;
    return g <= 30 ? 805 - 149 * (30 - g) / 10 : g < 34 ? 805 - 25 * (g - 30) / 2 : 755 + 155 * (g - 34) / 10;
}

typedef struct {
    int bin;         /* -1 outside the record */
    int32_t level;   /* 1/16 dB */
    int32_t peak;    /* 1/256 bins, only if asked for */
    int32_t quality; /* percent of the energy */
} symbol_t;

static symbol_t IRAM_ATTR symbol(const uint32_t *iq, uint32_t n, int32_t at, bool down, bool fine) {
    ci32_t x[CHIPS];
    symbol_t s = {.bin = -1};
    at += 6; /* round */
    if (at < 13 * SPAN / 2) return s;
    uint32_t i = (uint32_t)at / 13, rest = (uint32_t)at % 13;
    i -= SPAN / 2;
    if (i + CHIPS * 20 + SPAN > n) return s;

    const uint32_t gain = iq[i + CHIPS * 10] >> 20 & 255; /* in the middle: it may change in a packet */
    int32_t sum = 0, top = 0;
    for (int t = 0; t < CHIPS; t++) {
        const uint32_t *w = iq + i;
        const uint32_t flip = 0x80200, mask_q = 0xffc00;
        int32_t i0 = 0, q0 = 0, i1 = 0, q1 = 0;
        for (int g = 0; g < SPAN / 4; g++, w += 4) {
            const uint32_t a = w[0] ^ flip, b = w[1] ^ flip, c = w[2] ^ flip, d = w[3] ^ flip;
            i0 += (int32_t)(a & 0x3ff) - (int32_t)(c & 0x3ff);
            q0 += (int32_t)(a & mask_q) - (int32_t)(c & mask_q);
            i1 += (int32_t)(b & 0x3ff) - (int32_t)(d & 0x3ff);
            q1 += (int32_t)(b & mask_q) - (int32_t)(d & mask_q);
        }
        const int32_t re = i0 - (q1 >> 10), im = -(q0 >> 10) - i1;
        x[t] = !(i & 2) ? (!(i & 1) ? (ci32_t){re, im} : (ci32_t){im, -re})
                        : (!(i & 1) ? (ci32_t){-re, -im} : (ci32_t){-im, re});
        if (mirror) x[t].im = -x[t].im;
        sum += size(x[t]);
        i += 19;
        rest += 9;
        if (rest >= 13) {
            rest -= 13;
            i++;
        }
    }
    /* Blank impulses, then use the full range of the FFT. */
    const int32_t limit = sum * 5 / (2 * CHIPS);
    for (int t = 0; t < CHIPS; t++) {
        const int32_t m = size(x[t]);
        if (m > limit)
            x[t] = (ci32_t){0, 0};
        else if (m > top)
            top = m;
    }
    int left = 0, right = 0;
    while (top << left < 1800 && left < 10) left++;
    while (top >> right > 3600) right++;
    const ci16_t *chirp = down ? downs : ups;
    for (int t = 0; t < CHIPS; t++) {
        const int32_t re = x[t].re * (1 << left) >> right, im = x[t].im * (1 << left) >> right;
        x[t].re = (re * chirp[t].re - im * chirp[t].im) >> 14;
        x[t].im = (re * chirp[t].im + im * chirp[t].re) >> 14;
    }
    fft64(x);
    uint32_t best = 0, total = 1;
    int at_best = 0;
    for (int k = 0; k < CHIPS; k++) {
        const int32_t re = x[k].re >> 4, im = x[k].im >> 4;
        const uint32_t p = (uint32_t)(re * re + im * im);
        total += p;
        if (p > best) {
            best = p;
            at_best = k;
        }
    }
    s.bin = reversed[at_best];
    /* The best bin is (80 * amplitude * 2^(left - right))^2: 38.06 and 6.02 dB. */
    s.level = lora_decibel(best | 1) - 609 - (left - right) * 9633 / 100 - gain_level(gain);
    s.quality = (int32_t)(best / (total / 100 + 1));
    if (fine) {
        const ci32_t l = x[reversed[(s.bin - 1) & 63]], r = x[reversed[(s.bin + 1) & 63]], c = x[at_best];
#define MAG(v) ((int32_t)root((uint32_t)(((v).re >> 4) * ((v).re >> 4) + ((v).im >> 4) * ((v).im >> 4))))
        const int32_t a = MAG(l), b = MAG(r), m = MAG(c);
        s.peak = 256 * s.bin + (b > a ? 256 * b / (b + m + 1) : -256 * a / (a + m + 1));
    }
    return s;
}

/* Signed distance on the circle of 64 bins, in 1/256 bins. */
static int32_t around(int32_t d) { return ((d + 32 * 256) & (64 * 256 - 1)) - 32 * 256; }
static inline int32_t absolute(int32_t v) { return v < 0 ? -v : v; }

static const uint8_t codes[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17,
                                  0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
static const uint8_t whitening[LORA_BYTES] = {0xff, 0xfe, 0xfc, 0xf8, 0xf0, 0xe1, 0xc2, 0x85};

/* Gray-coded symbols to one bit stream, in which codeword k has the bits k, k + 16, ... */
static void unpack(const uint8_t *value, lora_packet_t *p) {
    uint16_t word[8] = {0}, known[8] = {0};
    for (unsigned i = 0, at = 0; i < p->symbols; i++) {
        unsigned v = (value[i] - 1u) & 63;
        v ^= v >> 1;
        for (unsigned b = 0; b < 6 && at < 128; b++, at++) {
            known[at / 16] |= (uint16_t)(1u << at % 16);
            word[at / 16] |= (uint16_t)((v >> b & 1) << at % 16);
        }
    }
    memset(p->data, 0, sizeof(p->data));
    p->fixed = p->failed = 0;
    for (unsigned k = 0; k < 16; k++) {
        unsigned w = 0, m = 0, best = 0, distance = 99;
        bool tie = false;
        for (unsigned j = 0; j < 8; j++) {
            w |= (word[j] >> k & 1u) << j;
            m |= (known[j] >> k & 1u) << j;
        }
        for (unsigned d = 0; d < 16 && distance; d++) {
            unsigned miss = 0;
            for (unsigned x = (codes[d] ^ w) & m; x; x &= x - 1) miss++;
            tie = miss == distance || (tie && miss > distance);
            if (miss < distance) {
                distance = miss;
                best = d;
            }
        }
        p->fixed += distance;
        p->failed += tie;
        p->data[k / 2] |= (uint8_t)(best << (k & 1 ? 4 : 0));
    }
    for (unsigned i = 0; i < LORA_BYTES; i++) p->data[i] ^= whitening[i];
}

void lora_encode(const uint8_t data[LORA_BYTES], uint8_t symbols[LORA_DATA]) {
    memset(symbols, 0, LORA_DATA);
    for (unsigned k = 0; k < 16; k++) {
        const unsigned code = codes[(data[k / 2] ^ whitening[k / 2]) >> 4 * (k & 1) & 15];
        for (unsigned j = 0, at = k; j < 8; j++, at += 16) symbols[at / 6] |= (uint8_t)((code >> j & 1) << at % 6);
    }
    for (unsigned i = 0; i < LORA_DATA; i++) {
        unsigned v = symbols[i];
        v ^= v >> 1;
        v ^= v >> 2;
        v ^= v >> 4;
        symbols[i] = (uint8_t)((v + 1) & 63);
    }
}

bool IRAM_ATTR lora_track(const uint32_t *iq, uint32_t n, lora_packet_t *p) {
    const int32_t down = p->start + DATA_AT * LORA_SYMBOL, up = down + 9 * LORA_SYMBOL / 4;
    set_cfo(p->cfo);
    /* Two upchirps of value 1 follow the downchirps. Without a clear pair keep the given time. */
    const symbol_t a = symbol(iq, n, up, false, true), b = symbol(iq, n, up + LORA_SYMBOL, false, true);
    const int32_t ea = around(a.peak - 256), eb = around(b.peak - 256);
    const bool pair = a.quality > 25 && b.quality > 25 && absolute(ea - eb) < 256; /* may be further off */
    const int32_t most = (pair ? 12 : 3) * 256;
    const bool ga = a.bin >= 0 && a.quality > 25 && absolute(ea) < most;
    const bool gb = b.bin >= 0 && b.quality > 25 && absolute(eb) < most;
    int32_t late = ga && gb ? (ea + eb) / 2 : ga ? ea : gb ? eb : 0;
    /* A downchirp moves the other way, which tells a drifting carrier from a drifting clock. */
    if (ga && gb && absolute(ea - eb) < 128) {
        const symbol_t d = symbol(iq, n, down + LORA_SYMBOL, true, true);
        const int32_t ed = around(d.peak);
        if (d.bin >= 0 && d.quality > 40 && absolute(ed) < 12 * 256) {
            const int32_t carrier = (late + ed) / 2;
            late -= carrier;
            p->cfo += mirror ? -carrier / 4 : carrier / 4;
        }
    }
    p->start -= late;
    uint8_t value[LORA_DATA];
    int32_t at = up - late + 2 * LORA_SYMBOL, quality = 0, level = 0;
    for (p->symbols = 0; p->symbols < LORA_DATA; p->symbols++, at += LORA_SYMBOL) {
        const symbol_t s = symbol(iq, n, at, false, false);
        if (s.bin < 0) break;
        value[p->symbols] = (uint8_t)s.bin;
        quality += s.quality;
        level += s.level;
    }
    if (p->symbols < 11) return false; /* these hold all 64 data bits */
    p->quality = (uint8_t)(quality / p->symbols);
    p->level = (int16_t)(level / p->symbols);
    unpack(value, p);
    return true;
}

/* The next run of three equal upchirps from *at on, seen through windows of one symbol. */
static bool run_of_ups(const uint32_t *iq, uint32_t n, int32_t *at, int32_t *peak) {
    symbol_t before[2] = {{.bin = -1}, {.bin = -1}};
    for (;; *at += LORA_SYMBOL) {
        const symbol_t s = symbol(iq, n, *at, false, true);
        if (s.bin < 0) return false;
        if (s.quality > 25 && before[0].quality > 25 && before[1].quality > 25 &&
            absolute(around(s.peak - before[0].peak)) < 200 && absolute(around(s.peak - before[1].peak)) < 200) {
            *peak = s.peak;
            return true;
        }
        before[1] = before[0];
        before[0] = s;
    }
}

bool lora_preamble(const uint32_t *iq, uint32_t n, int32_t *boundary) {
    int32_t at = 140, peak;
    set_cfo(0);
    if (!run_of_ups(iq, n, &at, &peak)) return false;
    *boundary = at - peak;
    return true;
}

bool lora_find(const uint32_t *iq, uint32_t n, int32_t boundary, lora_packet_t *p) {
    int32_t at = boundary % LORA_SYMBOL;
    set_cfo(0);
    while (at < 140) at += LORA_SYMBOL;
    for (unsigned i = 0;; i++, at += LORA_SYMBOL) {
        if (i > LORA_PREAMBLE + 3) return false;
        const symbol_t a = symbol(iq, n, at, false, true);
        if (a.bin < 0) return false;
        if (absolute(around(a.peak - 8 * 256)) > 500) continue;
        const symbol_t b = symbol(iq, n, at + LORA_SYMBOL, false, true);
        if (absolute(around(b.peak - 16 * 256)) < 500) break;
    }
    /* Upchirps read zero here, so downchirps read twice the carrier offset. */
    const symbol_t c = symbol(iq, n, at + 2 * LORA_SYMBOL, true, true);
    const symbol_t d = symbol(iq, n, at + 3 * LORA_SYMBOL, true, true);
    if (c.bin < 0 || d.bin < 0) return false;
    const int32_t cfo = around(c.quality > d.quality ? c.peak : d.peak) / 2;
    p->cfo = mirror ? -cfo : cfo;
    p->start = at + cfo - LORA_PREAMBLE * LORA_SYMBOL;
    return lora_track(iq, n, p);
}
