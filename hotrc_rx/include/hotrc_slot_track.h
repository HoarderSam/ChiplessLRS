#ifndef HOTRC_SLOT_TRACK_H
#define HOTRC_SLOT_TRACK_H

/* Phase-locked FHSS slot tracker for the HotRC DS600 V3 candidate H order.
 *
 * The transmitter is modelled as one packet per slot, slots spaced by T
 * (narrow_H: 59.754 ms / 12 = 4.9795 ms) and channels cycling through the
 * 12-channel candidate table in `dir` order. A decoded packet re-anchors the
 * phase; T is refined from the span between consecutive decodes. Repeated
 * misses flip the direction and finally drop the lock.
 *
 * The tracker is pure integer state so it can be host-tested. RF tuning,
 * capture timing and decoding stay in the target layer. Times are in 1/16 us
 * units ("q4"), which is one 16 MSps sample, so a payload bit's sample index
 * maps directly onto the tracker time base. */

#include <stdbool.h>
#include <stdint.h>

/* narrow_H: 59.754 ms / 12 = 4979.5 us -> 79672 q4. The wide tx_only session
 * measured 59.1169 ms / 12 = 4926.4 us; either is within the accepted range. */
#define HOTRC_SLOT_T_INIT_Q4       79672
/* Slots missed before a direction flip. This must stay below hop_count/2:
 * with the opposite direction the predicted channel still coincides with the
 * real one every hop_count/2 slots, which would otherwise reset the count. */
#define HOTRC_SLOT_MISS_LIMIT          4
#define HOTRC_SLOT_MAX_FLIPS           2 /* flips before the lock is dropped */
/* A decode farther than T/4 from the predicted slot position is a near-miss:
 * it does not re-anchor the phase, and the caller treats the slot as missed
 * (hotrc_slot_track_skip(&t, 1)), so it counts toward a direction flip. */
#define HOTRC_SLOT_NEAR_MISS_DIV       4 /* |error| > T/4 is a near-miss */
#define HOTRC_SLOT_T_TOLERANCE_DIV    20 /* accept T measurements within +/-5 % */
#define HOTRC_SLOT_T_MAX_SPAN         24 /* max slots between decodes for T */
#define HOTRC_SLOT_T_GAIN_DIV          2 /* T += (measured - T) / 2 */

typedef struct {
    bool     locked;
    int8_t   dir;          /* +1 or -1 through the hop table */
    uint8_t  hop_count;
    uint8_t  anchor_ch;    /* hop index at anchor_q4 */
    int64_t  anchor_q4;    /* measured payload time of the anchor slot */
    int64_t  anchor_step;  /* slot counter of the anchor */
    int64_t  T_q4;         /* slot period estimate, q4 */
    int64_t  next_step;    /* slot counter of the slot to service next */
    int64_t  next_q4;      /* predicted payload time of that slot */
    uint8_t  next_ch;      /* hop index of that slot */
    bool     have_last;    /* previous decode available for the T estimate */
    int64_t  last_q4;
    int64_t  last_step;
    uint32_t misses;       /* consecutive misses since the last decode/flip */
    uint32_t flips;
    int32_t  last_err_q4;  /* measured - predicted payload time, q4 */
} hotrc_slot_track_t;

static inline uint8_t hotrc_slot_wrap(int v, uint8_t n)
{
    int m = v % (int)n;
    if (m < 0) m += (int)n;
    return (uint8_t)m;
}

static inline void hotrc_slot_track_init(hotrc_slot_track_t *t, uint8_t hop_count)
{
    *t = (hotrc_slot_track_t){0};
    t->hop_count = hop_count;
    t->T_q4 = HOTRC_SLOT_T_INIT_Q4;
    t->dir = 1;
}

/* Recompute the next slot from the anchor, direction and T. */
static inline void hotrc_slot_track_next(hotrc_slot_track_t *t)
{
    int64_t ds = t->next_step - t->anchor_step;
    t->next_q4 = t->anchor_q4 + ds * t->T_q4;
    t->next_ch = hotrc_slot_wrap((int)t->anchor_ch + (int)t->dir * (int)ds, t->hop_count);
}

/* Anchor the phase on a decoded slot. `step` is the slot's absolute counter
 * (the caller's value of next_step) and `p_q4` its measured payload time.
 * Returns false without changing the anchor when the decode is farther than
 * T/4 from the predicted slot position: such a match does not prove the
 * current direction, so the caller counts the slot as missed. */
static inline bool hotrc_slot_track_decode(hotrc_slot_track_t *t, int64_t step,
                                           uint8_t ch, int64_t p_q4)
{
    int64_t err = 0;
    bool predicted = t->locked && step == t->next_step;
    if (predicted) err = p_q4 - t->next_q4;
    t->last_err_q4 = predicted ? (int32_t)err : 0;
    if (predicted && t->dir != 0) {
        int64_t lim = t->T_q4 / HOTRC_SLOT_NEAR_MISS_DIV;
        if (err > lim || err < -lim) return false;
    }
    if (t->have_last) {
        int64_t ds = step - t->last_step;
        if (ds > 0 && ds <= HOTRC_SLOT_T_MAX_SPAN) {
            int64_t measured = (p_q4 - t->last_q4) / ds;
            int64_t delta = measured - t->T_q4;
            if (delta > -t->T_q4 / HOTRC_SLOT_T_TOLERANCE_DIV &&
                delta < t->T_q4 / HOTRC_SLOT_T_TOLERANCE_DIV)
                t->T_q4 += delta / HOTRC_SLOT_T_GAIN_DIV;
        }
    }
    t->locked = true;
    t->anchor_ch = ch;
    t->anchor_q4 = p_q4;
    t->anchor_step = step;
    t->have_last = true;
    t->last_q4 = p_q4;
    t->last_step = step;
    t->misses = 0;
    t->flips = 0;
    return true;
}

static inline void hotrc_slot_track_advance(hotrc_slot_track_t *t, int64_t slots)
{
    if (slots <= 0) return;
    t->next_step += slots;
    hotrc_slot_track_next(t);
}

/* Start a new lock from a decoded search capture (channel `ch`, hop index). */
static inline void hotrc_slot_track_acquire(hotrc_slot_track_t *t, uint8_t ch, int64_t p_q4)
{
    t->dir = 1;
    t->have_last = false;
    t->flips = 0;
    t->misses = 0;
    t->last_err_q4 = 0;
    t->locked = false;
    t->next_step = 0;
    hotrc_slot_track_decode(t, 0, ch, p_q4);
    hotrc_slot_track_advance(t, 1);
}

/* Record a missed slot. Returns false when the lock is dropped and the
 * receiver should search again. On a direction flip the caller still
 * advances one slot; next_ch is recomputed with the new direction. */
static inline bool hotrc_slot_track_miss(hotrc_slot_track_t *t)
{
    if (!t->locked) return false;
    if (++t->misses < HOTRC_SLOT_MISS_LIMIT) return true;
    t->misses = 0;
    if (++t->flips > HOTRC_SLOT_MAX_FLIPS) {
        t->locked = false;
        t->have_last = false;
        return false;
    }
    t->dir = (int8_t)-t->dir;
    return true;
}

/* Advance past `slots` slots that can no longer be serviced, counting them as
 * misses (a direction flip or lock drop can happen on the way). */
static inline bool hotrc_slot_track_skip(hotrc_slot_track_t *t, int64_t slots)
{
    bool alive = t->locked;
    for (int64_t i = 0; i < slots && alive; i++) alive = hotrc_slot_track_miss(t);
    hotrc_slot_track_advance(t, slots);
    return alive;
}

#endif /* HOTRC_SLOT_TRACK_H */
