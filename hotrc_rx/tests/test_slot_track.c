#include <assert.h>
#include <stdio.h>

#include "hotrc_slot_track.h"

#define HOPS 12u

int main(void)
{
    hotrc_slot_track_t t;

    /* 1. Acquire from a search decode, then walk the table forward. */
    hotrc_slot_track_init(&t, HOPS);
    assert(!t.locked);
    assert(t.T_q4 == HOTRC_SLOT_T_INIT_Q4);

    hotrc_slot_track_acquire(&t, 6, 500000); /* hop index 6 = 2441 in the H table */
    assert(t.locked);
    assert(t.dir == 1);
    assert(t.next_step == 1);
    assert(t.next_ch == 7);
    assert(t.next_q4 == 500000 + HOTRC_SLOT_T_INIT_Q4);
    assert(t.anchor_ch == 6 && t.anchor_q4 == 500000 && t.anchor_step == 0);

    /* 2. Wraparound goes 11 -> 0 in the forward direction. */
    hotrc_slot_track_advance(&t, 4); /* steps 1..4 done, next step 5 -> hop 11 */
    assert(t.next_step == 5 && t.next_ch == 11);
    hotrc_slot_track_advance(&t, 1);
    assert(t.next_step == 6 && t.next_ch == 0);

    /* 3. Decode at the predicted slot with a small error: phase re-anchors
     *    and the error is reported. */
    int64_t p = t.next_q4 + 40; /* 2.5 us late, in q4 units */
    int64_t pred = t.next_q4;
    uint8_t ch = t.next_ch;
    int64_t st3 = t.next_step;
    hotrc_slot_track_decode(&t, st3, ch, p);
    assert(t.last_err_q4 == (int32_t)(p - pred));
    assert(t.anchor_q4 == p && t.anchor_step == st3 && t.anchor_ch == ch);
    hotrc_slot_track_advance(&t, 1);
    assert(t.next_step == st3 + 1 && t.next_ch == (uint8_t)((ch + 1) % HOPS));

    /* 4. T refinement: if the measured span differs from T by 1 %, T moves by
     *    half the difference and predictions converge. */
    int64_t T_before = t.T_q4;
    int64_t meas = t.next_q4 - t.T_q4 / 100; /* 1 % shorter slot */
    hotrc_slot_track_decode(&t, t.next_step, t.next_ch, meas);
    assert(t.T_q4 == T_before - (T_before / 100) / HOTRC_SLOT_T_GAIN_DIV);
    hotrc_slot_track_advance(&t, 1);

    /* 5. Out-of-tolerance T measurement (link jump) is ignored. */
    T_before = t.T_q4;
    meas = t.next_q4 + t.T_q4 / 2; /* 50 % longer */
    hotrc_slot_track_decode(&t, t.next_step, t.next_ch, meas);
    assert(t.T_q4 == T_before);
    hotrc_slot_track_advance(&t, 1);

    /* 6. Misses flip the direction after HOTRC_SLOT_MISS_LIMIT, and the fixed
     *    anchor keeps predicting backwards from there. */
    hotrc_slot_track_init(&t, HOPS);
    hotrc_slot_track_acquire(&t, 6, 1000000);
    int64_t anchor_q4 = t.anchor_q4;
    for (unsigned i = 0; i + 1u < HOTRC_SLOT_MISS_LIMIT; i++) {
        assert(hotrc_slot_track_miss(&t));
        hotrc_slot_track_advance(&t, 1);
        assert(t.dir == 1);
    }
    /* Limit reached: flip on the last miss. */
    assert(hotrc_slot_track_miss(&t));
    assert(t.dir == -1);
    hotrc_slot_track_advance(&t, 1);
    /* Now moving backwards from the anchor; next_q4 = anchor + ds*T with
     * ds = next_step - anchor_step and dir does not affect time. */
    assert(t.next_q4 == anchor_q4 + t.next_step * t.T_q4);
    assert(t.next_ch == hotrc_slot_wrap((int)6 - (int)t.next_step, HOPS));

    /* 7. One more flip is allowed (back to forward); the next flip drops the
     *    lock because HOTRC_SLOT_MAX_FLIPS is 2. */
    for (unsigned i = 0; i + 1u < HOTRC_SLOT_MISS_LIMIT; i++) {
        assert(hotrc_slot_track_miss(&t));
        hotrc_slot_track_advance(&t, 1);
    }
    assert(hotrc_slot_track_miss(&t));
    assert(t.dir == 1);
    hotrc_slot_track_advance(&t, 1);
    for (unsigned i = 0; i + 1u < HOTRC_SLOT_MISS_LIMIT; i++) {
        assert(hotrc_slot_track_miss(&t));
        hotrc_slot_track_advance(&t, 1);
    }
    assert(!hotrc_slot_track_miss(&t));
    assert(!t.locked);

    /* 8. Decode resets misses and flips. */
    hotrc_slot_track_init(&t, HOPS);
    hotrc_slot_track_acquire(&t, 2, 700000);
    for (unsigned i = 0; i + 1u < HOTRC_SLOT_MISS_LIMIT; i++) {
        assert(hotrc_slot_track_miss(&t));
        hotrc_slot_track_advance(&t, 1);
    }
    assert(t.misses == HOTRC_SLOT_MISS_LIMIT - 1u);
    hotrc_slot_track_decode(&t, t.next_step, t.next_ch, t.next_q4);
    assert(t.misses == 0 && t.flips == 0 && t.dir == 1);
    hotrc_slot_track_advance(&t, 1);

    /* 9. skip(): unserviced slots count as misses; the first flip happens on
     *    the MISS_LIMIT-th miss, and a long skip drops the lock after
     *    MAX_FLIPS direction flips. next_step/next_q4 still advance. */
    hotrc_slot_track_init(&t, HOPS);
    hotrc_slot_track_acquire(&t, 0, 300000);
    int64_t s0 = t.next_step;
    assert(HOTRC_SLOT_MISS_LIMIT < HOPS / 2);
    assert(hotrc_slot_track_skip(&t, HOTRC_SLOT_MISS_LIMIT));
    assert(t.next_step == s0 + HOTRC_SLOT_MISS_LIMIT);
    assert(t.flips == 1 && t.dir == -1 && t.misses == 0);
    assert(hotrc_slot_track_skip(&t, 1));
    assert(t.misses == 1);
    assert(!hotrc_slot_track_skip(&t, HOTRC_SLOT_MISS_LIMIT * 4)); /* drops lock */
    assert(!t.locked);
    assert(t.next_step == s0 + HOTRC_SLOT_MISS_LIMIT + 1 + HOTRC_SLOT_MISS_LIMIT * 4);

    /* 9b. A decode far from the prediction is a near-miss: it leaves the
     *     anchor alone and the caller counts the slot as missed. */
    hotrc_slot_track_init(&t, HOPS);
    hotrc_slot_track_acquire(&t, 6, 100000);
    int64_t anchor0 = t.anchor_q4;
    uint8_t anchor_ch0 = t.anchor_ch;
    int64_t far_q4 = t.next_q4 + t.T_q4 / 2;
    assert(!hotrc_slot_track_decode(&t, t.next_step, t.next_ch, far_q4));
    assert(t.anchor_q4 == anchor0 && t.anchor_ch == anchor_ch0);
    assert(t.misses == 0); /* the caller's skip() counts the miss */
    assert(hotrc_slot_track_skip(&t, 1));
    assert(t.misses == 1);
    /* Enough near-misses flip the direction (MISS_LIMIT - 1 more). */
    for (unsigned i = 1; i < HOTRC_SLOT_MISS_LIMIT; i++) {
        far_q4 = t.next_q4 + t.T_q4 / 2;
        assert(!hotrc_slot_track_decode(&t, t.next_step, t.next_ch, far_q4));
        assert(hotrc_slot_track_skip(&t, 1));
    }
    assert(t.dir == -1);
    /* A decode inside the quarter-slot window anchors immediately. */
    int64_t near_q4 = t.next_q4 + t.T_q4 / 8;
    assert(hotrc_slot_track_decode(&t, t.next_step, t.next_ch, near_q4));
    assert(t.anchor_q4 == near_q4 && t.misses == 0 && t.flips == 0);

    /* 10. Simulation: a transmitter with T 0.5 % longer than the initial
     *     estimate, direction forward. Decoding every slot keeps the
     *     prediction error bounded and the channel prediction exact. */
    hotrc_slot_track_init(&t, HOPS);
    const int64_t T_true = HOTRC_SLOT_T_INIT_Q4 + HOTRC_SLOT_T_INIT_Q4 / 200; /* +0.5 % */
    int64_t step = 0;
    const uint8_t start_ch = 4;
    hotrc_slot_track_acquire(&t, start_ch, 100000);
    int64_t max_err = 0;
    for (unsigned i = 0; i < 400; i++) {
        step++;
        int64_t p = 100000 + step * T_true;
        int64_t err = p - t.next_q4;
        int64_t aerr = err < 0 ? -err : err;
        if (i > 40 && aerr > max_err) max_err = aerr;
        assert(t.next_ch == (uint8_t)((start_ch + step) % HOPS));
        hotrc_slot_track_decode(&t, t.next_step, t.next_ch, p);
        hotrc_slot_track_advance(&t, 1);
    }
    /* After convergence the error stays within one capture lead window
     * (96 us = 1536 q4); T converges toward T_true. */
    assert(max_err < 1536);
    int64_t tdiff = t.T_q4 - T_true;
    if (tdiff < 0) tdiff = -tdiff;
    assert(tdiff < T_true / 100); /* within 1 % */
    printf("hotrc_slot_track host tests PASSED (max prediction error %ld q4, T error %ld q4)\n",
           (long)max_err, (long)tdiff);
    return 0;
}
