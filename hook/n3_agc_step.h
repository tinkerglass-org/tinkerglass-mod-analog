// SPDX-License-Identifier: GPL-3.0-or-later
/* Ported from OpenN3Display v0.4.2 sdr/n3_agc_step.h (GPL-3.0-or-later,
 * combined under AGPLv3 section 13).
 *
 * Per-epoch RFIC gain decision loop for Goggles N3 (e3t_zv300, fw 01.00.0900):
 * - Locked: 1 notch at a time, 2.5 s cooldown, 4 high or 5..8 low epochs (no hunting).
 * - Unlocked (or initial overload not yet cleared): steps down in 2 epochs without the
 *   2.5 s cooldown while keeping locked step-up rules so noise never overloads the front end.
 * - Both states step down 2 notches immediately when pk >= 1200 and idx >= 7.
 */
#ifndef ANALOG_N3_AGC_STEP_H
#define ANALOG_N3_AGC_STEP_H

#define N3_AGC_COOL_US     2500000ull
#define N3_AGC_LOCK_US      500000ull
#define N3_AGC_IDX_MAX     13
#define N3_AGC_PK_OVERLOAD 1200u

struct n3_agc {
    unsigned long long last_step_us;
    unsigned hi, lo;   /* consecutive high / low epochs */
    unsigned stale;    /* epochs whose level still belongs to the previous gain */
    int fast;          /* overload not cleared yet: step down quickly even when locked */
};

static inline void n3_agc_reset_streaks(struct n3_agc *a)
{
    a->hi = a->lo = a->stale = 0u;
}

/* After a tune, the next level still belongs to the old channel. */
static inline void n3_agc_retune(struct n3_agc *a)
{
    n3_agc_reset_streaks(a);
    a->stale = 1u;
    a->fast = 1;
}

static inline int n3_agc_locked(unsigned long long last_good_us, unsigned long long now_us)
{
    return last_good_us != 0ull && now_us < last_good_us + N3_AGC_LOCK_US;
}

static inline int n3_agc_stepped(struct n3_agc *a, unsigned long long now_us, int idx, unsigned hi)
{
    a->hi = hi;
    a->lo = 0u;
    a->stale = 1u;
    a->last_step_us = now_us;
    return idx;
}

/* In-band gain updates take effect after the already-queued request: account one extra stale epoch. */
static inline void n3_agc_inband(struct n3_agc *a)
{
    a->stale++;
}

/* Both tables use an increasing logical gain index here. */
static inline int n3_agc_decide(struct n3_agc *a, unsigned long long now_us, unsigned pk,
                                int idx, int locked, int max_idx, unsigned up_thr,
                                unsigned up_cnt, unsigned dn_thr)
{
    const int cool = now_us >= a->last_step_us + N3_AGC_COOL_US;
    const unsigned stale = a->stale;

    a->stale = stale ? stale - 1u : 0u;
    if (!stale && pk < dn_thr) a->fast = 0;
    else if (!stale && !locked) a->fast = 1;
    const int quick = !locked || a->fast;
    const unsigned again = quick ? 1u : 0u;
    if (pk >= N3_AGC_PK_OVERLOAD && idx >= 7 && stale < 2u) return n3_agc_stepped(a, now_us, idx - 2, again);
    if (pk >= dn_thr && idx > 0 && (cool || quick)) {
        a->lo = 0u;
        if (quick && stale) return idx;
        if (++a->hi >= (quick ? 2u : 4u)) return n3_agc_stepped(a, now_us, idx - 1, again);
    } else if (cool && pk < up_thr && idx < max_idx) {
        a->hi = 0u;
        if (++a->lo >= up_cnt) return n3_agc_stepped(a, now_us, idx + 1, 0u);
    } else {
        a->hi = a->lo = 0u;
    }
    return idx;
}

static inline int n3_agc_step(struct n3_agc *a, unsigned long long now_us, unsigned pk, int idx, int locked)
{
    const unsigned up_thr = (idx <= 6) ? 70u : ((idx == 12) ? 90u : 115u);
    const unsigned up_cnt = (idx <= 6) ? 8u : 5u;
    const unsigned dn_thr = (idx >= 13) ? 750u : 850u;
    return n3_agc_decide(a, now_us, pk, idx, locked, N3_AGC_IDX_MAX, up_thr, up_cnt, dn_thr);
}

/* CH0 indices increase with attenuation. Use the contract's envelope thresholds
 * and keep the learned hot floor when climbing back toward the default. */
static inline int n3_agc_ch0(struct n3_agc *a, unsigned long long us, unsigned pk,
                             int idx, int locked, int floor_idx, int last, unsigned lo, unsigned hi)
{
    const int gain = last - idx;
    return last - n3_agc_decide(a, us, pk, gain, locked, last - floor_idx,
                                lo, gain <= 6 ? 8u : 5u, hi);
}

#endif /* ANALOG_N3_AGC_STEP_H */
