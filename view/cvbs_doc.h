// SPDX-License-Identifier: GPL-3.0-or-later
// From TamairNV/analog-n3, sdr/cvbs/cvbs_doc.h at 4a5f3be. See LICENSE.analog-n3.
/* cvbs_doc.h - dropout compensator for the receiver's periodic blanking pulses (N3 Sparrow2, 15.36 MSPS).
 *
 * At every 1 ms subframe the N3 receiver replaces its output for about 32 samples (2 us) with something that
 * is not the video (raw I/Q ring dumps, 2026-12-16: a constant far off the carrier circle). In the FM stream
 * that is a spike, ~30 flat samples and a spike: a short dark or grey dash, 16 per field, at a position that
 * rolls through the picture. The samples are lost in the radio, so they are concealed here, as a video
 * recorder conceals tape dropouts: each one is replaced by the sample a whole number of lines earlier.
 *
 * The pulses keep an exact phase in the sample count (period fs / 1000), so nothing has to be detected per
 * pulse. The phases are learned: one period in every DOC_DUTY is compared with the line before, the misses
 * are counted per 4-sample phase bin, and bins that miss far more often than the rest become windows. The
 * windows are then patched in every period, before the decoder sees the samples.
 *
 * Shared by the daemon (bb_ring_push) and cvbs_replay. Header only, freestanding, one writer thread. */
#ifndef CVBS_DOC_H
#define CVBS_DOC_H

#include <stdint.h>

#define DOC_PERIOD_MAX 15360u            /* samples per 1 ms at 15.36 MSPS */
#define DOC_BIN_SH     2u                /* 4 samples per phase bin */
#define DOC_BINS       (DOC_PERIOD_MAX >> DOC_BIN_SH)
#define DOC_DUTY       4u                /* learn on 1 period in 4 */
#define DOC_EVAL       64u               /* learned periods per evaluation (256 ms of signal) */
#define DOC_DEV        22                /* |x - line before| that counts as a miss (FM codes) */
#define DOC_AGREE      10                /* the two lines before must agree within this */
#define DOC_MIN_HITS   6u                /* misses per evaluation for a bin to be hot (>= 9 % of the periods) */
#define DOC_GAP        14u               /* bins: hot bins this close together form one window */
#define DOC_WIN_MAX    24u               /* bins: longest window (96 samples); longer is picture content */
#define DOC_PAD        1u                /* bins added on each side of a window */
#define DOC_HOLD       4u                /* evaluations a window survives without being seen again (1 s) */
#define DOC_WINS       8u                /* windows patched per period */

typedef struct {
    uint32_t period;                     /* samples per 1 ms, 0 = off */
    uint32_t n_learn;                    /* periods learned since the last evaluation */
    uint64_t pos;                        /* absolute position handled so far */
    uint16_t hist[DOC_BINS];             /* misses per phase bin */
    uint8_t  mask[DOC_BINS];             /* > 0: bin is patched; counts down DOC_HOLD evaluations */
    uint32_t n_win;                      /* windows in win[] */
    uint32_t n_mask;                     /* masked bins (telemetry) */
    uint32_t win[DOC_WINS][2];           /* patched phase ranges [start, end) in samples, ascending */
    uint64_t patched;                    /* samples patched (telemetry) */
} cvbs_doc_t;

/**
 * Resets the compensator (stream start, retune, sample rate change).
 * @param d      state
 * @param fs_hz  sample rate; the compensator stays off unless 1 ms is a whole number of 4-sample bins
 *               that fits the tables
 */
static void cvbs_doc_reset(cvbs_doc_t *d, uint32_t fs_hz)
{
    volatile uint8_t *z = (volatile uint8_t *)(void *)d;
    for (uint32_t i = 0u; i < sizeof(*d); i++) z[i] = 0u;
    const uint32_t p = fs_hz / 1000u;
    if (p * 1000u == fs_hz && p <= DOC_PERIOD_MAX && (p & ((1u << DOC_BIN_SH) - 1u)) == 0u) d->period = p;
}

/* Turns the miss counts of the last DOC_EVAL periods into windows */
static void cvbs_doc_eval(cvbs_doc_t *d)
{
    const uint32_t nb = d->period >> DOC_BIN_SH;
    uint32_t total = 0u;
    for (uint32_t b = 0u; b < nb; b++) total += d->hist[b];
    /* hot: far above the mean bin (picture content spreads evenly over the phases) */
    uint32_t thr = (total * 8u) / nb + 1u;
    if (thr < DOC_MIN_HITS) thr = DOC_MIN_HITS;
    for (uint32_t b = 0u; b < nb; b++) if (d->mask[b]) d->mask[b]--;
    /* Start after a cold gap so a cluster across phase zero is measured once. */
    uint32_t start = 0u, cold = 0u;
    while (start < nb && cold < DOC_GAP)
        cold = d->hist[start++] < thr ? cold + 1u : 0u;
    for (uint32_t b = start; cold == DOC_GAP && b < start + nb; b++) {
        if (d->hist[b % nb] < thr) continue;
        uint32_t e = b;
        for (uint32_t k = b + 1u; k < start + nb && k <= e + DOC_GAP; k++)
            if (d->hist[k % nb] >= thr) e = k;
        if (e - b + 1u <= DOC_WIN_MAX)
            for (uint32_t j = b; j <= e + 2u * DOC_PAD; j++)
                d->mask[(j + nb - DOC_PAD) % nb] = DOC_HOLD;
        b = e;
    }
    /* the mask as a short list of sample ranges, so that patching costs nothing outside the windows */
    uint32_t nm = 0u, nw = 0u;
    for (uint32_t b = 0u; b < nb; b++) {
        d->hist[b] = 0u;
        if (!d->mask[b]) continue;
        nm++;
        if (b == 0u || !d->mask[b - 1u]) {
            if (nw < DOC_WINS) d->win[nw][0] = b << DOC_BIN_SH;
            nw++;
        }
        if (nw <= DOC_WINS) d->win[nw - 1u][1] = (b + 1u) << DOC_BIN_SH;
    }
    d->n_mask = nm;
    d->n_win = (nw < DOC_WINS) ? nw : DOC_WINS;
    d->n_learn = 0u;
}

/**
 * Handles the samples [d->pos, wr) that were just written to the ring: learns on them and patches the
 * windows. Call before the decoder may read them.
 * @param d         state
 * @param ring      ring base (the patch is written in place)
 * @param rmask     ring size - 1
 * @param wr        samples [.., wr) are written
 * @param floor     nothing before this is valid
 * @param line_q8   line length in samples, Q8 (0 = decoder not locked: learn nothing, patch nothing)
 * @param lines     lines to reach back for a patch: 2 for NTSC, 4 for PAL (same chroma phase)
 */
static void cvbs_doc_run(cvbs_doc_t *d, uint8_t *ring, uint64_t rmask, uint64_t wr, uint64_t floor,
                         uint32_t line_q8, uint32_t lines)
{
    const uint32_t P = d->period;
    if (P == 0u || line_q8 == 0u || wr <= d->pos) { d->pos = wr; return; }
    if (d->pos < floor || wr - d->pos > rmask / 2u) d->pos = floor > wr - rmask / 2u ? floor : wr - rmask / 2u;
    const uint32_t L = (line_q8 + 128u) >> 8;                 /* compare with the line before */
    const uint32_t dq8 = line_q8 * lines;                     /* patch source, Q8 samples back */
    const uint32_t D = dq8 >> 8, f = dq8 & 255u;
    uint64_t i = d->pos;
    if (i < floor + D + 2u) i = floor + D + 2u;               /* both need valid samples behind them */
    for (; i < wr; ) {
        const uint32_t ph = (uint32_t)(i % P);
        const uint64_t per = i / P;
        uint64_t end = i - ph + P;                            /* end of this period */
        if (end > wr) end = wr;
        if (per % DOC_DUTY == 0u) {
            uint32_t q = ph;                                  /* phase of sample j */
            for (uint64_t j = i; j < end; j++, q++) {
                const int a = (int8_t)ring[j & rmask];
                const int u = (int8_t)ring[(j - L) & rmask];
                const int v = (int8_t)ring[(j - 2u * L) & rmask];
                int e = a - u, g = u - v;
                if (e < 0) e = -e;
                if (g < 0) g = -g;
                if (e > DOC_DEV && g < DOC_AGREE) {
                    uint16_t *h = &d->hist[q >> DOC_BIN_SH];
                    if (*h < 0xffffu) (*h)++;
                }
            }
            if (end - (i - ph) == P && ++d->n_learn >= DOC_EVAL) cvbs_doc_eval(d);
        }
        const uint64_t base = i - ph;                         /* first sample of this period */
        for (uint32_t w = 0u; w < d->n_win; w++) {
            uint64_t a = base + d->win[w][0], b = base + d->win[w][1];
            if (a < i) a = i;
            if (b > end) b = end;
            for (uint64_t j = a; j < b; j++) {
                const int s0 = (int8_t)ring[(j - D) & rmask];
                const int s1 = (int8_t)ring[(j - D - 1u) & rmask];
                ring[j & rmask] = (uint8_t)(int8_t)((s0 * (int)(256u - f) + s1 * (int)f + 128) >> 8);
            }
            if (b > a) d->patched += b - a;
        }
        i = end;
    }
    d->pos = wr;
}

#endif /* CVBS_DOC_H */
