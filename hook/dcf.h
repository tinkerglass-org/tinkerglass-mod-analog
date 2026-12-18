// SPDX-License-Identifier: GPL-3.0-or-later
/* Ported from analog-n3 sdr/s2_dcf.h (branch n3/zero-seize 4a5f3be, TamairNV, GPL-3.0-or-later; combined under AGPLv3 section 13). Circle-fit DC tracker per <=504-sample segment for the N3 CP FM8 stream; includes the 1 ms blanking-pulse handling. */
#ifndef S2_DCF_H
#define S2_DCF_H
#include <stdint.h>

/* DCF-BEGIN: complex DC (LO leakage) tracker by circle fit, ported from djAI (SkinyShark/djAI 73dd169),
 * generalised to a word stride (1-ant / dual MRC / dup2). Feeds the CP offload with one DC per segment.
 *
 * The receiver's DC offset is not constant: the radio firmware re-programs its DC compensation at every
 * 1 ms subframe (4 ms cycle), each time stepping the offset by up to a few hundred LSB, followed by
 * ~0.2 ms of settling. A mean of the samples cannot follow that (an FM carrier's mean is not the DC
 * unless the phase is spread evenly), and every residual acts as a carrier at the RX centre: a weave
 * pattern in the picture all the time and a dashed line plus a wavy band after each step.
 *
 * An FM carrier is a circle around the DC point, so the centre is fitted instead. For two samples on the
 * same circle 2*(z1 - z2).c = |z1|^2 - |z2|^2, which is linear in the centre c: probes every ~32
 * samples feed the 2x2 normal equations (27 / 37 samples in turn, so that no carrier frequency puts all
 * probes on one phase). Probes whose distance from the running DC is off the tracked radius are left
 * out: the channel filter turns fast video edges into amplitude dips that would pull the fit. Several
 * probes off, or the last ones of a chunk, mean the DC has stepped: the chunk is cut at the first probe
 * that left the old circle, so the samples before it keep the old DC, and the chunk behind it starts
 * with an ungated fit and a new radius. */
#define DCF_BLOCK  10u   /* chords needed for a fit */
#define DCF_JUMP   20    /* |dI| + |dQ| between a fit and the running DC that is taken over at once */
#define DCF_STEPD  30    /* same, for an ungated fit to count as a step */
#define DCF_HOT    6u    /* fits after a step that are taken over directly (settling) */
#define DCF_TAKE   512u  /* segment length: one fit per half line */
/* Circle tolerances on |z - c|^2 - r^2: r^2 >> SH + ADD. Gate = fit probes (SH - 1 while settling),
 * OFF = step search. ADD is the receiver noise term: noise spreads |z - c|^2 by ~2 r sigma, so at the N3's
 * small carrier (r 15..60 counts, sigma ~1.4) the relative term alone threw out good probes and cut on
 * noise. 256 ~ 3 sigma at r = 30; negligible on the G3 (r ~500+). tools/dcfsim/dcf_sim.py, 2026-12-12:
 * FM error at r = 30 / 15: 7.6 / 13.6 codes with 64, 6.0 / 10.9 with 256; test_dcf unchanged. */
#ifndef DCF_GATE_SH
#define DCF_GATE_SH 3u
#endif
#ifndef DCF_GATE_ADD
#define DCF_GATE_ADD 256u
#endif
#ifndef DCF_OFF_SH
#define DCF_OFF_SH 3u
#endif
#ifndef DCF_OFF_ADD
#define DCF_OFF_ADD 256u
#endif
#ifndef DCF_PA            /* probe spacing, alternately PA and PB samples (both odd) */
#define DCF_PA 27u
#define DCF_PB 37u
#endif
/* Tracker state, on the stream function's stack (zero-wait DTCM) */
typedef struct {
    int64_t  l[5];               /* chord sums: dx*dx, dx*dy, dy*dy, dx*dp, dy*dp */
    int32_t  px, py, sx, sy;     /* last probe; sums of the probes in the fit */
    uint32_t pp, have, n, nbad, carry, es, en, sp, ng;
    uint32_t r2;                 /* tracked radius^2, 0 = unknown */
    uint32_t hot, raw;           /* fits left that follow directly / chunks left with the gate open */
} dcf_t;

static void dcf_reset(dcf_t *st)
{
    volatile uint32_t *z = (volatile uint32_t *)(void *)st;
    for (uint32_t i = 0u; i < sizeof(*st) / 4u; i++) z[i] = 0u;
}

/* 64-bit helpers on 32-bit halves: no libgcc shift calls in the hook */
static uint32_t dcf_bits(int64_t v)
{
    uint32_t hi = (uint32_t)((uint64_t)v >> 32), lo = (uint32_t)v;
    if (hi) return 64u - (uint32_t)__builtin_clz(hi);
    return lo ? 32u - (uint32_t)__builtin_clz(lo) : 0u;
}

static int64_t dcf_asr(int64_t v, uint32_t s)
{
    uint32_t lo = (uint32_t)v;
    int32_t  hi = (int32_t)((uint64_t)v >> 32);
    if (s == 0u) return v;
    if (s >= 32u) {
        s -= 32u;
        lo = (uint32_t)(hi >> (s > 31u ? 31u : s));
        hi >>= 31;
    } else {
        lo = (lo >> s) | ((uint32_t)hi << (32u - s));
        hi >>= s;
    }
    return (int64_t)(((uint64_t)(uint32_t)hi << 32) | lo);
}

static int32_t dcf_div(int64_t n, int64_t det, int32_t e, uint32_t *ok)
{
    /* n * 2^e / det with 32-bit division: shift both down until they fit */
    uint32_t nb = dcf_bits(n < 0 ? -n : n);
    int32_t rn = (nb > 30u) ? (int32_t)(nb - 30u) : 0;
    if (rn < -e) rn = -e;
    int32_t rd = rn + e;
    uint32_t db = dcf_bits(det);
    if ((int32_t)db - rd > 30) { int32_t x = (int32_t)db - rd - 30; rn += x; rd += x; }
    int32_t N = (int32_t)dcf_asr(n, (uint32_t)rn);
    int32_t D = (int32_t)dcf_asr(det, (uint32_t)rd);
    if (D < 256) { *ok = 0u; return 0; }
    int32_t q = (N + (N < 0 ? -(D >> 1) : (D >> 1))) / D;
    if (q > 16383 || q < -16383) *ok = 0u;
    return q;
}

/* Centre of the circle from the chord sums; 0 = not solvable (too little arc or no signal) */
static __attribute__((noinline)) uint32_t dcf_solve(const int64_t *s, int32_t *ocx, int32_t *ocy)
{
    int64_t m = s[0] > s[2] ? s[0] : s[2];
    uint32_t sh = dcf_bits(m);
    sh = (sh > 30u) ? sh - 30u : 0u;
    int32_t a = (int32_t)dcf_asr(s[0], sh), b = (int32_t)dcf_asr(s[1], sh), c = (int32_t)dcf_asr(s[2], sh);
    int64_t ac  = (int64_t)a * c;
    int64_t det = ac - (int64_t)b * b;
    if (det <= 0 || det < (int64_t)((uint64_t)ac >> 3)) return 0u;
    int64_t mb = s[3] < 0 ? -s[3] : s[3];
    int64_t t  = s[4] < 0 ? -s[4] : s[4];
    if (t > mb) mb = t;
    uint32_t shb = dcf_bits(mb);
    shb = (shb > 30u) ? shb - 30u : 0u;
    int32_t u = (int32_t)dcf_asr(s[3], shb), v = (int32_t)dcf_asr(s[4], shb);
    /* c = N / det / 2, with |z|^2 kept >> 4 and the sums scaled by sh / shb */
    int32_t e = (int32_t)shb - (int32_t)sh + 3;
    uint32_t ok = 1u;
    *ocx = dcf_div((int64_t)u * c - (int64_t)v * b, det, e, &ok);
    *ocy = dcf_div((int64_t)a * v - (int64_t)b * u, det, e, &ok);
    return ok;
}

/* 1 = the sample is not on the circle (cx, cy, r2) */
static uint32_t dcf_off(uint32_t w, int32_t cx, int32_t cy, uint32_t r2)
{
    int32_t di = (int16_t)(w & 0xffffu) - cx;
    int32_t dq = (int16_t)(w >> 16) - cy;
    uint32_t d2 = (uint32_t)(di * di) + (uint32_t)(dq * dq);
    uint32_t e = (d2 > r2) ? d2 - r2 : r2 - d2;
    return (e > (r2 >> DCF_OFF_SH) + DCF_OFF_ADD) ? 1u : 0u;
}

/* 1 = the sample is far outside the circle around (cx, cy): |dI| + |dQ| above lim (see far_lim in dcf_update) */
static uint32_t dcf_far(uint32_t w, int32_t cx, int32_t cy, uint32_t lim)
{
    int32_t di = (int16_t)(w & 0xffffu) - cx;
    int32_t dq = (int16_t)(w >> 16) - cy;
    if (di < 0) di = -di;
    if (dq < 0) dq = -dq;
    return ((uint32_t)(di + dq) > lim) ? 1u : 0u;
}

/* First sample of the chunk that is no longer on the circle (cx, cy, r2): the first probe off the
 * circle with three of the next four off as well. n_samps = none. */
static __attribute__((noinline)) uint32_t dcf_find_step(const uint32_t *src, uint32_t ws, uint32_t n_samps,
                                                        int32_t cx, int32_t cy, uint32_t r2)
{
    for (uint32_t k = 0u; k < n_samps; k += 8u) {
        if (!dcf_off(src[k * ws], cx, cy, r2)) continue;
        uint32_t more = 0u, seen = 0u;
        for (uint32_t j = k + 8u; j < n_samps && seen < 4u; j += 8u, seen++)
            more += dcf_off(src[j * ws], cx, cy, r2);
        if (more >= 3u || (seen < 4u && more == seen)) return (k >= 8u) ? k - 8u : 0u;
    }
    return n_samps;
}

/* Blanking pulses. On the N3 the receiver output is replaced for about 32 samples at every 1 ms subframe
 * (14 samples at some half subframes): a constant far outside the carrier circle, after which the stream is
 * back on the old circle with the old DC (raw I/Q ring dumps, 2026-12-15/16). That is not a DC step. Taken
 * as one, it cost a wrong DC for the next 512..2500 samples: the dotted streak after each dash.
 * A pulse puts 1 or 2 probes far outside the circle, so up to DCF_PULSE_PROBES far probes in a chunk are
 * pulses: left out of every fit, and the DC stays. More than that is the carrier itself on a circle that
 * has moved by about its own radius (a step as large as the signal): bad probes, as before.
 * (A scan for short far runs told the two apart no better on the dumps and did not fit the AP ITCM hole.) */
#define DCF_PULSE_PROBES 3u
/* The pulse is how a re-programming of the DC compensation starts: the new DC holds from its end. A cut
 * therefore lands on the start of a pulse, and the first DCF_PULSE_SKIP samples behind a cut are not probed. */
#define DCF_PULSE_SKIP 40u

/* Chord sums over all probes of a chunk, no radius gate (after a step or without a known radius). Probes
 * above the far limit lim around (cx, cy) are blanking pulses and are left out (lim = 0xffffffff: none). */
static __attribute__((noinline)) uint32_t dcf_fit_raw(const uint32_t *src, uint32_t ws, uint32_t n_samps,
                                                      int32_t cx, int32_t cy, uint32_t lim,
                                                      int32_t *ocx, int32_t *ocy)
{
    int64_t l[5];
    l[0] = 0; l[1] = 0; l[2] = 0; l[3] = 0; l[4] = 0;
    int32_t px = 0, py = 0;
    uint32_t pp = 0u, n = 0u, hv = 0u;
    const uint32_t pa = DCF_PA, pb = DCF_PB;      /* read once: DCF_PA may be a live setting */
    for (uint32_t k = 0u; k < n_samps; k += (k & 1u) ? pb : pa) {
        uint32_t w = src[k * ws];
        if (dcf_far(w, cx, cy, lim)) continue;
        int32_t x = (int16_t)(w & 0xffffu), y = (int16_t)(w >> 16);
        uint32_t p = ((uint32_t)(x * x) + (uint32_t)(y * y)) >> 4;
        if (hv) {
            int32_t dx = x - px, dy = y - py, dp = (int32_t)(p - pp);
            l[0] += (int64_t)dx * dx; l[1] += (int64_t)dx * dy; l[2] += (int64_t)dy * dy;
            l[3] += (int64_t)dx * dp; l[4] += (int64_t)dy * dp;
            n++;
        }
        px = x; py = y; pp = p; hv = 1u;
    }
    return (n >= DCF_BLOCK) ? dcf_solve(l, ocx, ocy) : 0u;
}

/* Probes the chunk about to be demodulated (n_samps samples, ws words apart), updates the DC estimate
 * and the envelope mean_abs, returns the DC as packed int16 I | Q << 16.
 * *o_cut (optional): != 0 -> demodulate only this many samples with the returned DC, a DC step follows. */
static __attribute__((noinline)) uint32_t dcf_update(
    const uint32_t *src, uint32_t ws, uint32_t n_samps, dcf_t *st,
    int32_t *io_dc_i_q10, int32_t *io_dc_q_q10, uint32_t *io_mean_abs, uint32_t *o_cut)
{
    int32_t dci = *io_dc_i_q10 >> 10, dcq = *io_dc_q_q10 >> 10;
    uint32_t k = st->carry, n = st->n, nbad = st->nbad, have = st->have, pp = st->pp;
    int32_t px = st->px, py = st->py, sx = st->sx, sy = st->sy;
    uint32_t es = st->es, en = st->en, sp = st->sp, ng = st->ng;
    uint32_t hot = st->hot, raw = st->raw, r2 = st->r2, tail = 0u, nfar = 0u;
    /* blanking-pulse limit on |dI| + |dQ|: 3.5 x the envelope mean_abs (~0.64 r, so ~2.2 r; a sample on the
     * circle reaches 1.41 r). From the envelope and not from r2, because r2 is unknown in every chunk after a
     * level change, and an ungated pulse probe wrecks that chunk's fit. None without an envelope. */
    const uint32_t ma0 = io_mean_abs ? *io_mean_abs : 0u;
    const uint32_t far_lim = ma0 ? (ma0 * 7u >> 1) + 16u : 0xffffffffu;
    /* radius gate: 6 % (12 % while the offset settles), open without a known radius */
    const uint32_t gate = (raw == 0u && r2 != 0u) ? (r2 >> (hot ? DCF_GATE_SH - 1u : DCF_GATE_SH)) + DCF_GATE_ADD
                                                  : 0xffffffffu;
    int64_t l0 = st->l[0], l1 = st->l[1], l2 = st->l[2], l3 = st->l[3], l4 = st->l[4];
    const uint32_t pa = DCF_PA, pb = DCF_PB;      /* read once: DCF_PA may be a live setting */
    for (; k < n_samps; k += (k & 1u) ? pb : pa) {
        uint32_t w = src[k * ws];
        int32_t x = (int16_t)(w & 0xffffu);
        int32_t y = (int16_t)(w >> 16);
        int32_t di = x - dci, dq = y - dcq;
        uint32_t d2 = (uint32_t)(di * di) + (uint32_t)(dq * dq);
        /* far outside a known circle: a blanking pulse, kept out of the fit even while the gate is open */
        if (di < 0) di = -di;
        if (dq < 0) dq = -dq;
        const uint32_t l1n = (uint32_t)(di + dq);         /* |dI| + |dQ|: far test and envelope */
        const uint32_t far = (l1n > far_lim) ? 1u : 0u;
        if (!far && ((d2 > r2) ? d2 - r2 : r2 - d2) <= gate) {
            uint32_t p = ((uint32_t)(x * x) + (uint32_t)(y * y)) >> 4;
            if (have) {
                int32_t dx = x - px, dy = y - py, dp = (int32_t)(p - pp);
                l0 += (int64_t)dx * dx;
                l1 += (int64_t)dx * dy;
                l2 += (int64_t)dy * dy;
                l3 += (int64_t)dx * dp;
                l4 += (int64_t)dy * dp;
                n++;
            }
            have = 1u; px = x; py = y; pp = p;
            sx += x; sy += y; sp += p >> 4; ng++;
            tail = 0u;
        } else {
            if (far) nfar++;                              /* pulse or step: settled after the loop */
            else nbad++;
            tail++;
        }
        if (io_mean_abs) {
            es += l1n;
            if (++en >= 8u) {
                uint32_t ma = es >> 4;
                uint32_t cur = *io_mean_abs;
                *io_mean_abs = cur ? ((cur * 7u + ma) >> 3) : ma;
                es = 0u; en = 0u;
            }
        }
    }
    uint32_t carry = k - n_samps, cut = 0u;
    uint32_t plim = far_lim;                              /* far limit of the raw fit: skips the pulses */
    if (nfar > DCF_PULSE_PROBES) {
        nbad += nfar;
        plim = 0xffffffffu;                               /* not pulses: the raw fit takes every probe */
    }
    if (n + nbad >= DCF_BLOCK) {
        int32_t lx = 0, ly = 0;
        uint32_t fitted = 0u, stepped = 0u;
        if (nbad >= 4u || tail >= 2u) {
            /* probes off the circle: the DC stepped (or the level changed, or there is no carrier) */
            /* no cut search in a chunk with pulses: it would cut at the pulse */
            uint32_t c = (o_cut && n_samps >= 128u && (nfar == 0u || plim == 0xffffffffu))
                       ? (dcf_find_step(src, ws, n_samps, dci, dcq, r2) & ~7u) : 0u;
            if (c >= 64u && c < (n_samps & ~7u)) {
                cut = c;                                  /* old DC up to the step, restart behind it */
                carry = DCF_PULSE_SKIP; have = 0u;        /* and behind the blanking pulse the step starts with */
                stepped = 1u;
            } else if (dcf_fit_raw(src, ws, n_samps, dci, dcq, plim, &lx, &ly)) {
                int32_t jx = lx - dci; if (jx < 0) jx = -jx;
                int32_t jy = ly - dcq; if (jy < 0) jy = -jy;
                if (jx + jy > DCF_STEPD) {
                    *io_dc_i_q10 = lx * 1024;
                    *io_dc_q_q10 = ly * 1024;
                    stepped = 1u;
                } else if (nbad >= 4u && n < DCF_BLOCK) {
                    /* Radius changed (AGC step or fade) without DC moving: clear r2 so next block re-locks */
                    r2 = 0u;
                }
            } else if (nbad >= 4u) {
                /* Step already active at chunk start and dcf_fit_raw could not solve (small
                 * remainder chunk < ~350 samples, ANT-B without o_cut, or slow-rotating arc):
                 * clear r2 and re-open the gate so the next block fits instead of deadlocking
                 * on the old circle until the next 1 ms subframe. */
                have = 0u;
                stepped = 1u;
            }
        }
        if (stepped) {
            /* a second step right behind one: no clean carrier, leave the gate open for a while */
            if (hot >= DCF_HOT - 1u) raw = 32u;
            hot = DCF_HOT;
            r2 = 0u;                                      /* next chunk: ungated fit, then its radius */
        } else {
            if (n >= DCF_BLOCK) {
                int64_t l[5];
                l[0] = l0; l[1] = l1; l[2] = l2; l[3] = l3; l[4] = l4;
                if (dcf_solve(l, &lx, &ly)) {
                    int32_t jx = lx - dci; if (jx < 0) jx = -jx;
                    int32_t jy = ly - dcq; if (jy < 0) jy = -jy;
                    uint32_t sh = 2u;
                    if (hot) { hot--; sh = 0u; }
                    else if (jx + jy > DCF_JUMP) { sh = 0u; }
                    *io_dc_i_q10 += ((lx * 1024) - *io_dc_i_q10) >> sh;
                    *io_dc_q_q10 += ((ly * 1024) - *io_dc_q_q10) >> sh;
                    fitted = 1u;
                }
            }
            if (raw) raw--;
        }
        if (!cut) { dci = *io_dc_i_q10 >> 10; dcq = *io_dc_q_q10 >> 10; }
        if (fitted && ng) {
            /* mean |z - c|^2 of the fitted probes around the DC in use */
            int32_t mx = sx / (int32_t)ng, my = sy / (int32_t)ng;
            int32_t rr = (int32_t)((sp / ng) << 8) - 2 * (dci * mx + dcq * my) + dci * dci + dcq * dcq;
            if (rr > 0) r2 = (r2 && !hot) ? r2 - (r2 >> 2) + ((uint32_t)rr >> 2) : (uint32_t)rr;
        }
        l0 = l1 = l2 = l3 = l4 = 0;
        n = 0u; nbad = 0u;
        sx = 0; sy = 0; sp = 0u; ng = 0u;
    }
    if (o_cut) *o_cut = cut;
    st->l[0] = l0; st->l[1] = l1; st->l[2] = l2; st->l[3] = l3; st->l[4] = l4;
    st->carry = carry; st->n = n; st->nbad = nbad; st->have = have;
    st->px = px; st->py = py; st->pp = pp;
    st->sx = sx; st->sy = sy; st->sp = sp; st->ng = ng;
    st->es = es; st->en = en; st->r2 = r2;
    st->hot = hot; st->raw = raw;
    return ((uint32_t)(uint16_t)(int16_t)dci) | ((uint32_t)(uint16_t)(int16_t)dcq << 16);
}

/**
 * Tells the tracker of a second lane that the first lane cut the chunk at a DC step: both receivers are
 * re-programmed at the same sample, so this lane's next chunk starts with the blanking pulse as well.
 * @param st  tracker state of the lane that got no cut of its own
 */
static inline void dcf_note_cut(dcf_t *st)
{
    st->carry = DCF_PULSE_SKIP;
    st->have = 0u;
}
/* DCF-END */

#endif /* S2_DCF_H */
