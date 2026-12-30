// SPDX-License-Identifier: AGPL-3.0-or-later
/* The idea and the numbers behind it are from fpvDROID's noise filter, by the same author; written anew in 8 bits. */
#include "grain.h"
#include <string.h>
#ifdef __ARM_NEON
#include <arm_neon.h>
#endif

#define CELLS (FIELD_W / 4)     /* it decides for 4 pixels at a time */
_Static_assert(FIELD_W % 32 == 0, "whole vectors");
#define HALF 63                 /* of 128: the most a pixel moves. Not 64: every odd difference was rounded up then, and the picture 0.4 codes brighter */
/* The noise as field_calm leaves it in f->tip (luma codes x4): up to FROM the picture is left as it is, from FULL on the filter
 * is all in */
#define FROM 4
#define FULL 6
/* The brightness's fine noise is 1.4 x the tip's behind field_calm and 2.3 x without it (measured on a still scene with
 * the receiver's noise added, C/N 10 to 28 dB). 1.6 x its square over 12 pixels is this x f->tip^2 / 8: */
#define NOISE_CALM 19
#define NOISE_BARE 51
_Static_assert(FULL * FULL * NOISE_CALM / 8 > HALF, "k of shares() fits 16 bits");

int g_grain;

#ifdef __ARM_NEON
/* The squares of what 16 pixels differ by, two and two added up. Cut at 127: four fit in 16 bits */
static inline uint16x8_t squares16(const uint8_t *a, const uint8_t *b)
{
    const uint8x16_t d = vminq_u8(vabdq_u8(vld1q_u8(a), vld1q_u8(b)), vdupq_n_u8(127));
    return vpaddq_u16(vmull_u8(vget_low_u8(d), vget_low_u8(d)), vmull_high_u8(d, d));
}
#endif

/* 128 x how far each cell goes from a to b: `most` where the squares of what is between them, over it and the cells next
 * to it, add up to `whole` or less, nothing from twice that on. */
static void shares(const uint8_t *a, const uint8_t *b, int whole, int most, uint8_t *share)
{
    uint16_t s[1 + CELLS + 1];
    const int k = most * 32768 / whole;
#ifdef __ARM_NEON
    for (int c = 0; c < CELLS; c += 8) vst1q_u16(s + 1 + c, vpaddq_u16(squares16(a + 4 * c, b + 4 * c), squares16(a + 4 * c + 16, b + 4 * c + 16)));
#else
    for (int c = 0; c < CELLS; c++) {
        int t = 0;
        for (int x = 4 * c; x < 4 * c + 4; x++) { int d = a[x] > b[x] ? a[x] - b[x] : b[x] - a[x]; d = d < 127 ? d : 127; t += d * d; }
        s[1 + c] = (uint16_t)t;
    }
#endif
    s[0] = s[1]; s[CELLS + 1] = s[CELLS];
#ifdef __ARM_NEON
    const uint16x8_t one = vdupq_n_u16((uint16_t)whole), two = vdupq_n_u16((uint16_t)(2 * whole));
    for (int c = 0; c < CELLS; c += 8) {
        const uint16x8_t t = vqaddq_u16(vqaddq_u16(vld1q_u16(s + c), vld1q_u16(s + c + 1)), vld1q_u16(s + c + 2));
        const int16x8_t w = vreinterpretq_s16_u16(vminq_u16(vqsubq_u16(two, t), one));
        vst1_u8(share + c, vmovn_u16(vreinterpretq_u16_s16(vqrdmulhq_n_s16(w, (int16_t)k))));
    }
#else
    for (int c = 0; c < CELLS; c++) {
        const int t = s[c] + s[c + 1] + s[c + 2], w = t >= 2 * whole ? 0 : t > whole ? 2 * whole - t : whole;
        share[c] = (uint8_t)((2 * w * k + 32768) >> 16);
    }
#endif
}

/* out: a moved towards b by those shares. It may be a or b */
static void move(const uint8_t *a, const uint8_t *b, const uint8_t *share, uint8_t *out)
{
#ifdef __ARM_NEON
    const uint8x16_t top = vdupq_n_u8(128);
    for (int x = 0; x < FIELD_W; x += 32) {
        const uint8x8_t s = vld1_u8(share + x / 4), s2 = vzip1_u8(s, s), s3 = vzip2_u8(s, s);
        const int8x16_t w[2] = { vreinterpretq_s8_u8(vcombine_u8(vzip1_u8(s2, s2), vzip2_u8(s2, s2))), vreinterpretq_s8_u8(vcombine_u8(vzip1_u8(s3, s3), vzip2_u8(s3, s3))) };
        uint8x16_t r[2];
        for (int h = 0; h < 2; h++) {   /* two at a time: one alone waits for its own product (llvm-mca, A55) */
            const uint8x16_t p = vld1q_u8(a + x + 16 * h);
            const int8x16_t d = vqsubq_s8(vreinterpretq_s8_u8(veorq_u8(vld1q_u8(b + x + 16 * h), top)), vreinterpretq_s8_u8(veorq_u8(p, top)));
            r[h] = vaddq_u8(p, vreinterpretq_u8_s8(vrshrn_high_n_s16(vrshrn_n_s16(vmull_s8(vget_low_s8(d), vget_low_s8(w[h])), 7), vmull_high_s8(d, w[h]), 7)));
        }
        vst1q_u8(out + x, r[0]); vst1q_u8(out + x + 16, r[1]);
    }
#else
    for (int x = 0; x < FIELD_W; x++) {
        int d = b[x] - a[x];
        d = d > 127 ? 127 : d < -128 ? -128 : d;
        out[x] = (uint8_t)(a[x] + ((d * share[x / 4] + 64) >> 7));
    }
#endif
}

/* (1 2 3 4 3 2 1) / 16: nothing is left at 3 MHz. In halving steps, rounded up and down by turns so that it does not darken */
static void soften(const uint8_t *y, uint8_t *out)
{
#ifdef __ARM_NEON
    for (int x = 0; x < FIELD_W; x += 16) {
#define AT(d) vld1q_u8(y + x + (d))
        const uint8x16_t c1 = vrhaddq_u8(AT(-1), AT(1)), c2 = vhaddq_u8(AT(-2), AT(2)), c3 = vhaddq_u8(AT(-3), AT(3));
        vst1q_u8(out + x, vrhaddq_u8(vhaddq_u8(vhaddq_u8(c3, c1), c1), vhaddq_u8(c2, AT(0))));
#undef AT
    }
#else
    for (int x = 0; x < FIELD_W; x++) {
        const int c1 = (y[x - 1] + y[x + 1] + 1) >> 1, c2 = (y[x - 2] + y[x + 2]) >> 1, c3 = (y[x - 3] + y[x + 3]) >> 1;
        out[x] = (uint8_t)(((((((c3 + c1) >> 1) + c1) >> 1) + ((c2 + y[x]) >> 1)) + 1) >> 1);
    }
#endif
}

void field_grain(grain_t *g, field_t *f, int line0, int line1)
{
    const int on = __atomic_load_n(&g_grain, __ATOMIC_RELAXED);
    const int per = __atomic_load_n(&g_calm, __ATOMIC_RELAXED) ? NOISE_CALM : NOISE_BARE;
    if (line0 == 0 || !on) g->above = 0;
    if (!on) return;
    uint8_t *y = g->y + GRAIN_EDGE, soft[FIELD_W], share[CELLS];
    for (int l = line0; l < line1; l++) {
        const int tip = f->tip[l], most = tip >= FULL ? HALF : (tip - FROM) * HALF / (FULL - FROM);
        if (most <= 0) { g->above = 0; continue; }
        int whole = tip * tip * per / 8;
        whole = whole > 32767 ? 32767 : whole;
        if (g->above) {
            shares(f->y[l], y, whole, most, share);
            move(f->y[l], y, share, y);
        } else memcpy(y, f->y[l], FIELD_W);
        g->above = 1;
        memset(g->y, y[0], GRAIN_EDGE);
        memset(y + FIELD_W, y[FIELD_W - 1], GRAIN_EDGE);
        soften(y, soft);
        shares(y, soft, whole, most, share);
        move(y, soft, share, f->y[l]);
    }
}
