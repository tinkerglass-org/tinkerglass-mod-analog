// SPDX-License-Identifier: AGPL-3.0-or-later
/* Compare the AArch64 line kernels with their scalar definitions. */
#include <assert.h>
#include <stdio.h>
#define CVBS_OUT_YUV 1
#include "../view/fm_cvbs_demod.c"

#if CVBS_NEON
static uint32_t rng = 0x3970a21bu;
static int16_t sample(void)
{
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return (int16_t)rng;
}

static void sync_filters(void)
{
    int16_t x[CVBS_BLOCK], m[CVBS_BLOCK / 4 + 3] = {INT16_MIN, -3, INT16_MAX};
    int16_t got[CVBS_BLOCK / 4], hist[3];
    memcpy(hist, m, sizeof hist);
    for (int trial = 0; trial < 64; trial++) {
        for (int n = 16; n <= CVBS_BLOCK; n += 16) {
            for (int i = 0; i < n; i++) x[i] = trial ? sample() : (i & 1 ? INT16_MIN : INT16_MAX);
            sync_filter4(hist, x, n, got);
            for (int i = 0; i < n; i += 4) {
                const int j = 3 + i / 4;
                m[j] = (int16_t)hadd16(hadd16(x[i], x[i+1]), hadd16(x[i+2], x[i+3]));
                assert(got[i/4] == hadd16(hadd16(m[j], m[j-1]), hadd16(m[j-2], m[j-3])));
            }
            memcpy(m, m + n / 4, sizeof hist);
            assert(!memcmp(m, hist, sizeof hist));
        }
    }
    /* A group with a single outlier contributes none of its samples. */
    for (int stop = 0; stop <= 32; stop++) {
        for (int i = 0; i < 32; i++) x[i] = i == stop ? -1001 : 1000;
        int32_t sum;
        assert(sync_idle_run(x, 4, -1000, 1000, &sum) == stop / 8);
        assert(sum == 8000 * (stop / 8));
    }
}

static void box_means(void)
{
    int16_t x[CVBS_CHROMA_MAX + 1], ref[CVBS_CHROMA_MAX + 16];
    for (int n = 2; n <= 8; n *= 2) {
        for (int cn = 1; cn <= CVBS_CHROMA_MAX; cn++) {
            for (int i = 0; i < cn; i++) x[i] = sample();
            int len = cn + 2 * (n - 1);
            for (int i = 0; i < len; i++) {
                const int j = i - (n - 1);
                ref[i] = x[j < 0 ? 0 : j >= cn ? cn - 1 : j];
            }
            for (int pass = 0; pass < 2; pass++) {
                for (int step = 1; step < n; step *= 2) {
                    len -= step;
                    for (int i = 0; i < len; i++) ref[i] = (int16_t)rhadd16(ref[i], ref[i+step]);
                }
            }
            x[cn] = 12345;
            weak_box(x, cn, n);
            assert(x[cn] == 12345 && !memcmp(x, ref, cn * sizeof *x));
        }
    }
}

static void comb_filter(void)
{
    for (int i = 0; i < 4096; i++) {
        int16_t x[16], h[4], got[8];
        for (int j = 0; j < 16; j++) x[j] = sample();
        for (int j = 0; j < 4; j++) h[j] = sample();
        vst1q_s16(got, comb_fir8(vld1q_s16(x), vld1q_s16(x + 8), vld1_s16(h)));
        for (int j = 0; j < 8; j++) {
            int32_t a[4] = {q15mul(x[j+3], h[0])};
            for (int k = 1; k <= 3; k++) a[k] = q15mul(hadd16(x[j+3-k], x[j+3+k]), h[k]);
            assert(got[j] == qadd16(x[j+3], qadd16(qadd16(a[0], a[1]), qadd16(a[2], a[3]))));
        }
    }
}

static void pixels(void)
{
    static fm_cvbs_demod_t d;
    int16_t y[CVBS_LINE_MAX], r[CVBS_CHROMA_MAX], g[CVBS_CHROMA_MAX], b[CVBS_CHROMA_MAX];
    uint8_t row[2][2 * CVBS_OUT_W];
    const uint32_t rates[] = {12288000, 15360000, 21999999, 22000000, 24000000};
    for (unsigned k = 0; k < sizeof rates / sizeof *rates; k++) {
        fm_cvbs_init(&d, rates[k], 1);
        for (int s = 0; s < 2; s++) {
            assert(d.px_simd[s] && d.c_n[s] > 0);
            for (int ph = 0; ph < CVBS_PX_PHASES; ph++) {
                for (int j = 0; j < CVBS_LINE_MAX; j++) y[j] = sample();
                for (int j = 0; j < CVBS_CHROMA_MAX; j++) {
                    r[j] = sample(); g[j] = sample(); b[j] = sample();
                }
                px_cfg_t c = {d.px_base[s][ph], d.px_idx[s][ph], d.px_w[s][ph],
                              d.pc_base[s], d.pc_idx[s], sample(), ph, 31161, 0};
                for (int colour = 0; colour <= 1; colour++) {
                    for (int i = 0; i < 2; i++) {
                        c.simd = i;
                        px_out_t out = {row[i], row[i] + CVBS_OUT_W, row[i] + 3 * CVBS_OUT_W / 2};
                        pixels_line(y, &c, colour ? r : NULL, g, b, out);
                    }
                    assert(!memcmp(row[0], row[1], sizeof row[0]));
                }
            }
        }
    }
}
#endif

int main(void)
{
#if CVBS_NEON
    sync_filters();
    box_means();
    comb_filter();
    pixels();
    puts("NEON line kernels match scalar references");
#else
    puts("AArch64 NEON required");
#endif
    return 0;
}
