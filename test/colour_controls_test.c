// SPDX-License-Identifier: AGPL-3.0-or-later
#define CVBS_OUT_YUV
#include "../view/fm_cvbs_demod.c"
#include <assert.h>
#include <stdio.h>

static fm_cvbs_demod_t d;
static const cvbs_colour_t neutral = {0};

static void curves(void) {
    px_out_t row = { d.out_y[0], d.out_c[0][0], d.out_c[1][0] };
    for (int contrast = -20; contrast <= 20; contrast += 40)
        for (int shadow = -16; shadow <= 16; shadow += 32)
            for (int light = -16; light <= 16; light += 32) {
                fm_cvbs_colour(&d, &(cvbs_colour_t){.contrast=contrast, .shadows=shadow, .highlights=light, .saturation=50});
                for (int i = 16; i <= 235; i++) {
                    assert(d.tone[i] >= 16 && d.tone[i] <= (TG_TUNE_LAYOUT == 2 ? 255 : 235));
                    assert(i == 16 || d.tone[i] >= d.tone[i-1]);
                }
#if TG_TUNE_LAYOUT == 2
                /* the N3 knee's 236-255 (100-110 IRE) keeps its steps: rising, not flattened at 235 */
                for (int i = 236; i <= 255; i++) assert(d.tone[i] >= d.tone[i-1]);
                if (contrast <= 0) assert(d.tone[255] > d.tone[235]);
#endif
                assert(d.saturation[16] == 16 && d.saturation[240] == 240 && d.saturation[128] == 128);
            }
    fm_cvbs_colour(&d, &(cvbs_colour_t){.shadows=10, .highlights=-10, .saturation=-100});
    row.y[0] = 16; row.y[1] = 71; row.y[2] = 180; row.y[3] = 235;
    memset(row.cb, 56, 320); memset(row.cr, 200, 320);
    grade_line(&d, row);
    assert(row.y[0] == 16 && row.y[1] == 81 && row.y[2] == 170 && row.y[3] == 235);
    for (int i = 0; i < 320; i++) assert(row.cb[i] == 128 && row.cr[i] == 128);
    fm_cvbs_colour(&d, &neutral);
    row.y[1] = 71; row.cb[0] = 55;
    grade_line(&d, row);
    assert(row.y[1] == 71 && row.cb[0] == 55);
}

/* Black level and midtones: both ends stay, black moves down to 16, the middle greys move the way asked */
static void levels(void) {
    for (int black = 0; black <= 32; black += 2)
        for (int mid = -20; mid <= 20; mid += 5) {
            fm_cvbs_colour(&d, &(cvbs_colour_t){.black=black, .midtones=mid});
            assert(d.tone[16] == 16 && d.tone[235] == 235 && d.tone[16 + black] == 16);
            for (int i = 17; i <= 255; i++) assert(d.tone[i] >= d.tone[i-1]);
            assert(!(black || mid) == !d.tone_active);
        }
    fm_cvbs_colour(&d, &(cvbs_colour_t){.midtones=-15});
    assert(d.tone[125] < 115 && d.tone[200] < 200 && d.tone[200] > 190);
    fm_cvbs_colour(&d, &(cvbs_colour_t){.midtones=15});
    assert(d.tone[125] > 135);
    /* the measured milky DVR picture: black at 30 becomes 16, the overcast sky at 170 comes down a little */
    fm_cvbs_colour(&d, &(cvbs_colour_t){.black=14, .midtones=-15});
    assert(d.tone[30] == 16 && d.tone[170] >= 150 && d.tone[170] <= 162 && d.tone[235] == 235);
    fm_cvbs_colour(&d, &neutral);
    assert(!d.tone_active);
}

static int index_at(int si, int x) {
    return d.pc_base[si][x/8] + d.pc_idx[si][x/8][2*(x%8)] / 2;
}

static void alignment(void) {
    for (int si = 0; si < 2; si++) {
        int original[640];
        for (int x = 0; x < 640; x++) original[x] = index_at(si, x);
        for (int shift = -4; shift <= 4; shift++) {
            fm_cvbs_colour(&d, &(cvbs_colour_t){.shift=shift});
            for (int x = 0; x < 640; x++) {
                int src = x - shift;
                assert(index_at(si, x) == original[src < 0 ? 0 : src > 639 ? 639 : src]);
                assert(index_at(si, x) < d.c_n[si]);
            }
        }
        fm_cvbs_colour(&d, &neutral);
        for (int x = 0; x < 640; x++) assert(index_at(si, x) == original[x]);
    }
}

static void filters(void) {
    int16_t r[16], g[16], b[16], y[64] = {0};
    fm_cvbs_colour(&d, &(cvbs_colour_t){.preserve_hue=1, .reduce_rainbows=1});
    d.wk_core = 7; d.wk_down = 1; d.wk_across = 2;
    for (int i = 0; i < 16; i++) { r[i] = 73*5; b[i] = 130*15; }
    weak_chroma(&d, 16, r, g, b);
    assert(r[8] > 0 && r[8] < 73*5 && abs(390*r[8] - 73*b[8]) <= 232);
    y[8] = 4000;
    for (int n = 0; n < 3; n++) {
        d.line_ctr++;
        const int sign = n == 1 ? -1 : 1;
        for (int i = 0; i < 16; i++) { r[i] = 730*sign; b[i] = 1300*sign; g[i] = 0; }
        reduce_rainbows(&d, 16, r, g, b, y, 64, 1.0f);
        assert(r[2] == (n ? 0 : 730) && b[2] == (n ? 0 : 1300));
        assert(r[4] == 730*sign && b[4] == 1300*sign);
    }
    fm_cvbs_skip(&d, 50);
    assert(!d.rainbow_valid);
    d.rainbow_valid = 1;
    fm_cvbs_colour(&d, &neutral);
    assert(!d.rainbow_valid);
}

int main(void) {
    fm_cvbs_init(&d, 15360000, 1);
    curves();
    levels();
    alignment();
    filters();
    puts("colour controls: ok");
    return 0;
}
