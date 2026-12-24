// SPDX-License-Identifier: AGPL-3.0-or-later
// cc -O2 -std=c11 -DCVBS_OUT_YUV simulator/lab/stream/display{,_test}.c view/picture.c -lm -o /tmp/display_test
#include "display.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static fm_cvbs_demod_t d;

static void solid(int y) {
    memset(&d, 0, sizeof d);
    d.out_h = 240;
    memset(d.out_y, y, sizeof d.out_y);
    memset(d.out_c[0], 81, sizeof d.out_c[0]);
    memset(d.out_c[1], 173, sizeof d.out_c[1]);
}

static void check_solid(int stream, int y) {
    const uint8_t *p = display_y(stream), *uv = display_uv(stream);
    for (int i = 0; i < PIC_W * PIC_H; ++i) assert(p[i] == y);
    for (int i = 0; i < PIC_W * PIC_H / 2; i += 2)
        assert(uv[i] == 81 && uv[i+1] == 173);
}

static void hold_and_mix(void) {
    display_init();
    assert(display_height(0) == 0 && display_y(0)[0] == 16 && display_uv(0)[0] == 128);
    solid(100);
    display_field(0, &d);
    solid(180);
    display_field(1, &d);
    solid(44);
    display_field(2, &d);

    solid(104);
    display_field(0, &d);
    check_solid(0, 102);              /* motion-adaptive mixing */
    solid(210);
    memset(d.line_noise, LOST_NOISE, sizeof d.line_noise);
    for (int i = 0; i < HOLD_MAX; ++i) {
        display_field(0, &d);
        check_solid(0, 102);          /* retain only the previous picture */
    }
    display_field(0, &d);
    check_solid(0, 210);
    check_solid(1, 180);
    check_solid(2, 44);

    display_init();
    display_field(0, &d);
    check_solid(0, 210);              /* no history across resets */
}

static void sparks(int height) {
    display_init();
    solid(100);
    d.out_h = height;
    for (int n = 0; n < 8; ++n) {
        d.vs_frac = n & 1 ? 0.21f : 0.71f;
        d.v_locked = n >= 2;
        display_field(0, &d);
        display_field(1, &d);
        assert(display_height(0) == (n ? height : 240));
    }
    d.out_y[40][40] = 235;
    d.out_c[0][40][20] = 243;
    display_field(0, &d);
    d.click[40][5] = 1;
    display_field(1, &d);
    check_solid(1, 100);               /* marked spark repaired in Y and Cb */
    assert(memcmp(display_y(0), display_y(1), PIC_W * PIC_H));
    assert(memcmp(display_uv(0), display_uv(1), PIC_W * PIC_H / 2));
    assert(d.out_y[40][40] == 235 && d.out_c[0][40][20] == 243);

    d.out_h = 240;
    display_field(1, &d);
    assert(display_height(1) == height);
    display_field(1, &d);
    assert(display_height(1) == 240);
}

int main(void) {
    hold_and_mix();
    sparks(240);
    sparks(288);
    puts("Display tests passed for NTSC and PAL");
}
