// SPDX-License-Identifier: AGPL-3.0-or-later
/* Compare the direct-source horizontal scaler with its padded-row scalar reference. */
#include "../view/picture.c"
#include <stdio.h>
#include <stdlib.h>

static void reference(const uint8_t *src, int in, uint8_t *dst, int width) {
    uint8_t line[FIELD_W + 2 * GROUP];
    memset(line, src[0], GROUP);
    memcpy(line + GROUP, src, (size_t)in);
    memset(line + GROUP + in, src[in - 1], GROUP);
    for (int i = 0; i < width; i++) {
        const double x = (i + 0.5) * in / width - 0.5;
        const int left = (int)floor(x);
        const uint8_t *s = line + GROUP + left;
        dst[i] = tap4(s[-1], s[0], s[1], s[2], cubic(x - left).w);
    }
}

int main(void) {
    uint32_t seed = 1;
    picture_init(PIC_W, PIC_H);
    for (int chroma = 0; chroma < 2; chroma++) {
        const int in = FIELD_W >> chroma, width = PIC_W >> chroma;
        const group_t *g = chroma ? &g_chroma : &g_luma;
        for (int i = 0; i < width / GROUP; i++) {
            if (g->base[i] < 0 || g->base[i] + GROUP > in) return 1;
            for (int j = 0; j < 4; j++) for (int k = 0; k < GROUP; k++)
                if (g->idx[j][i][k] >= GROUP) return 1;
        }
        uint8_t *src = malloc((size_t)in);
        uint8_t *got = malloc((size_t)width), *want = malloc((size_t)width);
        uint8_t *src2 = malloc((size_t)in), *got2 = malloc((size_t)width), *want2 = malloc((size_t)width);
        if (!src || !got || !want || !src2 || !got2 || !want2) return 2;
        for (int trial = 0; trial < 512; trial++) {
            for (int i = 0; i < in; i++) {
                seed = seed * 1664525u + 1013904223u;
                src[i] = trial < 256 ? (uint8_t)trial :
                         trial == 256 ? (uint8_t)(i & 1 ? 255 : 0) :
                         trial == 257 ? (uint8_t)(i == 0 || i == in - 1 ? 255 : 0) :
                         (uint8_t)(seed >> 24);
                src2[i] = (uint8_t)(seed >> 16);
            }
            reference(src, in, want, width);
            across(src, got, NULL, NULL, g, width / GROUP);
            if (memcmp(want, got, (size_t)width)) {
                fprintf(stderr, "horizontal mismatch: chroma=%d trial=%d\n", chroma, trial);
                return 1;
            }
            reference(src2, in, want2, width);
            memset(got, 0, (size_t)width);
            across(src, got, src2, got2, g, width / GROUP);
            if (memcmp(want, got, (size_t)width) || memcmp(want2, got2, (size_t)width)) {
                fprintf(stderr, "paired mismatch: chroma=%d trial=%d\n", chroma, trial);
                return 1;
            }
        }
        free(src); free(got); free(want);
        free(src2); free(got2); free(want2);
    }
    puts("across: ok");
    return 0;
}
