// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/video.h"
#include <stdio.h>
#include <stdlib.h>

static unsigned reference(const uint8_t *p, int n) {
    unsigned k = 0;
    for (int i = 1; i < n; i += 64) {
        int steps[64], sum = 0;
        const int count = n - i < 64 ? n - i : 64;
        for (int j = 0; j < count; j++) {
            steps[j] = (uint8_t)(p[i + j] - p[i + j - 1] + 128) - 128;
            sum += steps[j];
        }
        const int mean = sum / count;
        for (int j = 0; j < count; j++) k += abs((uint8_t)(steps[j] - mean + 128) - 128) > 64;
    }
    return k;
}

static void check(const uint8_t *p, int n) {
    const unsigned want = reference(p, n), got = noise_steps(p, n);
    if (got != want) {
        fprintf(stderr, "n=%d: got %u, expected %u\n", n, got, want);
        exit(1);
    }
}

int main(void) {
    uint8_t pair[66];
    /* All pairs, including the strict quarter-turn boundary and wraparound, both vector and tail. */
    for (unsigned a = 0; a < 256; a++) for (unsigned b = 0; b < 256; b++) {
        for (int i = 0; i < 66; i++) pair[i] = (uint8_t)((i & 1) ? b : a);
        check(pair, 2); check(pair, 64); check(pair, 65); check(pair, 66);
    }
    uint8_t buf[8193];
    uint32_t state = 1;
    for (int i = 0; i < 8193; i++) {
        state = state * 1664525u + 1013904223u;
        buf[i] = (uint8_t)(state >> 24);
    }
    for (int n = 0; n <= 8193; n++) check(buf, n);
    for (int n = 0; n <= 8192; n++) check(buf + 1, n);
    /* All steps are -128, so even the most negative sum means no noise. */
    for (int i = 0; i < 8193; i++) buf[i] = (uint8_t)(i * 128u);
    check(buf, 8193); check(buf + 1, 8192);
    if (noise_steps(buf, 8193) != 0) return 1;
    /* Alternating +127 and -127 give a zero mean and a jump on every step. */
    for (int i = 0; i < 8193; i++) buf[i] = (i & 1) ? 127 : 0;
    if (noise_steps(buf, 8193) != 8192) return 1;
    puts("noise: ok");
    return 0;
}
