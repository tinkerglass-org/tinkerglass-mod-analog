// SPDX-License-Identifier: AGPL-3.0-or-later
/* Run on AArch64 for the NEON path or on a host for the scalar path.
 * cc -O3 -std=gnu11 test/spark_neon_test.c -lm -o spark-test */
#include "../view/picture.c"
#include <assert.h>
#include <stdio.h>

static calm_t history;
static field_t f;
static uint32_t seed = 77;

static uint8_t sample(void) {
    seed ^= seed << 13;
    seed ^= seed >> 17;
    seed ^= seed << 5;
    return (uint8_t)seed;
}

/* Independent reference using a full sort of the neighbours. */
static uint8_t repair(int value, int a, int b, int c, int d, int threshold) {
    int v[4] = {a, b, c, d};
    for (int i = 0; i < 4; i++) for (int j = i + 1; j < 4; j++) if (v[j] < v[i]) {
        int tmp = v[j];
        v[j] = v[i];
        v[i] = tmp;
    }
    if (value >= v[0] - threshold && value <= v[3] + threshold) return (uint8_t)value;
    return (uint8_t)((v[1] + v[2] + 1) / 2);
}

/* Move the group along the row, including both ends and all four
 * positions in a 64-bit click word. Older marks must be ignored. */
static void check_group(unsigned fresh) {
    const int k = (fresh >> 3) & 1, y = 2;
    const int x = 16 * (int)(fresh % (FIELD_W / 16));
    const int up = k ? y : y - 1, down = up + 1;
    const unsigned repeated = (fresh * 29u) & ~fresh & 65535u;
    uint8_t expected[FIELD_W], colour[2][FIELD_W / 2];
    memset(f.click[y], 0, sizeof f.click[y]);
    memset(history.click[k][y], 0, sizeof history.click[k][y]);
    for (int b = 0; b < 2; b++) {
        f.click[y][x / 8 + b] = (uint8_t)((fresh | repeated) >> (8 * b));
        history.click[k][y][x / 8 + b] = (uint8_t)(repeated >> (8 * b));
    }
    memcpy(expected, f.y[y], sizeof expected);
    for (int c = 0; c < 2; c++) memcpy(colour[c], f.c[c][y], sizeof colour[c]);
    for (int j = 0; j < 16; j++) {
        const int i = x + j;
        const uint8_t a = history.above[i] = sample();
        const uint8_t p = history.y[k][y][i] = sample();
        const uint8_t u = history.y[!k][up][i] = sample();
        const uint8_t d = history.y[!k][down][i] = sample();
        const uint8_t v = f.y[y][i] = sample();
        expected[i] = fresh & (1u << j) ? repair(v, a, p, u, d, 20) : v;
        if (i & 1) continue;
        for (int c = 0; c < 2; c++) {
            const int z = i / 2;
            const uint8_t ca = history.c[k][c][y - 1][z] = sample();
            const uint8_t cp = history.c[k][c][y][z] = sample();
            const uint8_t cu = history.c[!k][c][up][z] = sample();
            const uint8_t cd = history.c[!k][c][down][z] = sample();
            const uint8_t cv = f.c[c][y][z] = sample();
            f.c[c][y - 1][z] = (uint8_t)~ca;  /* the display copy may already be tone adjusted */
            colour[c][z] = expected[i] != v ? repair(cv, ca, cp, cu, cd, 10) : cv;
        }
    }
    spark_line(&history, &f, k, y);
    assert(!memcmp(expected, f.y[y], sizeof expected));
    for (int c = 0; c < 2; c++) assert(!memcmp(colour[c], f.c[c][y], sizeof colour[c]));
}

int main(void) {
    f.h = 240;
    history.seen[0] = history.seen[1] = 2;
    for (unsigned fresh = 0; fresh < 65536; fresh++) check_group(fresh);
    puts("Spark repair passed all 65536 masks");
    return 0;
}
