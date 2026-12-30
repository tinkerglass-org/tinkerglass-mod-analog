// SPDX-License-Identifier: AGPL-3.0-or-later
/* grain.c on the host, and built for aarch64 its NEON paths: both must give GRAIN_SUM. */
#include "../view/grain.c"
#include "../view/picture.c"
#include <stdio.h>
#include <stdlib.h>
#define GRAIN_SUM 0x0dbb24f6u

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static uint32_t rng = 0x2468ace1u;
static uint32_t rnd(void) { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return rng; }
static double gauss(void) { double t = -6; for (int i = 0; i < 12; i++) t += (rnd() & 0xffffff) / 16777216.0; return t; }

static field_t f, was;
static grain_t g;
enum { GREY = 110, WHITE = 200, STROKE = 300, ROW = 90, EDGE = 420 };

/* What the filter must know apart: a grey field with a stroke 3 pixels wide, a white row, and brighter from EDGE on. The
 * noise is FM's, growing with the frequency: 2.4 x the tip's (in luma codes), as the decoder leaves it without field_calm */
static int clean(int l, int x) { return l == ROW || (x >= STROKE && x < STROKE + 3) ? WHITE : x >= EDGE ? GREY + 40 : GREY; }
/* noise of `tip` codes on lines [from, to); the others are a clean picture's, 0.75 */
static void field(double tip, int from, int to)
{
    for (int l = 0; l < f.h; l++) {
        const double t = l >= from && l < to ? tip : 0.75;
        double old = gauss();
        f.tip[l] = t < 63.75 ? (uint8_t)(t * 4 + 0.5) : 255;
        for (int x = 0; x < FIELD_W; x++) {
            const double n = gauss();
            const double v = clean(l, x) + 2.4 * t * (n - old) * M_SQRT1_2;
            f.y[l][x] = (uint8_t)lrint(v < 0 ? 0 : v > 255 ? 255 : v);
            old = n;
        }
    }
    was = f;
}
/* the same noise all over, as field_calm leaves it: less of it for the same tip noise */
static void calmed(double tip) { field(tip * 0.6, 0, f.h); memset(f.tip, (int)(tip * 4), sizeof f.tip); }
static void filter(int step) { for (int l = 0; l < f.h; l += step) field_grain(&g, &f, l, l + step < f.h ? l + step : f.h); }
static double off(const field_t *a, int l0, int l1, int x0, int x1, double *mean)
{
    double s = 0, q = 0;
    const int n = (l1 - l0) * (x1 - x0);
    for (int l = l0; l < l1; l++) for (int x = x0; x < x1; x++) { const double d = a->y[l][x] - clean(l, x); s += d; q += d * d; }
    if (mean) *mean = s / n;
    return sqrt(q / n - s / n * s / n);
}
static double mean_of(const field_t *a, int l0, int l1, int x0, int x1)
{
    double s = 0;
    for (int l = l0; l < l1; l++) for (int x = x0; x < x1; x++) s += a->y[l][x];
    return s / ((l1 - l0) * (x1 - x0));
}

static void levels(void)
{
    for (int bare = 0; bare < 2; bare++) for (int i = 0; i < 3; i++) {
        const double tip = (const double[]){ 2, 4, 8 }[i];
        g_calm = !bare;
        memset(&g, 0, sizeof g);
        if (bare) field(tip, 0, f.h); else calmed(tip);
        filter(8);
        double mean;
        const double before = off(&was, 100, 230, 20, 280, NULL), after = off(&f, 100, 230, 20, 280, &mean);
        CHECK(after < 0.6 * before, "tip %.0f: grain %.2f, was %.2f", tip, after, before);
        CHECK(fabs(mean) < 0.12, "tip %.0f: no brighter and no darker: %.3f", tip, mean);
        if (tip > 4) continue;          /* at 8 a stroke of 90 codes is no longer sure */
        const double stroke = mean_of(&f, 100, 230, STROKE, STROKE + 3) - GREY, row = mean_of(&f, ROW, ROW + 1, 20, 280) - GREY, under = mean_of(&f, ROW + 1, ROW + 2, 20, 280) - GREY;
        CHECK(stroke > 0.97 * (WHITE - GREY), "tip %.0f: a thin stroke keeps %.1f of %d", tip, stroke, WHITE - GREY);
        CHECK(row > 0.97 * (WHITE - GREY) && under < 2, "tip %.0f: a white row keeps %.1f, the one under it has %.1f of it", tip, row, under);
        const double step = mean_of(&f, 100, 230, EDGE, EDGE + 2) - mean_of(&f, 100, 230, EDGE - 2, EDGE), stepped = mean_of(&was, 100, 230, EDGE, EDGE + 2) - mean_of(&was, 100, 230, EDGE - 2, EDGE);
        CHECK(tip > 2 || step > 0.9 * stepped, "tip %.0f: an edge of 40 codes keeps %.1f of %.1f", tip, step, stepped);
    }
    g_calm = 1;
}

static void left_alone(void)
{
    memset(&g, 0, sizeof g);
    field(0, 0, 0); filter(8);
    CHECK(!memcmp(f.y, was.y, sizeof f.y), "a clean picture is the same to the byte");
    g_grain = 0;
    field(4, 0, f.h); filter(8);
    CHECK(!memcmp(f.y, was.y, sizeof f.y), "off: untouched");
    g_grain = 1;
}

static void field_by_field(void)
{
    static field_t next;
    memset(&g, 0, sizeof g);
    calmed(4); filter(8);
    calmed(4); filter(8);
    next = f;
    f = was; memset(f.tip, 16, sizeof f.tip);
    memset(&g, 0, sizeof g);
    filter(8);
    CHECK(!memcmp(f.y, next.y, sizeof f.y), "a field's first line has nothing of the last field's last one");
    /* PAL: 48 lines more */
    f.h = 288;
    calmed(4); filter(8);
    const double before = off(&was, 240, 288, 20, 280, NULL), after = off(&f, 240, 288, 20, 280, NULL);
    CHECK(after < 0.6 * before, "PAL's last lines: grain %.2f, was %.2f", after, before);
    f.h = 240;
}

/* As the viewer has it: field_calm first, which says how much noise is left in each line. `was`: what it made of the field */
static void both(calm_t *m, int k)
{
    f.lower = k & 1;
    for (int l = 0; l < f.h; l += 8) { field_calm(m, &f, l, l + 8); memcpy(was.y[l], f.y[l], sizeof f.y[l] * 8); field_grain(&g, &f, l, l + 8); }
}
static int changed(int from, int to) { int n = 0; for (int l = from; l < to; l++) n += memcmp(f.y[l], was.y[l], FIELD_W) != 0; return n; }
static void after_calm(void)
{
    static calm_t m;
    memset(&g, 0, sizeof g);
    double mean = 0;
    for (int k = 0; k < 6; k++) {       /* each line's own measurement is off by a quarter */
        field(2.5, 0, f.h);
        for (int l = 0; l < f.h; l++) { const double t = 10 * (1 + 0.25 * gauss()); f.tip[l] = (uint8_t)lrint(t < 0 ? 0 : t); }
        both(&m, k);
    }
    for (int l = 0; l < f.h; l++) mean += f.tip[l] / 4.0 / f.h;
    CHECK(fabs(mean - 2.5) < 0.25, "noise of 2.5 codes is handed on as %.2f", mean);
    CHECK(changed(0, f.h) > 0.95 * f.h, "noise all over: %d lines filtered", changed(0, f.h));
    field(16, 0, 100);
    both(&m, 6);
    CHECK(changed(100, f.h) == 0, "the field gets clean half way: %d clean lines filtered", changed(100, f.h));
    for (int k = 7; k < 10; k++) { field(0, 0, 0); both(&m, k); }
    CHECK(changed(0, f.h) == 0, "a clean picture: %d lines filtered", changed(0, f.h));
    for (int i = 0; i < 3; i++) {
        field((const double[]){ 60, 16, 4 }[i], (const int[]){ 85, 0, 0 }[i], 100);
        both(&m, 10 + i);
        CHECK(changed(0, 100) > 10 && changed(100, f.h) == 0, "noise ends at line 100: %d lines before it filtered, %d after it", changed(0, 100), changed(100, f.h));
    }
    for (int k = 13; k < 17; k++) { field(0, 0, 0); both(&m, k); }
    field(60, 60, 70);
    memset(f.noise + 60, BURST_BEGIN, 10);
    both(&m, 17);
    memset(f.noise, 0, sizeof f.noise);
    CHECK(changed(0, f.h) == 0, "a burst that field_calm has replaced: %d lines filtered", changed(0, f.h));
}

static uint32_t sum(uint32_t h) { for (int l = 0; l < f.h; l++) for (int x = 0; x < FIELD_W; x++) h = (h ^ f.y[l][x]) * 16777619u; return h; }

int main(void)
{
    g_grain = 1;
    f.h = 240;
    levels();
    left_alone();
    field_by_field();
    after_calm();
    /* noise of every size, full black next to full white, and the lines handed on in other steps */
    uint32_t h[2] = { 2166136261u, 2166136261u };
    for (int s = 0; s < 2; s++) {
        rng = 0x13579bdfu;
        memset(&g, 0, sizeof g);
        for (int k = 0; k < 24; k++) {
            g_calm = k % 5 != 4;
            field(k * k / 8.0, 0, f.h);               /* to 66 codes: tip_noise ends at 63.75 */
            for (int l = 0; l < f.h; l++) if (l % 7 == k % 7) for (int x = 0; x < FIELD_W; x++) f.y[l][x] = (uint8_t)(rnd() >> 24);
            filter(s ? 8 : 1 + k);
            h[s] = sum(h[s]);
        }
    }
    CHECK(h[0] == h[1], "in other steps: %08x and %08x", h[0], h[1]);
    CHECK(h[1] == GRAIN_SUM, "NEON and C differ, or the filter has changed: %08x", h[1]);
    if (fails) return 1;
    puts("grain: ok");
    return 0;
}
