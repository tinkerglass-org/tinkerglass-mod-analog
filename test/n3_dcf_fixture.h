// SPDX-License-Identifier: GPL-3.0-or-later
/* Synthetic FM source from OpenN3Display v0.4.2 sdr/test_s2_dcf.c. */
#ifndef ANALOG_N3_DCF_FIXTURE_H
#define ANALOG_N3_DCF_FIXTURE_H
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#define R     860.0
#define N     (15360 * 8)
#define SEG   512
#define LINE  976
#define TWO_PI 6.283185307179586
enum { PICTURE, VSYNC, GREY, NOISE };

static uint32_t src[N * 4];
static double dcx[N], dcy[N], amp[N], errv[N];
static uint32_t rs;
static double uni(void) { rs ^= rs << 13; rs ^= rs >> 17; rs ^= rs << 5; return rs / 4294967296.0; }
static double gauss(void) { double s = -6.0; for (int i = 0; i < 12; i++) s += uni(); return s; }
static int cmp(const void *a, const void *b) { double x = *(const double *)a, y = *(const double *)b; return (x > y) - (x < y); }
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); } } while (0)

static void make(int kind, double noise, double step, uint32_t ws)
{
    double ph = 1.0, sx = 0, sy = 0, hx = 20, hy = -15, lvl = 0;
    rs = 12345u;
    for (int k = 0; k < N; k++) {
        int line = k / LINE, x = k % LINE, ms = k % 15360;
        if (ms == 32 || ms == 4685) {                       /* the radio's two steps per ms */
            double a = uni() * TWO_PI, s = step * R;
            sx = 0.5 * s * cos(a); sy = 0.5 * s * sin(a);
            hx = 20 + sx; hy = -15 + sy;
        }
        sx *= 1.0 - 1.0 / 700.0; sy *= 1.0 - 1.0 / 700.0;
        dcx[k] = hx + sx; dcy[k] = hy + sy;
        double f;                                           /* level in FM LSB, 128 = half the sample rate */
        if (kind == GREY) f = 0.0;
        else if (kind == VSYNC) f = (x % (LINE / 2)) < 416 ? -86.0 : -32.0;
        else if (x < 72) f = -86.0;
        else if (x < 160) f = -32.0;
        else { if (x % 80 == 0) lvl = -25.0 + 65.0 * uni(); f = lvl + 3.0 * sin(line + x * 0.02); }
        amp[k] = kind == NOISE ? 0.0 : (f < -70.0 ? 0.2 * R : R);
        ph += f / 128.0 * TWO_PI / 2.0;
        if (ph > TWO_PI) ph -= TWO_PI; else if (ph < -TWO_PI) ph += TWO_PI;
        double i = dcx[k] + amp[k] * cos(ph) + noise * R * gauss(), q = dcy[k] + amp[k] * sin(ph) + noise * R * gauss();
        for (uint32_t w = 0; w < ws; w++) src[(uint32_t)k * ws + w] = 0x7fff8000u;   /* other words must not be read */
        src[(uint32_t)k * ws] = (uint32_t)(uint16_t)(int16_t)lround(i) | ((uint32_t)(uint16_t)(int16_t)lround(q) << 16);
    }
}

#endif
