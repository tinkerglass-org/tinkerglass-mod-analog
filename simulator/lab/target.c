// SPDX-License-Identifier: AGPL-3.0-or-later
#include "target.h"
#include <math.h>

static int segment(int x, int y) {
    // 16.8V at top left, in a fixed battery outline with a gauge.
    static const unsigned char glyph[5][7] = {{4, 12, 4, 4, 4, 4, 14},
                                              {14, 16, 16, 30, 17, 17, 14},
                                              {0, 0, 0, 0, 0, 6, 6},
                                              {14, 17, 17, 14, 17, 17, 14},
                                              {17, 17, 17, 17, 17, 10, 4}};
    if (x >= 42 && x < 132 && y >= 18 && y < 32)
        return (glyph[(x - 42) / 18][(y - 18) / 2] >> (5 - (x - 42) % 18 / 3)) & 1;
    if (x >= 144 && x < 192 && y >= 18 && y < 32)
        return x < 146 || x >= 190 || y < 19 || y >= 31 ||
               (x > 149 && x < 177 && y >= 21 && y < 29 && x % 8 > 1);
    return x >= 192 && x < 196 && y >= 22 && y <= 26;
}

void draw_target(uint8_t *rgba, int height, unsigned tick) {
    double t = tick * 0.068;
    int pan = (int)(102 * sin(t)), pitch = (int)(9 * sin(0.7 * t));
    int pole = 300 + pan;
    for (int y = 0; y < height; ++y) {
        int v = 240 * y / height;
        for (int x = 0; x < 640; ++x, rgba += 4) {
            int u = x - pan + 300;
            int horizon = 122 + pitch + (x - 320) * pitch / 240;
            int r = 72 + v, g = 136 + v / 2, b = 201 + v / 4;
            if (v > horizon - 4 - (u / 6 * 7 + u / 11 * 5) % 13) {
                int h = v - horizon;
                int l = h < 0 ? 38 : 50 + ((u / 12 + v / 4) % 3) * 9;
                r = l;
                g = l + 26;
                b = l - 21;
                if (h >= 0 && x > pole - h && x < pole + h)
                    r = g = b = (v % 12 < 2) ? 100 : 132;
                if (v > 195 && x >= 35 && x < 235) {
                    // Saturated color patches on moving ground.
                    int c = 1 + (x - 35) / 34;
                    r = (c & 1) ? 222 : 35;
                    g = (c & 2) ? 207 : 45;
                    b = (c & 4) ? 212 : 42;
                }
            }
            if (x >= 405 && x < 612 && v >= 16 && v < 86) {
                r = 151;
                g = 189;
                b = 222;
                int d = (x - 405 + pan / 3) / 18;
                for (int i = 0; i < 3; ++i)
                    if (v >= 26 + 18 * i + d && v <= 26 + 18 * i + d + i)
                        r = g = b = 21;
            }
            if ((x >= pole && x < pole + 6 && v >= 58 && v < 161) ||
                (x > pole - 44 && x < pole + 49 && v >= 61 && v < 64) ||
                (v >= 79 && v < 115 && (x - pole == 2 * (v - 101) || x - pole == 2 * (v - 101) + 1)))
                r = g = b = 28;
            if ((x >= 301 && x < 340 && v == 114) || (x >= 319 && x <= 320 && v >= 107 && v <= 121))
                r = g = b = 234;
            if (x >= 27 && x < 211 && v >= 10 && v < 41)
                r = g = b = segment(x, v) ? 240 : 23;
            rgba[0] = (uint8_t)r;
            rgba[1] = (uint8_t)g;
            rgba[2] = (uint8_t)b;
            rgba[3] = 255;
        }
    }
}
