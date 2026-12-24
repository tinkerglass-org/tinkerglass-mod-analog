// SPDX-License-Identifier: AGPL-3.0-or-later
#include "rf.h"
#include "../../../view/fm_cvbs_demod.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static uint8_t frame[288][640][4];
static uint8_t signal[RF_CAPACITY], ref[RF_CAPACITY], expected[RF_CAPACITY], ideal[RF_CAPACITY];
static fm_cvbs_demod_t receiver;
static unsigned processed;

static int step(float cnr, float echo, float interference, float fade, int hits, float ppm, int restart) {
    int n = rf_field(&frame[0][0][0], signal, ref, cnr, echo, interference, fade, hits, ppm, restart);
    assert(n > 255000 && n <= RF_CAPACITY);
    processed++;
    return n;
}

static void check(int pal, int bandwidth) {
    int n = pal ? 307200 : 256256, height = pal ? 288 : 240;
    float ppm = pal ? -75 : 75;
    rf_reset(pal, 1337, bandwidth);
    fm_cvbs_init(&receiver, 15360000, 1);
    receiver.despike = CVBS_CLICK_IMPULSES;
    receiver.steady_black = 1;
    int total = 0;
    for (int f = 0; f < 12; ++f) {
        int m = step(60, 0, 0, 0, 0, ppm, 0);
        assert(!memcmp(signal, ref, m));
        total += m;
        fm_cvbs_process_phase8(&receiver, signal, m);
    }
    assert(fabs(total - 12 * n / (1 + ppm * 1e-6)) <= 0.501);
    assert(receiver.v_locked && receiver.hsync_locked && receiver.out_h == height);
    assert(receiver.out_y[120][30] < 30 && receiver.out_y[120][610] > 210);
    int restart = step(60, 0, 0, 0, 0, ppm, 1);
    assert(restart > n + 4000 && !memcmp(signal, ref, restart));

    rf_reset(pal, 1337, bandwidth);
    for (int f = 0; f < 5; ++f) {
        int m = step(10, .12f, .20f, .12f, 240, 0, 0);
        assert(m == n);
    }
    assert(memcmp(signal, ref, n));
    memcpy(expected, signal, n);
    memcpy(ideal, ref, n);

    /* Even a saturated neighboring signal and a transmitter reset must
     * leave the next deterministic replay unchanged. */
    step(-22, 1, 1, 1, 1000, 1000, 1);
    for (int knob = 0; knob < 7; ++knob) {
        rf_reset(pal, knob == 6 ? 1338 : 1337, bandwidth);
        for (int f = 0; f < 5; ++f)
            step(knob == 1 ? 6 : 10, knob == 2 ? 0 : .12f, knob == 3 ? 0 : .20f, knob == 4 ? 0 : .12f,
                 knob == 5 ? 0 : 240, 0, 0);
        assert(!memcmp(ideal, ref, n));
        if (knob == 0)
            assert(!memcmp(expected, signal, n));
        else
            assert(memcmp(expected, signal, n));
    }
    printf("%s %d MHz clean, drift, restart, isolation and replay passed\n", pal ? "PAL" : "NTSC",
           bandwidth);
}

int main(void) {
    for (int y = 0; y < 288; ++y)
        for (int x = 0; x < 640; ++x)
            memset(frame[y][x], x / 80 * 35, 3);
    clock_t start = clock();
    for (int pal = 0; pal <= 1; pal++)
        for (int mhz = 10; mhz <= 20; mhz += 10)
            check(pal, mhz);
    printf("Average %.2f ms per field pair\n", 1000.0 * (clock() - start) / CLOCKS_PER_SEC / processed);
    return 0;
}
