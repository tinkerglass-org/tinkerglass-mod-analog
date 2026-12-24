// SPDX-License-Identifier: AGPL-3.0-or-later
/* cc -O3 -std=c11 simulator/test_channel.c simulator/channel.c view/fm_cvbs_demod.c -lm -o /tmp/test_channel */
#include "channel.h"
#include "../view/fm_cvbs_demod.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static uint8_t image[288][640][4], ph[307200], saved[307200];
static fm_cvbs_demod_t decoder;

static const uint8_t bars[8][3] = {
    {255,255,255}, {190,190,0}, {0,190,190}, {0,190,0},
    {190,0,190}, {190,0,0}, {0,0,190}, {0,0,0}
};
static void make_image(void) {
    for (int y = 0; y < 288; y++)
        for (int x = 0; x < 640; x++) {
            memcpy(image[y][x], bars[x / 80], 3);
            if (y == 88 || y == 89) memset(image[y][x], 228, 3);
        }
}

static void decode(int pal, float cnr, float burst) {
    channel_init(pal, 42);
    fm_cvbs_init(&decoder, 15360000, 1);
    decoder.despike = CVBS_CLICK_IMPULSES;
    decoder.steady_black = 1;
    unsigned previous = 0;
    uint8_t tail = 0;
    for (int i = 0; i < 18; i++) {
        int count = channel_field(&image[0][0][0], ph, cnr, 0, 0, 0, burst);
        assert(count == (pal ? 307200 : 256256));
        if (cnr >= 60) assert(!memcmp(channel_clean(), ph, count));
        /* Continuous phase, including the first sync-tip sample at field boundaries. */
        const uint8_t *ref = channel_clean();
        assert(abs(((tail - ref[0] + 256) & 255) - (pal ? 51 : 49)) <= 1);
        tail = ref[count - 1];
        int fields = fm_cvbs_process_phase8(&decoder, ph, count);
        if (i >= 16) {
            assert(fields == 1 && decoder.v_locked && decoder.hsync_locked);
            assert(decoder.hsync_on_time - previous >= (pal ? 300u : 250u));
            assert(decoder.out_h == (pal ? 288 : 240));
            assert(cnr < 60 ? decoder.wk > 0 : !decoder.wk);
            if (cnr >= 60) {
                assert(!!decoder.color_locked == !!burst);
                for (int x = 40; x < 640; x += 80) {
                    uint32_t p = decoder.fb[121 * 640 + x];
                    for (int c = 0; c < 3; c++) {
                        int v = (p >> (16 - c * 8)) & 255;
                        int want = burst ? bars[x / 80][c] : (int)(p & 255);
                        assert(abs(v - want) <= 12);
                    }
                }
            }
            /* The same two bright rows in both even and odd fields. */
            for (int y = 85; y <= 92; y++)
                assert(((decoder.fb[y * 640 + 600] & 255) > 120) == (y == 88 || y == 89));
        }
        previous = decoder.hsync_on_time;
    }
}

static int replay(int pal, uint32_t seed, float echo, float interference, float fade) {
    channel_init(pal, seed);
    for (int i = 0; i < 3; i++)
        channel_field(&image[0][0][0], ph, 20, echo, interference, fade, 1);
    return channel_field(&image[0][0][0], ph, 20, echo, interference, fade, 1);
}

static void check_noise(int pal) {
    int n = replay(pal, 7, 0, 0, 0);
    const uint8_t *clean = channel_clean();
    double sum = 0;
    for (int i = 0; i < n; i++) {
        double angle = (((ph[i] - clean[i] + 384) & 255) - 128) * (6.283185307179586 / 256);
        sum += angle * angle;
    }
    /* Small-angle AWGN approximation at high CNR. Phase quantization on
     * both branches contributes up to ~0.00010 rad^2 of variance here. */
    double cnr = -10 * log10(2 * sum / n);
    assert(fabs(cnr - 20) < 0.5);
    memcpy(saved, clean, n);
    replay(pal, 93, 0.8f, 1, 0.9f);
    assert(!memcmp(saved, channel_clean(), n));

    memcpy(saved, ph, n);
    replay(pal, 93, 0.8f, 1, 0.9f);
    assert(!memcmp(saved, ph, n));
    replay(pal, 94, 0.8f, 1, 0.9f);
    assert(memcmp(saved, ph, n));
    replay(pal, 93, 0, 1, 0.9f);
    assert(memcmp(saved, ph, n));
    replay(pal, 93, 0.8f, 0, 0.9f);
    assert(memcmp(saved, ph, n));
    replay(pal, 93, 0.8f, 1, 0);
    assert(memcmp(saved, ph, n));
    printf("%s passed. Estimated CNR at 20 dB input is %.2f dB.\n", pal ? "PAL" : "NTSC", cnr);
}

static void check_iq_reference(int pal) {
    static uint32_t iq[4 * sizeof ph], clean[4 * sizeof ph];
    const uint8_t *rgba = &image[0][0][0];
    channel_init(pal, 42);
    channel_field(rgba, ph, 60, 0, 0, 0, 1);
    int n = channel_field(rgba, saved, 60, 0, 0, 0, 1);

    /* Switch output modes mid-stream. The reference must advance with IQ. */
    channel_init(pal, 42);
    channel_field(rgba, ph, 60, 0, 0, 0, 1);
    assert(channel_iq(rgba, iq, clean, 12, 0.4f, 0, 0, 1, 20) == n);
    assert(!memcmp(channel_clean(), saved, n));
}

int main(void) {
    make_image();
    for (int pal = 0; pal <= 1; pal++) {
        decode(pal, 60, 1);
        decode(pal, 60, 0);
        decode(pal, 12, 1);
        decode(pal, 7, 1);
        check_noise(pal);
        check_iq_reference(pal);
    }
}
