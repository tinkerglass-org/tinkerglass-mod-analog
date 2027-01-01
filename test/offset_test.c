// SPDX-License-Identifier: AGPL-3.0-or-later
/* offset.c: the mirror image of an I/Q imbalance goes, and none is put in where there is none. After a change of gain
 * the offset jumps, and offset_regain lets it be learnt again within a few blocks where the slow tracking alone would
 * still take most of the old one out. FM phases of a smooth synthetic picture. */
#include "../view/offset.c"
#include <stdio.h>

#define N 8176                          /* samples of a frame */
#define LINE 976                        /* samples of a line at 15.36 MHz */
static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static double g_phase, g_image;        /* the image's size, at an angle of 1 rad */
static unsigned g_t, g_rng = 1;

static double noise(void) {
    g_rng = g_rng * 1103515245u + 12345u;
    return ((g_rng >> 8) / 16777216.0 - 0.5) * 0.02;
}

static double g_re2, g_im2, g_e2;       /* the last block's corrected phases: the image left, the mean square error */
static double off_by(const float d[2], double re, double im) { return hypot(d[0] - re, d[1] - im); }

/* a block of phase bytes with the offset (re, im) as a part of the signal's amplitude; d: what offset.c holds */
static void block(double re, double im, float d[2]) {
    uint8_t ph[N];
    static double at[N];
    for (int k = 0; k < N; k++, g_t++) {
        const double x = (double)(g_t % LINE) / LINE;
        g_phase += 0.9 + 0.6 * x + 0.3 * sin(2 * M_PI * 3 * x);    /* rad a sample: a ramp with a ripple, a line long */
        const double i = cos(g_phase) + re + g_image * cos(1 - g_phase) + noise();
        const double q = sin(g_phase) + im + g_image * sin(1 - g_phase) + noise();
        ph[k] = (uint8_t)(int)lrint(atan2(q, i) * 256 / (2 * M_PI));
        at[k] = g_phase;
    }
    offset_remove(ph, N, 0, 1, d);
    g_re2 = g_im2 = g_e2 = 0;
    for (int k = 0; k < N; k++) {
        const double e = remainder(ph[k] * 2 * M_PI / 256 - at[k], 2 * M_PI);
        g_re2 -= 2 * e * sin(2 * at[k]) / N;
        g_im2 += 2 * e * cos(2 * at[k]) / N;
        g_e2 += e * e / N;
    }
}

/* what is left of an image after 0.3 s, beside an offset */
static double image_left(double image) {
    float d[2];
    double re = 0, im = 0;
    g_image = image;
    offset_forget(0);
    for (int b = 0; b < 600; b++) {
        block(0.03, -0.02, d);
        if (b >= 500) { re += g_re2 / 100; im += g_im2 / 100; }
    }
    CHECK(off_by(d, 0.03, -0.02) < 0.01, "the offset beside an image of %.3f: (%.3f, %.3f)", image, d[0], d[1]);
    g_image = 0;
    return hypot(re, im);
}

/* the phase's error, rms, beside a large offset and without an image */
static double error_beside_offset(void) {
    float d[2];
    double e2 = 0;
    offset_forget(0);
    for (int b = 0; b < 600; b++) {
        block(0.65, -0.02, d);
        if (b >= 500) e2 += g_e2 / 100;
    }
    return sqrt(e2);
}

/* blocks after a jump from (0.15, -0.05) to (-0.10, 0.12); how far from the new offset it then is */
static double after_jump(int regain, int blocks) {
    float d[2];
    offset_forget(0);
    for (int b = 0; b < 300; b++) block(0.15, -0.05, d);
    CHECK(off_by(d, 0.15, -0.05) < 0.02, "learnt (%.3f, %.3f)", d[0], d[1]);
    if (regain) offset_regain();
    for (int b = 0; b < blocks; b++) block(-0.10, 0.12, d);
    return off_by(d, -0.10, 0.12);
}

int main(void) {
    const double none = image_left(0), some = image_left(0.034);        /* 0.034: measured on a Goggles 3 */
    CHECK(none < 0.004, "an image of %.4f put in where there was none", none);
    CHECK(some < 0.004, "%.4f left of an image of 0.034", some);
    const double error = error_beside_offset();                         /* 0.049 with the offset's correction alone */
    CHECK(error < 0.050, "an error of %.4f beside a large offset", error);
    float over[2];
    g_image = 0.20;
    offset_forget(0);
    for (int b = 0; b < 600; b++) block(0.03, -0.02, over);
    g_image = 0;
    CHECK(A[0].m[0] == 0 && A[0].m[1] == 0, "an image over IMAGE_MOST taken: (%.3f, %.3f)", A[0].m[0], A[0].m[1]);
    printf("left of an image of 0.034: %.4f, of none: %.4f\n", some, none);

    const double with = after_jump(1, 16), without = after_jump(0, 16);
    CHECK(with < 0.03, "16 blocks after offset_regain still %.3f off", with);
    CHECK(without > 0.15, "without offset_regain only %.3f off: the test no longer shows anything", without);
    printf("16 blocks after a jump: %.3f off with offset_regain, %.3f without\n", with, without);

    /* view.c asks offset_known before it corrects a block and measures it after: an antenna away for long is not known then,
     * one that is in use is, and one asked about is none the older for it */
    float d[2];
    static uint8_t other[N];
    offset_forget(0); offset_forget(1);
    for (int b = 0; b < 40; b++) block(0.15, -0.05, d);
    CHECK(offset_known(0), "not known after 40 blocks");
    for (int b = 0; b < AWAY - 1; b++) offset_measure(other, N, 1, 0, d);
    for (int b = 0; b < 1000; b++) CHECK(offset_known(0), "forgotten after %d blocks of another antenna", AWAY - 1);
    offset_measure(other, N, 1, 0, d);
    CHECK(!offset_known(0), "still known after %d blocks of another antenna", AWAY);
    block(0.15, -0.05, d);
    CHECK(!offset_known(0), "known again after one block");
    return fails != 0;
}
