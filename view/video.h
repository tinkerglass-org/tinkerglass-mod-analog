// SPDX-License-Identifier: AGPL-3.0-or-later
/* Is there video on the channel? Decided once a second for analog.status: "No video signal" stands on the screen while
 * video_next() says no. */
#ifndef ANALOG_VIDEO_H
#define ANALOG_VIDEO_H
#include <stdint.h>

#if defined(__aarch64__) && !defined(NOISE_NO_NEON)
#include <arm_neon.h>
#endif

/* As in an FM squelch: how many of the steps from sample to sample are a quarter turn (3.8 MHz) off the mean of the
 * 64 around them. The line syncs cannot tell, the decoder finds about 200 a field in plain noise.
 * A recording with noise added in the receiver's 10 MHz: 0 % for a good picture, 7 % at 3 dB, 13 % at
 * 0 dB, where shapes can still be made out, 19 % at -3 dB, hardly anything; 28 % for noise alone.
 * Off zero would not do: a bright picture from a transmitter that deviates far is there all the time, and measured as
 * noise it took the panel off the lines and made the pacer start again. */
#define NOISE_CLEAR 8           /* %, at most, with the line syncs */
#define NOISE_ONLY  17
#define NOISE_BLOCK 64
static inline unsigned noise_steps(const uint8_t *ph, int n)
{
    if (n <= 1) return 0;
    unsigned k = 0;
    int i = 1;
#if defined(__aarch64__) && !defined(NOISE_NO_NEON)
    for (; n - i >= NOISE_BLOCK; i += NOISE_BLOCK) {
        /* Keep the steps for the second pass. Their signed sum fits in 16 bits. */
        uint8x16_t delta[NOISE_BLOCK / 16];
        int16x8_t sum = vdupq_n_s16(0);
        for (int j = 0; j < NOISE_BLOCK / 16; j++) {
            const uint8_t *p = ph + i + j * 16;
            delta[j] = vsubq_u8(vld1q_u8(p), vld1q_u8(p - 1));
            sum = vpadalq_s8(sum, vreinterpretq_s8_u8(delta[j]));
        }
        const uint8x16_t bias = vdupq_n_u8((uint8_t)(64 - vaddvq_s16(sum) / NOISE_BLOCK));
        uint8x16_t count = vdupq_n_u8(0);
        for (int j = 0; j < NOISE_BLOCK / 16; j++) {
            const uint8x16_t jump = vcgtq_u8(vaddq_u8(delta[j], bias), vdupq_n_u8(128));
            count = vsubq_u8(count, jump); /* true is 0xff, hence +1 modulo 256 */
        }
        k += vaddvq_u8(count);
    }
#endif
    while (i < n) {
        const int e = n - i > NOISE_BLOCK ? i + NOISE_BLOCK : n;
        int sum = 0;
        for (int j = i; j < e; j++) sum += (int8_t)(uint8_t)(ph[j] - ph[j - 1]);
        const uint8_t mean = (uint8_t)(sum / (e - i));
        for (int j = i; j < e; j++) k += (uint8_t)(ph[j] - ph[j - 1] - mean + 64) > 128;
        i = e;
    }
    return k;
}

/* The share of lines with their sync on time that is enough for a picture. A transmitter that deviates far or is off the
 * channel measures as noisy at any signal level, its lines stay. Offline, 2026-12-12: 8 % at most in noise and on a bare
 * carrier; recordings at the edge of range 80 to 95 %. With real noise added they fall under 50 % from 6 to 9 % noise:
 * there the notice stays. A lower limit clears it, but at the edge of range it then comes and goes more often. */
#define LINES_VIDEO 50          /* % */

typedef struct { int video, none, seen; } video_t;
#define VIDEO_INIT { .video = 1 }

/* What a second was like */
typedef struct {
    unsigned fields, clear;     /* fields, and those under NOISE_CLEAR with their line syncs */
    unsigned noise;             /* %, as above */
    unsigned syncs;             /* line syncs a field */
    unsigned on_time;           /* %, lines whose sync came one line after the last (hsync_on_time) */
} video_second_t;

/* locking: the first second. It is asked about in quarters, too short to go by the lines, and says nothing against a
 * picture */
static inline int video_lines(const video_second_t *s, int locking) { return !locking && s->on_time >= LINES_VIDEO; }

/* The same for one second alone, for who asks whether a picture is on air now */
static inline int video_link(const video_second_t *s, int locking) { return s->clear * 2 > s->fields || video_lines(s, locking); }

static inline int video_next(video_t *v, const video_second_t *s, int locking)
{
    const int kept = video_lines(s, locking);
    v->seen = kept ? v->seen + 1 : 0;
    /* no noise and no lines either: a carrier without video, or the receiver's own offset */
    v->none = !locking && !kept && (s->noise >= NOISE_ONLY || s->syncs < 60) ? v->none + 1 : 0;
    if (v->none >= 2) v->video = 0;
    /* the noise alone goes up and down while the gain finds its place. Two seconds of lines, as for none: at the edge of
     * range the notice must not flicker */
    else if (s->clear * 4 > s->fields || v->seen >= 2) v->video = 1;
    return v->video;
}
#endif
