// SPDX-License-Identifier: AGPL-3.0-or-later
/* Synthetic complex baseband to phase bytes, using the same scalar DSP
 * functions as the host tests. No device, file or transport access. */
#include "rf.h"
#include "../../channel.h"
#include "../../../hook/cp_mrc4.h"
#include "../../../view/fastgain.h"
#include "../../../view/iqlp.h"
#include <math.h>
#include <string.h>

/* File-replay mode. A full reset must clear the cadence counters too, which
 * offset_forget alone does not. */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#include "../../../view/offset.c"

enum { RATE = 15360000, LUT = 4096, BLOCK = IQP_SMALL_N, TAP = 32 };
typedef struct {
    float i, q;
} complex_t;
typedef struct {
    cp_mrc4_t mrc;
    iqlp_t lp;
    fastgain_t agc;
    unsigned up;
    float gain;
    complex_t fir[4][8];
} front_t;

static uint8_t fm[307200], phase_lut[IQP_LUT_SIZE];
static uint16_t hits_at[RF_CAPACITY];
static uint32_t samples[2][4 * BLOCK];
static float sine[LUT + LUT / 4], radial[LUT];
static front_t front[2];
static struct {
    int pal, os;
    unsigned seed;
    uint32_t noise, impulses, doppler[4], burst_start, packet_start, jammer, data;
    uint64_t time;
    double clock;
    uint8_t older, previous;
    complex_t delay[TAP];
} link;

static inline uint32_t rnd(uint32_t *r) {
    uint32_t v = *r;
    v ^= v << 13;
    v ^= v >> 17;
    v ^= v << 5;
    return *r = v;
}
static inline complex_t phasor(unsigned j, float a) {
    j &= LUT - 1;
    return (complex_t){a * sine[j + LUT / 4], a * sine[j]};
}
static inline complex_t rotate(complex_t z, complex_t c) {
    return (complex_t){z.i * c.i - z.q * c.q, z.q * c.i + z.i * c.q};
}
static inline complex_t add(complex_t a, complex_t b) {
    return (complex_t){a.i + b.i, a.q + b.q};
}
static inline float clamp(float v, float lo, float hi) {
    return v < lo ? lo : v > hi ? hi : v;
}

void rf_reset(int pal, unsigned seed, int bandwidth_mhz) {
    memset(&link, 0, sizeof link);
    link.pal = !!pal;
    link.os = bandwidth_mhz == 10 ? 1 : 2;
    link.noise = link.seed = seed ? seed : 1337;
    link.impulses = rnd(&link.noise);
    link.data = rnd(&link.noise);
    for (int a = 0; a < 4; ++a)
        link.doppler[a] = rnd(&link.noise);
    link.burst_start = rnd(&link.noise) % 1572864;
    link.packet_start = rnd(&link.noise) % 173568;
    channel_init(link.pal, link.seed);
    for (int j = 0; j < LUT + LUT / 4; ++j)
        sine[j] = (float)sin(2.0 * M_PI * j / LUT);
    for (int j = 0; j < LUT; ++j)
        radial[j] = sqrtf((float)-log((j + 0.5) / LUT));
    iqp_build_phase_lut(phase_lut);
    memset(front, 0, sizeof front);
    memset(A, 0, sizeof A);
    g_now = 0;
    for (int p = 0; p < 2; ++p) {
        offset_forget(p);
        cp_mrc4_reset(&front[p].mrc);
        iqlp_reset(&front[p].lp);
        fastgain_init(&front[p].agc, -6, 30);
        front[p].gain = 1;
    }
}

/* The clean FM source has one byte of phase per nominal sample. Interpolate
 * the signed turn on its shorter arc so a wrap does not produce a click.
 * Keep the sub-sample remainder across fields and both paths. */
static inline complex_t source(double x, int count) {
    int j = (int)floor(x);
    int a = j > 0 ? fm[j - 1] : j == 0 ? link.previous : link.older;
    int b = j < 0 ? link.previous : j < count ? fm[j] : a;
    float f = (float)(x - j);
    return phasor((unsigned)(int)(16 * (a + f * (int8_t)(b - a)) + 0.5f), 1);
}

/* Two paths per antenna in a slowly moving channel. Fractional delay
 * interpolates complex voltage. Motion rates are distinct and repeatable. */
typedef struct {
    complex_t direct, reflected, dc;
    int lag;
    float fraction;
} ray_t;

static void motion(ray_t ray[4], float level, float echo, float fade, int residual) {
    static const float amplitude[] = {0.60f, 0.50f, 0.50f, 0.37416574f};
    static const int angle[] = {0, 605, 1628, -1024};
    for (int a = 0; a < 4; ++a) {
        unsigned t = (link.doppler[a] + (uint32_t)(link.time * (1174 + 448 * a))) >> 20;
        unsigned r = ((link.doppler[a] >> 1) + (uint32_t)(link.time * (4906 + 2841 * a))) >> 20;
        float distance = (2.25f + 1.32f * a + 1.125f * sine[(t + 977) & 4095]) * link.os;
        float dip = 0.5f + 0.5f * sine[t];
        ray[a].direct = phasor(angle[a], amplitude[a] * level * (1 - 0.99f * fade * dip * dip));
        ray[a].reflected = phasor(r, amplitude[a] * level * echo);
        ray[a].lag = (int)distance;
        ray[a].fraction = distance - ray[a].lag;
        /* Residual zero-IF leakage in ADC codes. It changes with gain and
         * the phase drifts slowly relative to the antenna. */
        ray[a].dc = phasor((link.doppler[a] >> 20) + (unsigned)(link.time >> 13),
                           residual ? 0.55f + 0.12f * a + 0.03f * front[0].agc.d : 0);
    }
}

/* A short symmetric FIR approximates the narrower analogue channel before
 * the common upstream 6 MHz filter. It adds three sample times to both arms. */
static inline float narrow_part(float m, float a, float b, float c) {
    return 0.65f * m + 0.219f * a - 0.052f * b + 0.008f * c;
}
static inline complex_t narrow(complex_t ring[8], unsigned t, complex_t z) {
    ring[t & 7] = z;
    complex_t m = ring[(t - 3) & 7];
    complex_t a = add(ring[(t - 2) & 7], ring[(t - 4) & 7]);
    complex_t b = add(ring[(t - 1) & 7], ring[(t - 5) & 7]);
    complex_t c = add(z, ring[(t - 6) & 7]);
    return (complex_t){narrow_part(m.i, a.i, b.i, c.i), narrow_part(m.q, a.q, b.q, c.q)};
}

static inline uint32_t adc(float v) {
    return (uint8_t)((int)clamp(v + 128.0f, 0, 255) - 128);
}
static inline uint32_t pack(complex_t z) {
    return adc(z.i) | (adc(z.q) << 8);
}

/* Pilot PLL and signal level telemetry are outside this model. Adjacent
 * traffic is a bursty, random-frequency signal centred at +5.8 MHz. */
static inline complex_t adjacent(float amount, int active) {
    if (!active || amount == 0)
        return (complex_t){0, 0};
    int32_t shift = (int32_t)(rnd(&link.data) >> 20) - 2048;
    link.jammer += (uint32_t)((1547 + (shift / 6)) * 2 / link.os);
    return phasor(link.jammer >> 1, 106.0f * amount);
}

static void block(int p, int n, uint8_t *out) {
    static uint8_t mixed[2 * BLOCK], raw[BLOCK];
    front_t *u = front + p;
    uint32_t full, looked;
    uint32_t pk = cp_mrc4_run(&u->mrc, samples[p], n, 2 * link.os, link.os + 1, u->up, FG_TOP >> 4, mixed,
                              &full, &looked);
    iqlp_load8(&u->lp, (const int8_t *)mixed, n, (int)u->up);
    iqlp_phase(&u->lp, n, phase_lut, raw);
    float dc[2];
    int learn = !offset_known(p);
    if (learn)
        offset_measure(raw, n, p, 1, dc);
    offset_map(raw, out, n, p);
    if (!learn)
        offset_measure(raw, n, p, 1, dc);

    /* cp_up thresholds. Gain commanded at block end affects the next block. */
    unsigned peak = pk >> 4;
    u->up = peak <= 10 ? 3 : peak <= 21 ? 2 : peak <= 42 ? 1 : 0;
    int steps = fastgain_frame(&u->agc, (uint32_t)n, pk, full, looked);
    if (steps) {
        u->gain = (float)pow(10.0, -(FG_STEP_DB / 20.0) * u->agc.d);
        /* A large gain change reopens offset learning in this receiver
         * alone. offset_regain() would also perturb the other receiver. */
        if ((steps >= 3 || steps <= -3) && A[p].seen > 1)
            A[p].seen = 1;
    }
}

int rf_field(const uint8_t *rgba, uint8_t *impaired, uint8_t *reference, float cnr_db, float echo,
             float interference, float fade, int hits, float ppm, int restart) {
    if (restart) {
        channel_init(link.pal, link.seed);
        link.clock = 0;
        link.older = link.previous = 0;
    }
    int count = channel_field(rgba, fm, 60, 0, 0, 0, 1);
    double speed = 1.0 + clamp(ppm, -1000, 1000) * 1e-6;
    int picture = (int)((count - link.clock) / speed + 0.5);
    /* A non-integer number of lines with unmodulated carrier before the
     * transmitter starts again. The receiver gets no restart indication. */
    int prefix = restart ? 4543 : 0;
    int n = picture + prefix;
    memset(hits_at, 0, sizeof(*hits_at) * n);
    for (int h = 0; h < hits; h++) {
        int at = rnd(&link.impulses) % n;
        int duration = 4 + rnd(&link.impulses) % 13;
        for (int j = 0; j < duration && at + j < n; ++j)
            hits_at[at + j] = (uint16_t)(1 + (rnd(&link.impulses) >> 20));
    }

    /* Below 10 dB attenuate the carrier rather than indefinitely increasing
     * the floor. Before fading and channel filtering the four powers sum to
     * one. Paired sampling doubles variance before the averaging stage. */
    const int os = link.os;
    const float ratio = cnr_db >= 60 ? 0 : (float)pow(10.0, -0.05 * clamp(cnr_db, -60, 60));
    const float level = ratio <= 0.31622777f ? 80.0f : 25.2982213f / ratio;
    const float sigma = level * ratio * (os == 2 ? 1.41421356f : 1);
    const int residual = ratio > 0 || echo || interference || fade || hits;
    ray_t ray[4], ideal[4];
    motion(ideal, 80, 0, 0, 0);
    for (int start = 0; start < n; start += BLOCK) {
        int m = n - start < BLOCK ? n - start : BLOCK;
        float gain = front[0].gain, nominal = front[1].gain;
        for (int j = 0; j < m; ++j, ++link.time) {
            if (!(j & 63))
                motion(ray, level, echo, fade, residual);
            int k = start + j;
            int active = (link.time + link.packet_start) % 173568 < 3900 ||
                         (link.time + link.burst_start) % 1572864 < 19100;
            double t = link.clock + (k - prefix) * speed;
            for (int s = 0; s < os; ++s) {
                unsigned tick = (unsigned)link.time * os + s;
                complex_t tx = k < prefix ? (complex_t){1, 0} : source(t + s * speed / os, count);
                link.delay[tick & (TAP - 1)] = tx;
                complex_t event = adjacent(interference, active);
                if (hits_at[k])
                    event = phasor(hits_at[k] + s * 567, 178);
                uint32_t *iq = samples[0] + (j * os + s) * 2;
                uint32_t *ref = samples[1] + (j * os + s) * 2;
                for (int pair = 0; pair < 2; ++pair) {
                    uint32_t a_word = 0, b_word = 0;
                    for (int side = 0; side < 2; ++side) {
                        int a = 2 * pair + side;
                        complex_t clean = rotate(tx, ideal[a].direct);
                        complex_t u = rotate(tx, ray[a].direct);
                        if (echo > 0) {
                            unsigned d = tick - ray[a].lag;
                            complex_t now = link.delay[d & (TAP - 1)],
                                      old = link.delay[(d - 1) & (TAP - 1)];
                            float f = ray[a].fraction;
                            complex_t delayed = {now.i + f * (old.i - now.i), now.q + f * (old.q - now.q)};
                            u = add(u, rotate(delayed, ray[a].reflected));
                        }
                        if (hits_at[k] || (active && interference > 0)) {
                            complex_t interferer = rotate(event, ideal[a].direct);
                            interferer.i *= 1.0f / 80;
                            interferer.q *= 1.0f / 80;
                            u = hits_at[k] ? interferer : add(u, interferer);
                        }
                        uint32_t random = rnd(&link.noise);
                        u = add(u, phasor(random >> 20, sigma * radial[random & (LUT - 1)]));
                        if (os == 1) {
                            u = narrow(front[0].fir[a], tick, u);
                            clean = narrow(front[1].fir[a], tick, clean);
                        }
                        u.i = u.i * gain + ray[a].dc.i;
                        u.q = u.q * gain + ray[a].dc.q;
                        clean.i *= nominal;
                        clean.q *= nominal;
                        a_word |= pack(u) << (16 * side);
                        b_word |= pack(clean) << (16 * side);
                    }
                    iq[pair] = a_word;
                    ref[pair] = b_word;
                }
            }
        }
        block(0, m, impaired + start);
        block(1, m, reference + start);
    }
    link.older = fm[count - 2];
    link.previous = fm[count - 1];
    link.clock += picture * speed - count;
    return n;
}
