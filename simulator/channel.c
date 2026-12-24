// SPDX-License-Identifier: AGPL-3.0-or-later
/* PC simulator. Make a composite waveform and FM carrier before adding any
 * channel impairments. Both paths go through the real phase8 discriminator.
 * No receiver state, pilot telemetry or knowledge of the decoder's errors. */
#include "channel.h"
#include <math.h>

#define FS 15360000
#define TAU 6.28318530717958647692
#define TABLE 4096
#define WIDTH 640
#define BEACON_PERIOD 1572864   /* 102.4 ms */
#define PACKET_PERIOD 173568    /* 11.3 ms */

/* The carrier and subcarrier use wrapping 32-bit phase accumulators. */
static float wave[TABLE + TABLE / 4], radius[TABLE];
static uint8_t pristine[307200];
static struct {
    int pal;
    uint32_t rng, hits, field, carrier, colour, colour_step, echo_phase, fade_phase;
    uint32_t delay[8], cursor;
    unsigned beacon, packet;
} channel;

const uint8_t *channel_clean(void) { return pristine; }

static inline uint32_t next(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    return *state = x;
}

static inline uint32_t random32(void) { return next(&channel.rng); }

void channel_init(int pal, uint32_t seed) {
    static int ready;
    if (!ready) {
        for (int j = 0; j < TABLE + TABLE / 4; j++)
            wave[j] = (float)sin(j * (TAU / TABLE));
        /* Circular Gaussian noise in polar form. E[|noise|^2] = 1. */
        for (int j = 0; j < TABLE; j++)
            radius[j] = sqrtf((float)-log((j + 0.5) / TABLE));
        ready = 1;
    }
    channel.pal = !!pal;
    channel.rng = seed ? seed : 0x799bc42du;
    channel.hits = channel.rng ^ 0x9e3779b9u;
    if (!channel.hits) channel.hits = 1;
    channel.field = channel.carrier = channel.colour = channel.cursor = 0;
    channel.colour_step = (uint32_t)((pal ? 4433618.75 : 315000000.0 / 88) * 4294967296.0 / FS + 0.5);
    channel.echo_phase = random32();
    channel.fade_phase = random32();
    channel.beacon = random32() % BEACON_PERIOD;
    channel.packet = random32() % PACKET_PERIOD;
    for (int j = 0; j < 8; j++) channel.delay[j] = 0;
}

/* RGB to the U/V axes used by the decoder. The picture has less chroma
 * bandwidth than luma. Smooth before modulation so that hard edges do not
 * put the whole image bandwidth on either side of the colour subcarrier. */
typedef struct { float y, u, v; } yuv;
static yuv row[WIDTH + 1], raw[WIDTH + 4];
static void camera_line(const uint8_t *src) {
    for (int x = 0; x < WIDTH; x++, src += 4) {
        float y = 0.299f * src[0] + 0.587f * src[1] + 0.114f * src[2];
        raw[x + 2] = (yuv){y / 255, (src[2] - y) * (0.492f / 255), (src[0] - y) * (0.877f / 255)};
    }
    raw[0] = raw[1] = raw[2];
    raw[WIDTH + 3] = raw[WIDTH + 2] = raw[WIDTH + 1];
    for (int x = 0; x < WIDTH; x++) {
        const yuv *p = raw + x + 2;
        row[x].y = (p[-1].y + 6 * p[0].y + p[1].y) * 0.125f;
        row[x].u = (p[-2].u + p[2].u + 4 * (p[-1].u + p[1].u) + 6 * p[0].u) * 0.0625f;
        row[x].v = (p[-2].v + p[2].v + 4 * (p[-1].v + p[1].v) + 6 * p[0].v) * 0.0625f;
    }
    row[WIDTH] = row[WIDTH - 1];
}

/* atan2 to one byte. Around pi/4 the argument of the polynomial stays in
 * [-1,1]. The fit error is small compared to one phase8 quantization step. */
static inline uint8_t angle8(float i, float q) {
    float a = fabsf(i), b = fabsf(q);
    float t = (b - a) / (a + b + 1e-24f), s = t * t;
    float ang = t * (0.999866f + s * (-0.3302995f + s * (0.180141f +
                s * (-0.085133f + s * 0.0208351f))));
    int u = (int)(32.5f + (float)(256 / TAU) * ang);
    if (i < 0) u = 128 - u;
    return (uint8_t)(q < 0 ? -u : u);
}

/* Four fixed paths with phases and powers (.36, .25, .25, .14). The
 * independent circular receiver noises therefore combine to the selected
 * CNR for ideal weights. The real combiner must estimate those weights. */
static inline uint32_t adc(float x) {
    int n = (int)(x + 128.0f);
    return (uint8_t)((n < 0 ? 0 : n > 255 ? 255 : n) - 128);
}

static inline void antennas(uint32_t *dst, float i, float q, float sigma) {
    static const float re[4] = {0.60f, 0.30f, -0.40f, 0};
    static const float im[4] = {0, 0.40f, 0.30f, -0.37416574f};
    for (int pair = 0; pair < 2; pair++) {
        uint32_t word = 0;
        for (int side = 0; side < 2; side++) {
            int a = 2 * pair + side;
            float u = re[a] * i - im[a] * q, v = re[a] * q + im[a] * i;
            if (sigma > 0) {
                uint32_t r = random32();
                unsigned p = r >> 20;
                float amp = sigma * radius[r & (TABLE - 1)];
                u += amp * wave[p + TABLE / 4];
                v += amp * wave[p];
            }
            word |= (adc(u) | adc(v) << 8) << (16 * side);
        }
        dst[pair] = word;
    }
}

/* One half-line of narrowband FM. The time-varying echo is a delayed copy
 * of the modulated carrier, not a displaced copy of the decoded pixels. */
static void receive(const float *video, int n, uint8_t *ref, uint8_t *out,
                    uint32_t *iq, uint32_t *clean, float scale,
                    float noise, float echo, float interference, float fade) {
    /* Wideband interference in short packets, plus a longer beacon-like
     * burst every 102.4 ms. Round the envelopes to half-line boundaries. */
    if (interference > 0 && (channel.beacon < 19100 || channel.packet < 3900))
        noise = sqrtf(noise * noise + 2.25f * interference * interference);
    channel.beacon = (channel.beacon + n) % BEACON_PERIOD;
    channel.packet = (channel.packet + n) % PACKET_PERIOD;
    float env = 0.5f + 0.5f * wave[channel.fade_phase >> 20];
    float gain = 1.0f - 0.98f * fade * env * env;
    const uint32_t rot = channel.echo_phase;
    channel.echo_phase += (uint32_t)(n * (4294967296.0 * 7.3 / FS));
    channel.fade_phase += (uint32_t)(n * (4294967296.0 * 4.6 / FS));
    uint32_t carrier = channel.carrier, cursor = channel.cursor;
    for (int j = 0; j < n; j++, cursor++) {
        /* Sync tip to peak white spans 5.48 MHz NTSC, 5.59 MHz PAL. */
        float delta = -0.56f + 1.6f * video[j];
        uint32_t step = (uint32_t)(int32_t)(delta * (float)(4294967296.0 / TAU));
        carrier += step;
        uint32_t delayed = channel.delay[(cursor - 5u) & 7] + rot;
        channel.delay[cursor & 7] = carrier;
        ref[j] = (uint8_t)((carrier + 0x800000u) >> 24);
        if (iq) {
            /* Hold frequency between video samples. A pair of noise samples
             * has twice the variance before the receiver averages them. */
            uint32_t mid = carrier - (uint32_t)((int32_t)step / 2);
            uint32_t old = channel.delay[(cursor - 6u) & 7] + rot;
            uint32_t half_echo = delayed - (uint32_t)((int32_t)(delayed - old) / 2);
            for (int sub = 0; sub < 2; sub++) {
                unsigned t = (sub ? carrier : mid) >> 20;
                unsigned e = (sub ? delayed : half_echo) >> 20;
                float i = wave[t + TABLE / 4], q = wave[t];
                antennas(clean + 4*j + 2*sub, 68*i, 68*q, 0);
                antennas(iq + 4*j + 2*sub, scale * (gain*i + echo*wave[e + TABLE / 4]),
                         scale * (gain*q + echo*wave[e]), scale * 1.41421356f * noise);
            }
            continue;
        }
        unsigned t = carrier >> 20, e = delayed >> 20;
        uint32_t r = random32();
        unsigned a = r >> 20;
        float amp = noise * radius[r & (TABLE - 1)];
        float i = gain * wave[t + TABLE / 4] + echo * wave[e + TABLE / 4] + amp * wave[a + TABLE / 4];
        float q = gain * wave[t] + echo * wave[e] + amp * wave[a];
        out[j] = noise == 0 && echo == 0 ? ref[j] : angle8(i, q);
    }
    channel.carrier = carrier;
    channel.cursor = cursor;
}

static int generate(const uint8_t *rgba, uint8_t *phase, uint32_t *iq, uint32_t *clean,
                    float cnr_db, float echo, float interference, float fade, float burst) {
    const int pal = channel.pal, odd = channel.field & 1;
    const int count = pal ? 307200 : 256256;  /* 50 or 60000/1001 fields/s */
    const int halves = pal ? 625 : 525, broad = pal ? 5 : 6;
    const int height = pal ? 288 : 240;
    const float sync = pal ? -3.0f / 7.0f : -0.4f;
    const float begin = pal ? 10.5f : 9.6f, span = pal ? 52.0f : 52.4f;
    const float noise = cnr_db >= 60 ? 0.0f : (float)pow(10.0, -0.05 * cnr_db);
    /* Fixed level within a field, no hardware AGC model. */
    const float scale = 68.0f / sqrtf(1.0f + 8.0f * noise * noise);
    const uint32_t step = channel.colour_step;
    uint32_t osc = channel.colour;
    float video[512];
    /* Count on the full-frame line grid, starting each field at the first
     * broad vertical pulse. An odd field begins halfway through a line. */
    for (int h = 0; h < halves; h++) {
        int first = (h * count + halves - 1) / halves;
        int end = ((h + 1) * count + halves - 1) / halves;
        int half = h + odd, line = half / 2, second = half & 1;
        int y = line - (pal ? 23 : 20);
        int active = y >= 0 && y < height;
        const float sign = pal && ((line + (channel.field >> 1)) & 1) ? -1 : 1;
        const int vertical = h < 2 * broad || (!active && h >= halves - broad);
        const float sync_end = vertical ? (h < broad ? 27.1f : 2.3f) : (second ? 0.0f : 4.7f);
        float start = (float)(first * halves - h * count) / halves;
        float line_offset = second ? (float)count / halves : 0;
        if (active && !second) camera_line(rgba + y * WIDTH * 4);
        for (int j = 0; j < end - first; j++, osc += step) {
            float t = (start + j) * (1e6f / FS);
            float us = (start + j + line_offset) * (1e6f / FS);
            /* Approximate finite camera/link bandwidth with a fixed 0.65x
             * subcarrier response. Both reference and picture see it, so
             * the receiver's automatic colour control can restore the gain. */
            float c = 0.65f * wave[(osc >> 20) + TABLE / 4], s = 0.65f * sign * wave[osc >> 20];
            if (t < sync_end) video[j] = sync;
            else if (!vertical && us >= 5.3f && us < 7.9f)
                video[j] = burst * (pal ? -0.15152288f * (c + s) : -0.2f * c);
            else if (active && us >= begin && us < begin + span) {
                float x = (us - begin) * (WIDTH / span) - 0.5f;
                if (x < 0) x = 0;
                int u = (int)x;
                float f = x - u;
                yuv a = row[u], b = row[u + 1];
                video[j] = a.y + f * (b.y - a.y) + (a.u + f * (b.u - a.u)) * c - (a.v + f * (b.v - a.v)) * s;
            } else video[j] = 0;
        }
        receive(video, end - first, pristine + first, phase ? phase + first : 0,
                iq ? iq + 4*first : 0, clean ? clean + 4*first : 0, scale,
                noise, echo, interference, fade);
    }
    channel.colour = osc;
    channel.field++;
    return count;
}

int channel_field(const uint8_t *rgba, uint8_t *phase, float cnr_db,
                  float echo, float interference, float fade, float burst) {
    return generate(rgba, phase, 0, 0, cnr_db, echo, interference, fade, burst);
}

#ifdef SIM_PREVIEW
// In the single-path preview a strong interferer dominates the phase during a
// burst. As in the antenna simulation, events never perturb background noise.
void channel_phase_hits(uint8_t *phase, int count, int hits) {
    for (int j = 0; j < hits; j++) {
        int start = next(&channel.hits) % count;
        int length = 4 + next(&channel.hits) % 13;
        if (length > count - start) length = count - start;
        for (int k = 0; k < length; k++)
            phase[start + k] = (uint8_t)(next(&channel.hits) >> 24);
    }
}
#endif

int channel_iq(const uint8_t *rgba, uint32_t *iq, uint32_t *clean, float cnr_db,
               float echo, float interference, float fade, float burst, int hits) {
    int count = generate(rgba, 0, iq, clean, cnr_db, echo, interference, fade, burst);
    /* Strong shared wideband interference dominates 4–16 output samples per
     * event. Events may overlap. Changing the count leaves background noise
     * and the clean input untouched. */
    for (int j = 0; j < hits; j++) {
        int start = next(&channel.hits) % count;
        int length = 4 + next(&channel.hits) % 13;
        if (length > count-start) length = count-start;
        for (int k = 0; k < 2*length; k++) {
            unsigned t = next(&channel.hits) >> 20;
            antennas(iq + 4*start + 2*k, 178*wave[t + TABLE / 4], 178*wave[t], 0);
        }
    }
    return count;
}
