// SPDX-License-Identifier: AGPL-3.0-or-later
// The candidate has no access to the source, the RF schedule or the clean picture.
#include <stdint.h>
#include <string.h>
#include "../../../view/fm_cvbs_demod.h"
#include "../../../view/iq_pack.h"
#include "../../channel.h"
#ifdef LAB_TRIAL
#include "experiment.h"
#else
// Independent upstream paths when no experiments are installed.
static void lab_reset(void) {}
#define lab_process fm_cvbs_process_phase8
#define lab_picture(d, strength) (d)
#endif

// The browser supplies Math, and Wasm itself provides bulk memory operations.
void *memcpy(void *dst, const void *src, size_t n) { return __builtin_memcpy(dst, src, n); }
void *memmove(void *dst, const void *src, size_t n) { return __builtin_memmove(dst, src, n); }
void *memset(void *dst, int c, size_t n) { return __builtin_memset(dst, c, n); }

enum { RATE = 15360000, PIECE = IQP_SMALL_N, W = CVBS_OUT_W, H = CVBS_OUT_H_MAX };
#ifdef LAB_PICTURE_ONLY
enum { SHARE_DECODE = 1 };
#else
enum { SHARE_DECODE = 0 };
#endif
static uint8_t source[H * W * 4], phase[307200];
static struct {
    uint8_t y[W * H], uv[W * H];
    int previous, shown;
} screens[3];
static fm_cvbs_demod_t rx[3];
static uint32_t rgb[W * H];
static float stats[22], share[2];
static int fields[2], enabled, height;

uint8_t *sim_input(void) { return source; }
float *sim_stats(void) { return stats; }

void sim_reset(int pal, uint32_t seed) {
    height = pal ? 288 : 240;
    channel_init(pal, seed);
    lab_reset();
    for (int i = 0; i < 3; i++) {
        memset(screens[i].y, 16, sizeof screens[i].y);
        memset(screens[i].uv, 128, sizeof screens[i].uv);
        screens[i].previous = 240;
        screens[i].shown = 0;
        fm_cvbs_init(&rx[i], RATE, 1);
        rx[i].despike = CVBS_CLICK_IMPULSES;
        rx[i].steady_black = 1;
    }
    memset(share, 0, sizeof share);
    memset(fields, 0, sizeof fields);
    memset(stats, 0, sizeof stats);
}

static inline int mag(int v) { return v < 0 ? -v : v; }
static inline unsigned clip(int n) { return n < 0 ? 0 : n > 255 ? 255 : (unsigned)n; }

static void display_field(int i, const fm_cvbs_demod_t *d) {
    // Preserve the last complete field across sync loss. The decoder's out_h
    // already describes the next field when we see a completion.
    screens[i].shown = screens[i].previous;
    screens[i].previous = d->out_h == 288 ? 288 : 240;
    int n = screens[i].shown < height ? screens[i].shown : height;
    memcpy(screens[i].y, d->out_y, W * n);
    for (int r = 0; r < n; r++) {
        for (int x = 0; x < W / 2; x++) {
            screens[i].uv[r * W + x * 2] = d->out_c[0][r][x];
            screens[i].uv[r * W + x * 2 + 1] = d->out_c[1][r][x];
        }
    }
    if (n < height) {
        memset(screens[i].y + n * W, 16, W * (height - n));
        memset(screens[i].uv + n * W, 128, W * (height - n));
    }
}

// Studio-range Rec.709. Convert on demand, without touching the histories.
// The caller must copy the result before asking for the next picture.
uint32_t *sim_output(int i) {
    if (i == 1 && !enabled) i = 0;
    const uint8_t *y = screens[i].y, *uv = screens[i].uv;
    for (int r = 0; r < height; ++r) {
        for (int x = 0; x < W; x += 2) {
            int k = r * W + x, u = uv[k] - 128, v = uv[k+1] - 128;
            for (int j = r * W + x; j < r * W + x + 2; j++) {
                int l = 298 * (y[j] - 16) + 128;
                rgb[j] = 0xff000000u | clip((l + 459*v) >> 8) |
                    (clip((l - 55*u - 136*v) >> 8) << 8) | (clip((l + 541*u) >> 8) << 16);
            }
        }
    }
    return rgb;
}

// Around blanking the field origins can legitimately differ by a whole field.
static float phase_error(const fm_cvbs_demod_t *d) {
    float t, period;
    int32_t here, ref;
    if (!fm_cvbs_field(d, &here, &t) || !fm_cvbs_field(&rx[2], &ref, &period) || period <= 0)
        return -1;
    float dt = mag(here - ref);
    dt -= period * (int)(dt / period);
    return (dt > period * 0.5f ? period - dt : dt) / rx[2].p_est;
}

// Score unscaled 4:2:2 pixels against a separately decoded clean reference.
void sim_render(int on) {
    enabled = on;
    const int b = on ? 1 : 0;
    const uint8_t *a_y = screens[0].y, *b_y = screens[b].y, *ref_y = screens[2].y;
    const uint8_t *a_uv = screens[0].uv, *b_uv = screens[b].uv, *ref_uv = screens[2].uv;
    unsigned ya=0, yb=0, ca=0, cb=0, spikes_a=0, spikes_b=0;
    unsigned changed=0, color=0, fixed=0, added=0;
    const int area = W * height;
    for (int j=0; j<area; j++) {
        int a = mag(a_y[j]-ref_y[j]), v = mag(b_y[j]-ref_y[j]);
        ya += a;
        yb += v;
        changed += a_y[j] != b_y[j];
        spikes_a += a > 64;
        spikes_b += v > 64;
        fixed += a > 64 && v <= 64;
        added += a <= 64 && v > 64;
    }
    for (int j=0; j<area; j++) {
        ca += mag(a_uv[j]-ref_uv[j]);
        cb += mag(b_uv[j]-ref_uv[j]);
        color += a_uv[j] != b_uv[j];
    }
    for (int i=0; i<2; i++) {
        int k = SHARE_DECODE ? 0 : (i ? b : 0);
        stats[i] = (i ? yb : ya) / (float)area;
        stats[2+i] = i ? spikes_b : spikes_a;
        stats[4+i] = share[k];
        stats[6+i] = rx[k].v_locked;
        stats[8+i] = rx[k].hsync_locked;
        stats[10+i] = fields[k];
        stats[12+i] = screens[k].shown;
        stats[14+i] = phase_error(&rx[k]);
        stats[17+i] = (i ? cb : ca) / (float)area;
    }
    stats[16] = changed;
    stats[19] = color;
    stats[20] = fixed;
    stats[21] = added;
}

void sim_step(float cnr, float echo, float interference, float fade, float burst, int hits, float strength) {
    int count = channel_field(source, phase, cnr, echo, interference, fade, burst);
    channel_phase_hits(phase, count, hits);
    const uint8_t *pristine = channel_clean();
    for (int i=0; i<3; ++i) {
        if (SHARE_DECODE && i == 1) continue;
        fm_cvbs_demod_t *d = &rx[i];
        const unsigned before = d->hsync_on_time;
        int completed = 0;
        // As in view.c, hand off a completed picture before active rows of
        // the next one can overwrite it. Each path can end at a different time.
        for (int j=0; j<count; j+=PIECE) {
            int n = count-j < PIECE ? count-j : PIECE;
            int ends = i == 1 ? lab_process(d, phase+j, n) :
                fm_cvbs_process_phase8(d, (i == 2 ? pristine : phase)+j, n);
            if (ends) {
                display_field(i, i == 1 ? lab_picture(d, strength) : d);
                // Picture-only adapters copy their input before modifying it.
                // Recovery changes demodulator state and always has its own path.
                if (SHARE_DECODE && i == 0) display_field(1, lab_picture(d, strength));
                completed += ends;
            }
        }
        if (i < 2) {
            float rate = (d->hsync_on_time-before) / (height == 288 ? 312.5f : 262.5f);
            share[i] = rate > 1 ? 1 : rate;
            fields[i] = completed;
        }
    }
}
