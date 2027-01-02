// SPDX-License-Identifier: AGPL-3.0-or-later
/* Offline 15.36 MS/s Pigeon comparison. Read signed IQ8, four aligned I,Q pairs
 * per sample, or synthesize simultaneous receivers from known clean FM-S8.
 * The live single-channel FM stream cannot be used as a multi-receiver capture. */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../pigeon/diversity.h"
#include "../pigeon/rows.h"
#include "../view/fm_cvbs_demod.h"
#include "../view/pigeon_stream.h"

enum { BLOCK = 3840, CASES = 3 };
typedef struct {
    pr_encoder encoder;
    pr_receiver receiver;
    pr_diversity diversity;
    uint64_t errors, y_error, pixels, full_error, full_pixels;
    unsigned worst_rows;
} path;
static path paths[CASES], clean;
static unsigned clean_size;
static uint8_t reference[PR_WIDTH * PR_MAX_H];
static int frame(void *ctx, const uint8_t *nv12, unsigned size) {
    path *p = ctx;
    if (!nv12 || (size != PR_WIDTH*240*3/2 && size != PR_WIDTH*288*3/2)) return -1;
    /* The synthetic chart is stationary. Compare complete fields only, away
     * from vertical blanking. Report missing fields separately. */
    if (p == &clean) {
        memcpy(reference, nv12, size*2/3);
        clean_size = size;
    } else if (size == clean_size) {
        const unsigned height = size * 2 / (3 * PR_WIDTH);
        unsigned bad = 0;
        for (unsigned y = 0; y < height; ++y) {
            unsigned error = 0;
            for (unsigned i = y * PR_WIDTH; i < (y + 1) * PR_WIDTH; ++i)
                error += abs((int)nv12[i] - reference[i]);
            bad += error > 40 * PR_WIDTH;
            p->full_error += error;
            p->full_pixels += PR_WIDTH;
            if (y >= 12 && y + 12 < height) {
                p->y_error += error;
                p->pixels += PR_WIDTH;
            }
        }
        if (bad > p->worst_rows) p->worst_rows = bad;
    }
    return 0;
}
static int record(void *ctx, const uint8_t *data, unsigned size) {
    pr_receive(&((path *)ctx)->receiver, data, size, frame, ctx);
    return 0;
}
static uint8_t lut[IQP_LUT_SIZE];
static uint32_t rng = 789;
static int noise(void) {
    int sum = 0;
    for (int j = 0; j < 4; j++) {
        rng = rng * 1664525u + 1013904223u;
        sum += (int)(rng >> 24);
    }
    return (sum - 510) / 11;
}
static int8_t quant(int x) { return x < -128 ? -128 : x > 127 ? 127 : x; }

static unsigned shift;
static void simulate(int8_t *iq, const int8_t *s, size_t n, size_t off, const char *mode) {
    const int fade = !strcmp(mode,"fade"), shared = !strcmp(mode,"shared");
    const int strong = !strcmp(mode,"strong"), weak = !strcmp(mode,"weak");
    static uint8_t phase;
    static const int rotate[] = { 0, 37, 99, 178 };
    for (size_t k = 0; k < n; k++) {
        phase += s[k];
        for (int a = 0; a < 4; a++) {
            double angle = (phase + rotate[a]) * (6.283185307179586 / 256);
            int amp = strong ? 86 : weak ? 30 : 48;
            if (fade && ((off+k)/230400)%4 == (unsigned)a) amp = 2;
            if (shared && ((off+k+shift)/230400)%4 == 0) amp = 2;
            iq[8*k+2*a]   = quant((int)lround(amp * cos(angle)) + noise());
            iq[8*k+2*a+1] = quant((int)lround(amp * sin(angle)) + noise());
        }
    }
}

/* Reject dead lanes and exact aliases. This does not certify that two
 * distinct lanes correspond to independent physical antennas. */
static int distinct(const int8_t *iq, size_t n) {
    for (int a = 0; a < 4; a++) {
        int varies = 0, differs = 0;
        for (size_t k = 0; k < n; k++) {
            const int8_t *x = iq + 8*k;
            if (memcmp(x+2*a, iq+2*a, 2)) varies = 1;
            for (int b = 0; b < a; b++)
                if (memcmp(x+2*a, x+2*b, 2)) differs |= 1 << b;
        }
        if (!varies || differs != (1<<a)-1) return 0;
    }
    return 1;
}
int main(int argc, char **argv) {
    if (argc < 2 || argc > 4) return 2;
    if (argc == 4) {
        char *end;
        unsigned long slot = strtoul(argv[3], &end, 10);
        if (strcmp(argv[1],"shared") || end == argv[3] || *end || slot >= 24) return 2;
        shift = (unsigned)slot * 38400; /* 2.5 ms per slot, 60 ms period */
    }
    if (argc >= 3) rng = (uint32_t)strtoul(argv[2],NULL,10);
    if (strcmp(argv[1],"iq8x4") && strcmp(argv[1],"equal") && strcmp(argv[1],"fade") &&
        strcmp(argv[1],"strong") && strcmp(argv[1],"weak") && strcmp(argv[1],"shared")) return 2;
    const int synthetic = strcmp(argv[1],"iq8x4") != 0;
    size_t total = 0;
    iqp_build_phase_lut(lut);
    pr_init(&clean.encoder,0,record,&clean);
    for (int a = 0; a < CASES; a++) {
        pr_init(&paths[a].encoder,0,record,&paths[a]);
        pr_diversity_reset(&paths[a].diversity);
    }
    for (;;) {
        int8_t step[BLOCK], iq[8*BLOCK], use[8*BLOCK];
        int8_t fm[BLOCK];
        size_t n = synthetic ? fread(step,1,sizeof step,stdin) : fread(iq,1,sizeof iq,stdin);
        if (ferror(stdin)) return 2;
        if (!n) break;
        if (synthetic) {
            simulate(iq,step,n,total,argv[1]);
            if (pr_feed(&clean.encoder,step,(unsigned)n)) return 2;
        }
        else {
            if (n%8) return 2;
            n /= 8;
            if (n < 32 || !distinct(iq,n)) {
                fprintf(stderr,"Insufficient, constant or duplicated IQ lanes at %zu\n",total);
                return 2;
            }
        }
        for (int a = 0; a < CASES; a++) {
            const int lanes = 1 << a;
            memset(use,0,8*n);
            for (size_t i = 0; i < n; i++) memcpy(use + 8*i, iq + 8*i, 2*lanes);
            if (pr_diversity_fm(&paths[a].diversity,use,(int)n,lut,fm)) return 2;
            for (size_t i = 0; synthetic && i < n; i++) {
                int d = (int8_t)(fm[i] - step[i]);
                if (total || i) paths[a].errors += d*d;
            }
            if (pr_feed(&paths[a].encoder,fm,(unsigned)n)) return 2;
        }
        total += n;
    }
    if (total < BLOCK || (synthetic && pr_flush(&clean.encoder))) return 2;
    for (int a = 0; a < CASES; a++) {
        if (pr_flush(&paths[a].encoder)) return 2;
        printf("%s lanes=%d samples=%zu fields=%u on_time=%u lines=%u",argv[1],1<<a,total,
               paths[a].receiver.complete,paths[a].encoder.demod.hsync_on_time,paths[a].encoder.demod.line_ctr);
        if (synthetic) printf(" fm_rmse=%.3f",sqrt((double)paths[a].errors/(total-1)));
        if (paths[a].pixels) printf(" y_mae=%.3f compared=%llu", (double)paths[a].y_error/paths[a].pixels,
                                     (unsigned long long)paths[a].pixels);
        if (paths[a].full_pixels)
            printf(" full_mae=%.3f full_pixels=%llu worst_rows=%u",
                   (double)paths[a].full_error / paths[a].full_pixels,
                   (unsigned long long)paths[a].full_pixels, paths[a].worst_rows);
        puts("");
    }
    return 0;
}
