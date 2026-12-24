// SPDX-License-Identifier: AGPL-3.0-or-later
/* cc -O2 -std=c11 simulator/lab/test_quality.c simulator/lab/quality.c -lm -o /tmp/test_quality */
#include "quality.h"
#include "../../view/picture.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum { W = PIC_W, H = PIC_H, AREA = W * H };
static uint8_t y[AREA], ref[AREA], prev[AREA], old_ref[AREA], uv[AREA / 2], ref_uv[AREA / 2];

static quality_t score(int chart) {
    return quality(y, uv, ref, ref_uv, NULL, NULL, chart);
}

static quality_t temporal(void) {
    return quality(y, uv, ref, ref_uv, prev, old_ref, 0);
}

static void flat_and_color(void) {
    memset(y, 120, AREA);
    memset(ref, 120, AREA);
    memset(uv, 128, AREA / 2);
    memset(ref_uv, 128, AREA / 2);
    quality_t q = score(1);
    assert(q.y_mae == 0 && q.uv_mae == 0 && q.large == 0);
    assert(q.edge_pct == -1 && q.wire_pct == -1 && q.osd_pct == -1);
    assert(q.temporal_mae == -1 && q.motion_mae == -1);
    q = quality(y, uv, ref, ref_uv, prev, NULL, 0);
    assert(q.temporal_mae == -1 && q.motion_mae == -1);
    q = quality(y, uv, ref, ref_uv, NULL, old_ref, 0);
    assert(q.temporal_mae == -1 && q.motion_mae == -1);

    /* Opposite signed chroma errors in both interleaved planes must add. */
    for (int k = 0; k < AREA / 2; k += 2) {
        uv[k] = 152;
        uv[k + 1] = 120;
    }
    q = score(0);
    assert(q.uv_mae == 16 && q.y_mae == 0 && q.large == 0);
    memset(uv, 128, AREA / 2);
    y[0] = 120 + 64;
    y[1] = 120 - 65;
    q = score(0);
    assert(q.large == 1 && fabs(q.y_mae - 129.0 / AREA) < 1e-12);
}

static void detail(void) {
    /* Vertical stripes of known contrast, visible away from the image edges. */
    for (int k = 0; k < AREA; k++)
        ref[k] = ((k % W) / 20) % 2 ? 170 : 70;
    memcpy(y, ref, AREA);
    assert(score(0).edge_pct == 100);
    memset(y, 120, AREA);
    assert(score(0).edge_pct == 0);
    for (int k = 0; k < AREA; k++)
        y[k] = ref[k] == 170 ? 144 : 96;
    assert(score(0).edge_pct == 0); /* 48% of the clean contrast */
    for (int k = 0; k < AREA; k++)
        y[k] = ref[k] == 170 ? 145 : 95;
    assert(score(0).edge_pct == 100);
    for (int k = 0; k < AREA; k++)
        y[k] = 240 - ref[k];
    assert(score(0).edge_pct == 0);
}

static void chart_regions(void) {
    /* Unequal foreground and background sizes catch unbalanced OSD scoring. */
    memset(ref, 200, AREA);
    memcpy(y, ref, AREA);
    assert(score(1).osd_pct == -1);
    memset(ref, 40, AREA);
    memcpy(y, ref, AREA);
    assert(score(1).osd_pct == -1);
    memset(ref, 200, AREA);
    for (int v = 0; v < H; ++v)
        memset(ref + v * W, 40, 80 * W / 640);
    memcpy(y, ref, AREA);
    assert(score(1).osd_pct == 100);
    memset(y, 200, AREA);
    assert(score(1).osd_pct == 50);
    memset(y, 40, AREA);
    assert(score(1).osd_pct == 50);
    for (int k = 0; k < AREA; k++)
        y[k] = 240 - ref[k];
    assert(score(1).osd_pct == 0);

    /* A thin dark wire against sky is valid detail. A spark cleaner that
     * fills that wire must lose credit even with very low whole-image MAE. */
    int row = 45 * H / 240, left = 450 * W / 640, width = 120 * W / 640;
    memset(ref + row * W + left, 48, width);
    memcpy(y, ref, AREA);
    quality_t q = score(1);
    assert(q.osd_pct == 100 && q.wire_pct == 100);
    q = score(0);
    assert(q.osd_pct == -1 && q.wire_pct == -1);
    memset(y + row * W + left, 200, width);
    q = score(1);
    assert(q.wire_pct == 0 && q.osd_pct == 100 && q.y_mae < 0.1);
    memset(y + row * W + left, 48, width / 2);
    assert(score(1).wire_pct == 50);
}

static void motion(void) {
    memset(prev, 80, AREA);
    memset(old_ref, 80, AREA);
    memset(ref, 80, AREA);
    memset(y, 100, AREA);
    quality_t q = temporal();
    assert(q.temporal_mae == 20 && q.motion_mae == -1);
    memset(prev, 100, AREA);
    q = temporal();
    assert(q.y_mae == 20 && q.temporal_mae == 0 && q.motion_mae == -1);

    /* A displaced high-contrast block should not be labeled as flicker
     * when the candidate follows the same motion as the reference. */
    memset(old_ref, 180, AREA / 4);
    memset(ref + AREA / 4, 180, AREA / 4);
    memcpy(prev, old_ref, AREA);
    memcpy(y, ref, AREA);
    q = temporal();
    assert(q.temporal_mae == 0 && q.motion_mae == 0);
    memcpy(y, prev, AREA);
    q = temporal();
    assert(q.motion_mae == 100 && q.temporal_mae == 50);
    /* At 27 codes change there is no moving set. At 28, just one pixel. */
    memset(ref, 80, AREA);
    memset(old_ref, 80, AREA);
    memset(y, 80, AREA);
    memset(prev, 80, AREA);
    ref[0] = 107;
    assert(temporal().motion_mae == -1);
    ref[1] = 108;
    assert(temporal().motion_mae == 28);
}

int main(void) {
    flat_and_color();
    detail();
    chart_regions();
    motion();
    puts("Quality checks passed: detail, OSD, wire, color, flicker, motion and undefined metrics.");
    return 0;
}
