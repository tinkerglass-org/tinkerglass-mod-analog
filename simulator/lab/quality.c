// SPDX-License-Identifier: AGPL-3.0-or-later
#include "quality.h"
#include "../../view/picture.h"
#include <stdlib.h>

enum { W = PIC_W, H = PIC_H, AREA = W * H };
static double ratio(unsigned value, unsigned n) {
    return n ? (double)value / n : -1;
}

quality_t quality(const uint8_t *y, const uint8_t *uv, const uint8_t *ref, const uint8_t *ref_uv,
                  const uint8_t *prev, const uint8_t *prev_ref, int chart) {
    unsigned dy = 0, duv = 0, edges = 0, kept = 0, large = 0, dt = 0, moving = 0, motion = 0;
    unsigned bright = 0, lit = 0, dark = 0, unlit = 0, wire = 0, found = 0;
    for (int j = 0; j < AREA; j++) {
        int err = abs(y[j] - ref[j]);
        dy += err;
        large += err > 64;
        if (prev && prev_ref) {
            int step = ref[j] - prev_ref[j];
            int change = abs(y[j] - prev[j] - step);
            dt += change;
            if (abs(step) >= 28) {
                moving++;
                motion += err;
            }
        }
    }
    for (int j = 0; j < AREA / 2; j++)
        duv += abs(uv[j] - ref_uv[j]);
    // Stronger of the two signed clean gradients. Require matching polarity,
    // at least half the contrast and a believable absolute pixel value.
    for (int v = 3; v < H - 3; v += 2) {
        for (int x = 3; x < W - 3; x += 2) {
            int j = v * W + x;
            int gx = ref[j + 3] - ref[j - 3], gy = ref[j + 3 * W] - ref[j - 3 * W];
            int h = abs(gx) > abs(gy) ? 3 : 3 * W;
            int g = ref[j + h] - ref[j - h];
            if (abs(g) < 40)
                continue;
            int q = y[j + h] - y[j - h];
            kept += q * g > 0 && 2 * abs(q) >= abs(g) && abs(y[j] - ref[j]) <= 32;
            edges++;
        }
    }
    if (chart) {
        // Match known test regions against the decoded clean image. Reject
        // transitional pixels and balance foreground/background separately.
        for (int v = 15 * H / 240; v < 35 * H / 240; v++)
            for (int x = 38 * W / 640; x < 198 * W / 640; x++) {
                int j = v * W + x;
                if (ref[j] >= 158) {
                    bright++;
                    lit += y[j] >= 115;
                }
                if (ref[j] <= 76) {
                    dark++;
                    unlit += y[j] < 115;
                }
            }
        for (int v = 20 * H / 240; v < 82 * H / 240; v++)
            for (int x = 422 * W / 640; x < 600 * W / 640; x++) {
                int j = v * W + x;
                if (ref[j] > 125 || ref[j - 15 * W] + ref[j + 15 * W] - 2 * ref[j] < 74)
                    continue;
                wire++;
                found += y[j - 15 * W] + y[j + 15 * W] - 2 * y[j] >= 40 && abs(y[j] - ref[j]) <= 32;
            }
    }
    return (quality_t){.y_mae = ratio(dy, AREA),
                       .uv_mae = ratio(duv, AREA / 2),
                       .large = (int)large,
                       .edge_pct = edges ? 100 * ratio(kept, edges) : -1,
                       .osd_pct = bright && dark ? 50 * (ratio(lit, bright) + ratio(unlit, dark)) : -1,
                       .wire_pct = wire ? 100 * ratio(found, wire) : -1,
                       .temporal_mae = prev && prev_ref ? ratio(dt, AREA) : -1,
                       .motion_mae = ratio(motion, moving)};
}
