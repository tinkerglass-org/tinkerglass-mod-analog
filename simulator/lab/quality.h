// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef LAB_QUALITY_H
#define LAB_QUALITY_H
#include <stdint.h>

typedef struct {
    double y_mae, uv_mae, edge_pct, osd_pct, wire_pct, temporal_mae, motion_mae;
    int large;
} quality_t;

/* Each call scores the most recently exposed NV12 pair. prev_* may be NULL.
 * -1 means undefined (no target pixels or temporal history). */
quality_t quality(const uint8_t *y, const uint8_t *uv, const uint8_t *ref, const uint8_t *ref_uv,
                  const uint8_t *prev, const uint8_t *prev_ref, int chart);
#endif
