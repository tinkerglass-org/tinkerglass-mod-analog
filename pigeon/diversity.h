// SPDX-License-Identifier: AGPL-3.0-or-later
/* IQ capture/replay boundary, upstream of the Pigeon row encoder. Inputs must
 * share clock, sample index and gain scale. Never pass USB FM-S8 here.
 * Caller supplies a shared iqp_build_phase_lut() table and resets on retune,
 * gaps or topology changes. No frame buffers or heap allocation. */
#ifndef PR_DIVERSITY_H
#define PR_DIVERSITY_H
#include "../view/mrc4.h"
#include "../view/iq_pack.h"

typedef struct {
    mrc4_t mrc;
    uint8_t last;
    unsigned have;
} pr_diversity;

static inline void pr_diversity_reset(pr_diversity *d) {
    mrc4_reset(&d->mrc);
    d->have = d->last = 0;
}

/* Same signed IQ8X4 layout as TinkerGlass. Zero both components of absent
 * lanes. Keep phase across blocks, except when the reference changes. */
static inline int pr_diversity_fm(pr_diversity *d, const int8_t *iq, int n,
                                  const uint8_t *lut, int8_t *fm) {
    if (!d || !iq || n <= 0 || n > 4096 || !lut || !fm) return -1;
    const int ref = d->mrc.w.ref;
    uint8_t *ph = (uint8_t *)fm;
    mrc4_phase(&d->mrc, iq, n, lut, ph);
    if (!d->have || ref != d->mrc.w.ref) d->last = ph[0];
    for (int i = 0; i < n; i++) {
        uint8_t current = ph[i];
        ph[i] = current - d->last;
        d->last = current;
    }
    d->have = 1;
    return 0;
}
#endif
