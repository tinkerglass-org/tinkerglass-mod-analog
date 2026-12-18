// SPDX-License-Identifier: GPL-3.0-or-later
#ifndef ANALOG_N3_FM8_DC_H
#define ANALOG_N3_FM8_DC_H

#include <stddef.h>
#ifndef N3_CHORD_DCF
#define N3_CHORD_DCF 0
#endif
#include "n3cp_ap.h"
#if N3_CHORD_DCF
#include "n3_chord_dcf.h"
#else
#include "dcf.h"
#endif

struct n3_fm8_dc {
    int32_t q10[4];
    uint32_t ma[2];
#if N3_CHORD_DCF
    uint32_t idle[2];
#else
    dcf_t lane[2];
#endif
};

static inline void n3_fm8_dc_reset(struct n3_fm8_dc *s)
{
    for (unsigned i = 0; i < 4; i++) s->q10[i] = 0;
    s->ma[0] = s->ma[1] = 0;
#if N3_CHORD_DCF
    s->idle[0] = s->idle[1] = 0;
#else
    dcf_reset(&s->lane[0]);
    dcf_reset(&s->lane[1]);
#endif
}

/* The CP expects a length and two packed centres per segment. A zero
 * second-lane offset selects single-antenna input. */
static inline uint32_t n3_fm8_dc_frame(struct n3_fm8_dc *s, const uint32_t *src, uint32_t n,
                                       uint32_t ws, uint32_t boff, uint32_t seg[][3], uint32_t *ma)
{
    uint32_t ns = 0;
    for (uint32_t off = 0; off < n; ns++) {
        const uint32_t *p = src + off * ws;
        const int last = ns == N3CP_MAX_SEG - 1u;
        uint32_t len = n - off;
        if (len > 504u && !last) len = 504u;
#if N3_CHORD_DCF
        if (boff) {
            dcf_update2(p, ws, boff, len, DCF_LONG, s->q10, s->ma, s->idle, &seg[ns][1]);
        } else {
            seg[ns][1] = dcf_update(p, ws, len, DCF_LONG, s->q10, s->q10 + 1, s->ma, s->idle);
            seg[ns][2] = 0;
        }
#else
        /* The last descriptor must cover the tail even if another DC step arrives. */
        uint32_t cut = 0;
        seg[ns][1] = dcf_update(p, ws, len, &s->lane[0], s->q10, s->q10 + 1, s->ma, last ? NULL : &cut);
        if (cut) len = cut;
        seg[ns][2] = 0;
        if (boff) {
            seg[ns][2] = dcf_update(p + boff, ws, len, &s->lane[1], s->q10 + 2, s->q10 + 3, s->ma + 1, NULL);
            if (cut) dcf_note_cut(&s->lane[1]);
        }
#endif
        seg[ns][0] = len;
        off += len;
    }
    const uint32_t a = s->ma[0] > 0xffffu ? 0xffffu : s->ma[0];
    const uint32_t b = s->ma[1] > 0xffffu ? 0xffffu : s->ma[1];
    *ma = (a << 16) | (boff ? b : 0u);
    return ns;
}
#endif
