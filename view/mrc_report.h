// SPDX-License-Identifier: AGPL-3.0-or-later
/* Receipt for one completed IQP1 piece. The existing hook masks all four
 * powers to 24 bits, then uses upper bytes 0..2 for gain and headband.
 * Byte 3 stays zero on CP. Never interpret uninitialized padding there. */
#ifndef ANALOG_MRC_REPORT_H
#define ANALOG_MRC_REPORT_H

#include <stdint.h>
#if defined(__STDC_HOSTED__) && !__STDC_HOSTED__
#define MRC_COPY __builtin_memcpy
#else
#include <string.h>
#define MRC_COPY memcpy
#endif
#include "iq_pack.h"
#include "mrc_engine.h"

typedef struct {
    unsigned engine, fault;
    uint32_t overruns;
    int busy;                       /* DSP permille over a measured interval, -1 if unavailable */
} mrc_report_t;

#define MRC_TAG 0xc1u
#define MRC_TAIL (IQP_IQ8_MRC4_PRELUDE + IQP_SMALL_N * 2u)
#define MRC_MARK 0x5a010000u
#define MRC_MAGIC 0x3143524du       /* MRC1 */
_Static_assert(sizeof(struct iqp_frame_hdr) + MRC_TAIL + 8u * 4u == IQP_SMALL_BYTES,
               "receipt and commit must fit exactly in the IQP1 padding");

static inline mrc_report_t mrc_plain(unsigned engine) {
    mrc_report_t r = {engine, engine == MRC_ERROR ? MRC_BAD_REPORT : MRC_OK, 0, -1};
    return r;
}

/* Called by the sender before publishing the last word. Include
 * both sequence numbers. The real hook counts frames and commits separately. */
static inline void mrc_stamp(uint8_t *body, uint16_t seq, uint32_t mark, mrc_report_t r) {
    if (r.engine == MRC_CP) { body[15] = 0; return; }
    uint32_t t[7] = {MRC_MAGIC, (uint32_t)seq | r.engine << 16 | r.fault << 24,
                     r.overruns, (uint32_t)r.busy, mark, 0, 0};
    t[5] = ~t[1];
    t[6] = ~(t[2] ^ t[3] ^ t[4]);
    MRC_COPY(body + MRC_TAIL, t, sizeof t);
    body[15] = MRC_TAG;
}

/* The ring index, USB sequence and USB commit are three separate counters.
 * A mismatched slot can never become a positive CEVA report. */
static inline void mrc_stamp_slot(uint8_t *body, uint16_t seq, uint32_t mark, uint32_t index,
                                  uint32_t slot, uint32_t overruns) {
    if (!slot && !overruns) { body[15] = 0; return; }
    mrc_report_t r = {(slot >> 16) & 255u, slot >> 24, overruns, -1};
    if ((uint16_t)slot != (uint16_t)index ||
        !((r.engine == MRC_CEVA && r.fault == MRC_OK) ||
          (r.engine == MRC_FALLBACK && r.fault >= MRC_DEADLINE && r.fault <= MRC_START_FAILED)))
        r = mrc_plain(MRC_ERROR);
    mrc_stamp(body, seq, mark, r);
}

static inline int mrc_supported_mode(unsigned cp_layout, uint32_t flags) {
    const uint32_t stride = flags & IQP_F_STRIDE(15);
    const uint32_t bw = flags & IQP_F_BW(15);
    return cp_layout == 2 && ((bw == IQP_F_BW(4) && (!stride || stride == IQP_F_STRIDE(2))) ||
                              (bw == IQP_F_BW(5) && stride == IQP_F_STRIDE(4)));
}

/* Only the live transport knows the extent of body, including on the direct
 * USB path where the header and body can live in different allocations. */
static inline mrc_report_t mrc_read(const struct iqp_frame_hdr *h, const uint8_t *body,
                                    unsigned bytes, int small, int n3_supported) {
    const unsigned fmt = h->fmt & IQP_FMT_MASK;
    const mrc_report_t bad = mrc_plain(MRC_ERROR);
    if (h->magic != IQP_MAGIC || !h->n || !body) return bad;
    if (!small) {
        if (fmt == IQP_FMT_IQ8X4)
            return bytes >= sizeof *h + h->n * 8u ? mrc_plain(MRC_HOST) : bad;
        return fmt == IQP_FMT_IQ8_MRC4 ? bad : mrc_plain(MRC_NONE);
    }
    if (fmt != IQP_FMT_IQ8_MRC4 || h->n != IQP_SMALL_N || bytes != IQP_SMALL_BYTES) return bad;
    uint32_t t[8];
    MRC_COPY(t + 7, body + MRC_TAIL + 28, 4);
    if ((t[7] & 0xffff0000u) != MRC_MARK) return bad;
    if (!body[15]) return mrc_plain(MRC_CP);
    if (body[15] != MRC_TAG || !n3_supported) return bad;
    MRC_COPY(t, body + MRC_TAIL, 28);
    if (t[0] != MRC_MAGIC || (uint16_t)t[1] != h->seq || t[4] != t[7] ||
        t[5] != ~t[1] || t[6] != ~(t[2] ^ t[3] ^ t[4]) ||
        (t[3] != UINT32_MAX && t[3] > 1000u)) return bad;
    mrc_report_t r = {(t[1] >> 16) & 255u, t[1] >> 24, t[2], t[3] == UINT32_MAX ? -1 : (int)t[3]};
    if (r.engine == MRC_CEVA && r.fault == MRC_OK) return r;
    if (r.engine == MRC_FALLBACK && r.fault >= MRC_DEADLINE && r.fault <= MRC_START_FAILED) return r;
    return bad;
}

#undef MRC_COPY

/* One old CEVA receipt cannot vouch for a later interval of CP-only
 * packets. Compare for equality so that a counter wrap is harmless. */
static inline int mrc_progress(const uint32_t counts[MRC_WAIT+1], uint32_t *last) {
    const uint32_t accepted = counts[MRC_CEVA] + counts[MRC_FALLBACK];
    if (counts[MRC_ERROR] || counts[MRC_HOST] || accepted == *last) return 0;
    *last = accepted;
    return 1;
}

/* HUD samples every 200 ms. Withdraw the last engine on a stalled stream,
 * even if the viewer still has a good field to display. */
static inline mrc_report_t mrc_live(int four, mrc_report_t r, uint64_t arrived, uint64_t now) {
    if (!four) return mrc_plain(MRC_NONE);
    if (!arrived || now < arrived || now - arrived >= 500000u) return mrc_plain(MRC_WAIT);
    return r;
}
#endif
