// SPDX-License-Identifier: AGPL-3.0-or-later
/* One N3 CP stream. The backend, if any, is local to the processor, never
 * received from a command, a shared slot, a setting or a previous stream. */
#ifndef ANALOG_MRC_PIECE_H
#define ANALOG_MRC_PIECE_H
#include "cp_mrc4.h"
#include "cp_offload.h"
#include "../view/fastgain.h"
#include "../view/mrc_engine.h"

/* Mirror cp_mrc4_run's sparse gain scan while the DSP combines the samples. */
static uint32_t mrc4_scan(const uint32_t *src, uint32_t n, uint32_t stride,
                              uint32_t *full, uint32_t *looked)
{
    uint32_t pk = 0;
    *full = *looked = 0;
    for (uint32_t k = 0; k < n; k += 32) {
        const int8_t *v = (const int8_t *)(src + k * stride);
        for (int j = 0; j < 8; j++) {
            uint32_t a = (uint32_t)(v[j] < 0 ? -v[j] : v[j]);
            if (a > pk) pk = a;
            *full += a >= (FG_TOP >> 4);
        }
        *looked += 8;
    }
    return pk << 4;
}

static inline void mrc4_update(cp_mrc4_t *m, const uint32_t *src, uint32_t n, uint32_t stride, uint32_t dc, cp_w_prefix *pre)
{
    if (m->how == CP_W_FRESH) m->have = 0;
    if (m->how != CP_W_KEEP || !m->have)
        cp_weights_from(m, src, n, stride, dc, m->W, m->b, pre);
}

/* One contiguous IQP_SMALL_N block using the selected raw stride. A null callback selects CP.
 * A backend must bound its wait, keep its own output storage and copy to
 * dst only on success. It must never DMA into the CP fallback buffer. */
/* A deliberate CP decision before publication is distinct from a fault.
 * Only the local N3 producer can return it. */
#define MRC_NOT_SUBMITTED 0x100
typedef int (*mrc4_backend)(const uint32_t *iq, const int8_t w[8], const int32_t bias[2],
                            uint32_t up, uint8_t *dst);

/* Owned by one stream. Only an explicit choice at a piece boundary can
 * arm a fresh worker. No settings or previous session are consulted. */
typedef struct {
    cp_mrc4_t cp;
    mrc4_backend combine;
    cp_w_prefix *pre;
    unsigned completed, fault, stride;
    uint32_t overruns;
    uint32_t peak, full, looked; /* optional peak scan during the synchronous callback */
} mrc4_session_t;

static inline void mrc4_select(mrc4_session_t *s, mrc4_backend combine, int startup_failed)
{
    s->stride = 2; /* legacy callbacks consume one IQ8x4 record per output */
    s->combine = startup_failed ? 0 : combine;
    s->fault = startup_failed ? MRC_START_FAILED : MRC_OK;
}

static inline void mrc4_start(mrc4_session_t *s)
{
    cp_mrc4_reset(&s->cp);
    mrc4_select(s, 0, 0);
    s->pre = 0;
    s->completed = MRC_WAIT;
    s->overruns = 0;
}

/* The caller owns the input until return. Keep both spans of a ring wrap
 * on CP without disabling the worker. A failure latches CP even when the
 * host never sees the failing piece. */
static inline int mrc4_process(mrc4_session_t *s, const uint32_t *first, uint32_t n, const uint32_t *second,
                               uint32_t stride, uint32_t dc, uint32_t up, uint32_t how, uint8_t *dst,
                               cp_piece_t *p, uint32_t index)
{
    if (!s || !first || !dst || !p || !n || n > IQP_SMALL_N ||
        (n < IQP_SMALL_N && !second) || up > 3 || how > CP_W_FRESH ||
        (stride != 2u && stride != 4u))
        return -1;
    cp_mrc4_t *m = &s->cp;
    m->how = n < 512u ? CP_W_KEEP : how;
    uint32_t peak, full, looked;
    int rc = 0;
    const int eligible = stride == s->stride && dc == (stride == 4u ? 3u : 2u);
    int submit = eligible && n == IQP_SMALL_N && s->combine;
    if (submit) {
        mrc4_update(m, first, n, stride, dc, s->pre);
        s->pre = 0;
        s->looked = 0;
        rc = s->combine(first, m->W, m->b, up, dst);
        if (s->looked) {
            peak = s->peak;
            full = s->full;
            looked = s->looked;
        } else {
            peak = mrc4_scan(first, n, stride, &full, &looked);
        }
        /* Estimating twice on a failed job would change all later weights. */
        if (rc == MRC_NOT_SUBMITTED) {
            rc = 0;
            submit = 0;
            cp_mrc4_block(m, first, n, stride, up, dst);
        } else if (rc) {
            s->combine = 0;
            if (rc == MRC_DEADLINE || rc == MRC_NO_SLOT) s->overruns++;
            else rc = MRC_JOB_FAILED;
            s->fault = (unsigned)rc;
            cp_mrc4_block(m, first, n, stride, up, dst);
        }
    } else {
        peak = cp_mrc4_run(m, first, n, stride, dc, up, FG_TOP >> 4, dst, &full, &looked);
        if (n < IQP_SMALL_N) {
            const uint32_t tail = IQP_SMALL_N - n;
            m->how = tail < 512u ? CP_W_KEEP : how;
            uint32_t full2, looked2;
            uint32_t pk2 = cp_mrc4_run(m, second, tail, stride, dc, up, FG_TOP >> 4,
                                      dst + 2u * n, &full2, &looked2);
            if (pk2 > peak) peak = pk2;
            full += full2;
            looked += looked2;
        }
    }
    p->peak = peak;
    p->full = full;
    p->looked = looked;
    p->how = how;
    p->up = up;
    for (int a = 0; a < 4; a++) p->ant_p[a] = (uint32_t)m->p[a];
    s->completed = eligible && s->fault ? MRC_FALLBACK : submit ? MRC_CEVA : MRC_CP;
    /* The AP will check the producer index before stamping the USB packet.
     * Clear BOTH words on CP, even on reuse of a previous CEVA slot. */
    p->rsv[0] = s->completed == MRC_CP ? 0 : (uint16_t)index | (s->completed << 16) | (s->fault << 24);
    p->rsv[1] = s->completed == MRC_CP ? 0 : s->overruns;
    return rc;
}
#endif
