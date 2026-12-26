// SPDX-License-Identifier: AGPL-3.0-or-later
/* Actual CP slot producer -> AP receipt -> viewer. No radio access. */
#include <assert.h>
#include <string.h>
#include "../hook/mrc_piece.h"
#include "../view/mrc_report.h"

static uint32_t iq[4 * IQP_SMALL_N];
static uint8_t got[2 * IQP_SMALL_N], expected[sizeof got];
static unsigned calls, bypass;

static int late(const uint32_t *src, const int8_t w[8], const int32_t b[2], uint32_t up, uint8_t *dst)
{
    (void)src; (void)w; (void)b; (void)up;
    if (bypass) return MRC_NOT_SUBMITTED;
    ++calls;
    memset(dst, 0xbb, sizeof got);    /* never deliver even one byte from this result */
    return MRC_DEADLINE;
}

static mrc_report_t receive(const cp_piece_t *p, uint32_t index)
{
    static uint8_t body[IQP_SMALL_BYTES - sizeof(struct iqp_frame_hdr)];
    const struct iqp_frame_hdr h = {IQP_MAGIC, 0xffff, IQP_FMT_IQ8_MRC4, 0, IQP_SMALL_N, 0, 0};
    const uint32_t commit = MRC_MARK + 43;
    mrc_stamp_slot(body, h.seq, commit, index, p->rsv[0], p->rsv[1]);
    memcpy(body + sizeof body - 4, &commit, 4);
    return mrc_read(&h, body, IQP_SMALL_BYTES, 1, 1);
}

int main(void)
{
    uint32_t counts[MRC_WAIT+1] = {0}, last = 0;
    assert(!mrc_progress(counts, &last));
    counts[MRC_CEVA] = 1;
    assert(mrc_progress(counts, &last));
    counts[MRC_CP] = 5000;
    assert(!mrc_progress(counts, &last));
    counts[MRC_FALLBACK] = 12;
    assert(mrc_progress(counts, &last));
    counts[MRC_ERROR] = 1;
    ++counts[MRC_CEVA];
    assert(!mrc_progress(counts, &last));
    const mrc_report_t active = mrc_plain(MRC_CEVA);
    assert(mrc_live(1, active, 1, 500000).engine == MRC_CEVA);
    assert(mrc_live(1, active, 1, 500001).engine == MRC_WAIT);
    for (unsigned i = 0; i < sizeof iq; ++i) ((uint8_t *)iq)[i] = (uint8_t)(i * 17u + i / 256u * 29u + 3u);
    /* Prefix sums must give exactly the same smoothed history and bytes.
     * Exercise a change of reference after the prefix, too. */
    for (unsigned stride=2; stride<=4; stride+=2) for (int ref=0; ref<4; ref++) {
        const unsigned dc = stride == 4 ? 3 : 2;
        cp_mrc4_t whole = {0}, partial = {0};
        whole.ref = partial.ref = ref;
        for (int round=0; round<8; ++round) {
            cp_w_prefix prefix = {.ref = partial.ref};
            cp_accumulate(&prefix, iq, round & 1 ? 1728 : 1536, stride);
            if (round == 3) whole.ref = partial.ref = (partial.ref+1)%4;
            cp_mrc4_weights(&whole, iq, IQP_SMALL_N, stride, dc, whole.W, whole.b);
            cp_weights_from(&partial, iq, IQP_SMALL_N, stride, dc, partial.W, partial.b, &prefix);
            assert(!memcmp(&whole, &partial, sizeof whole));
            cp_mrc4_block(&whole, iq, IQP_SMALL_N, stride, round%4, expected);
            cp_mrc4_block(&partial, iq, IQP_SMALL_N, stride, round%4, got);
            assert(!memcmp(got, expected, sizeof got));
        }
    }
    cp_piece_t p = {0};
    mrc4_session_t s;
    mrc4_start(&s);
    mrc4_select(&s, late, 0);
    cp_mrc4_t ref;
    cp_mrc4_reset(&ref);
    ref.how = CP_W_SMOOTH;
    uint32_t full, looked;
    for (unsigned i = 0; i < 3; i++) {
        const unsigned stride = i ? 2 : 4, dc = i ? 2 : 3;
        const uint32_t index = 65535u + i;
        const uint32_t pk = cp_mrc4_run(&ref, iq, IQP_SMALL_N, stride, dc, i, FG_TOP >> 4,
                                         expected, &full, &looked);
        int rc = mrc4_process(&s, iq, IQP_SMALL_N, NULL, stride, dc, i, CP_W_SMOOTH, got, &p, index);
        assert(rc == (i == 1 ? MRC_DEADLINE : MRC_OK) && calls == (i > 0));
        assert(p.peak == pk && p.full == full && p.looked == looked && !memcmp(got, expected, sizeof got));
        mrc_report_t r = receive(&p, index);
        assert(r.engine == (i ? MRC_FALLBACK : MRC_CP) && r.overruns == (i > 0));
        if (i) assert(r.fault == MRC_DEADLINE && receive(&p, index - 1).engine == MRC_ERROR);
    }
    /* An admission decision before submission retains the estimator and worker. */
    mrc4_select(&s, late, 0);
    bypass = 1;
    cp_mrc4_run(&ref, iq, IQP_SMALL_N, 2, 2, 1, FG_TOP >> 4, expected, &full, &looked);
    assert(!mrc4_process(&s, iq, IQP_SMALL_N, NULL, 2, 2, 1, 0, got, &p, 4));
    assert(!memcmp(got, expected, sizeof got) && s.combine == late && !s.fault);
    assert(receive(&p, 4).engine == MRC_CP && calls == 1);
    /* Force a wide admission bypass, then an actual deadline and a CP-only
     * piece. The weights and raw first-record fastgain scan must still agree. */
    mrc4_start(&s);
    mrc4_select(&s, late, 0);
    s.stride = 4;
    cp_mrc4_reset(&ref);
    for (unsigned i = 0; i < 3; ++i) {
        bypass = i == 0;
        uint32_t pk = cp_mrc4_run(&ref, iq, IQP_SMALL_N, 4, 3, i, FG_TOP >> 4, expected, &full, &looked);
        int rc = mrc4_process(&s, iq, IQP_SMALL_N, NULL, 4, 3, i, 0, got, &p, i);
        assert(rc == (i == 1 ? MRC_DEADLINE : MRC_OK));
        assert(!memcmp(got, expected, sizeof got) && !memcmp(&ref, &s.cp, sizeof ref));
        assert(p.peak == pk && p.full == full && p.looked == looked);
        assert(receive(&p, i).engine == (i ? MRC_FALLBACK : MRC_CP));
    }
    assert(calls == 2);
    /* Reuse the same slot. Old CEVA bytes may remain in the packet padding. */
    mrc4_start(&s);
    assert(!mrc4_process(&s, iq, IQP_SMALL_N, NULL, 2, 2, 0, 0, got, &p, 0));
    assert(!p.rsv[0] && !p.rsv[1] && receive(&p, 0).engine == MRC_CP);
    p.rsv[0] = MRC_CEVA << 16;
    assert(receive(&p, 1).engine == MRC_ERROR);
    p.rsv[0] |= MRC_DEADLINE << 24;
    assert(receive(&p, 0).engine == MRC_ERROR);
    return 0;
}
