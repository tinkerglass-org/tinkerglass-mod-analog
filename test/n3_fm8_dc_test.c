// SPDX-License-Identifier: GPL-3.0-or-later
#include <string.h>
#include "../hook/n3_fm8_dc.h"
#include "n3_dcf_fixture.h"

#define FRAME 7680u
_Static_assert(N % FRAME == 0, "fixture must contain whole FM8 frames");

static double replay(uint32_t ws, uint32_t boff)
{
    struct n3_fm8_dc state;
    memset(&state, 0x55, sizeof state);
    n3_fm8_dc_reset(&state);
    uint32_t count = 0, distinct = 0;
    for (uint32_t base = 0; base < N; base += FRAME) {
        uint32_t seg[N3CP_MAX_SEG][3], ma;
        const uint32_t ns = n3_fm8_dc_frame(&state, src + base * ws, FRAME, ws, boff, seg, &ma);
        CHECK(ns > 0 && ns <= N3CP_MAX_SEG, "bad segment count %u", ns);
        CHECK((ma >> 16) != 0 && ((ma & 0xffffu) != 0) == (boff != 0), "bad envelope %08x", ma);
        uint32_t off = 0;
        for (uint32_t j = 0; j < ns; j++) {
            const uint32_t len = seg[j][0], dc = seg[j][1];
            if (!len || len > FRAME - off || (len & 7u)) {
                CHECK(0, "bad segment %u at %u", len, off);
                return 100.0;
            }
            if (boff) distinct += dc != seg[j][2];
            else CHECK(!seg[j][2], "single lane produced a second centre");
            for (uint32_t k = base + off; k < base + off + len; k++) {
                if (k >= 1024u)
                    errv[count++] = hypot((int16_t)dc - dcx[k], (int16_t)(dc >> 16) - dcy[k]) / amp[k];
            }
            off += len;
        }
        CHECK(off == FRAME, "only %u samples described", off);
    }
    CHECK(!boff || distinct > 100, "antenna centres not independent");
    qsort(errv, count, sizeof *errv, cmp);
    return errv[(count - 1) * 95 / 100];
}

int main(void)
{
    const double noise[] = {0.02, 0.005, 0.35}, step[] = {0.5, 0.3, 0.1};
    const double limit[] = {
#if N3_CHORD_DCF
        0.10, 0.20, 0.35
#else
        0.30, 2.0, 0.90
#endif
    };
    for (unsigned i = 0; i < 3; i++) {
        const int kind = i == 1 ? VSYNC : PICTURE;
        make(kind, noise[i], step[i], 2);
        const double single = replay(2, 0);
        for (unsigned ws = 2; ws <= 4; ws += 2) {
            make(kind, noise[i], step[i], ws);
            for (unsigned k = 0; k < N; k++) src[k * ws + ws - 1] = src[((k + 5000) % N) * ws];
            CHECK(replay(ws, ws - 1) == single, "stride %u changed lane A", ws);
        }
        CHECK(single < limit[i], "case %u: p95 %.4f", i, single);
        printf("chord=%d case=%u p95=%.4f\n", N3_CHORD_DCF, i, single);
    }
    return fails != 0;
}
