// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/dvr_mp4.h"
#include <assert.h>

/* Single-byte reads split every prefix. The first slice ends at exact capacity. */
static const dvr_u8 data[] = {
    0,0,1, 0x67,66,1,30, 0,0,1, 0x68,1,
    0,0,1, 0x65,0x80,0,0,3,7, 0,0,0,1, 0x41,0x80, 0,0
};
static unsigned pos;
static int next(void *end, dvr_u8 *buf, dvr_u32 n) {
    assert(n);
    if (pos == sizeof data) return *(int *)end;
    *buf = data[pos++];
    return 1;
}
static int put(void *ctx, const dvr_u8 *buf, dvr_u32 n) {
    (void)ctx; (void)buf;
    return (int)n;
}
static int seek(void *ctx, dvr_u32 off, int end) {
    (void)ctx; (void)off; (void)end;
    return 0;
}
static unsigned mux(unsigned cap, int end) {
    pos = 0;
    dvr_u8 nal[6];
    dvr_idx_entry_t idx[2];
    dvr_mp4_io_t in = { .read_fn = next, .ctx = &end };
    dvr_mp4_io_t out = { .write_fn = put, .seek_fn = seek };
    unsigned n = dvr_mux_h264_to_mp4(&in, &out, 1920, 1080, 60, nal, cap, idx, 2);
    if (n) {
        assert(idx[0].size == (DVR_MP4_SYNC_BIT | 10u));
        assert(idx[1].size == 6u);
    }
    return n;
}
int main(void) {
    assert(mux(6, 0) == 2);
    assert(mux(5, 0) == 0);
    assert(mux(4, 0) == 0);
    assert(mux(6, -1) == 0);
}
