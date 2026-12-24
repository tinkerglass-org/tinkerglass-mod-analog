// SPDX-License-Identifier: AGPL-3.0-or-later
#include "stream.h"
#include "display.h"
#include "../../channel.h"
#include "../../../view/iq_pack.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static fm_cvbs_demod_t previous;
static uint8_t image[FIELD_H][FIELD_W][4], phase[307200];
enum { AREA = PIC_W * PIC_H };

static void make_chart(int f) {
    for (int y = 0; y < FIELD_H; ++y) {
        for (int x = 0; x < FIELD_W; ++x) {
            image[y][x][0] = ((x + 8 * f) / 40) % 2 ? 200 : 64;
            image[y][x][1] = y % 64 < 32 ? 174 : 90;
            image[y][x][2] = 120 + x / 10;
        }
    }
}

static void compare(int pal, int mode) {
    const int h = pal ? 288 : 240;
    const int length = pal ? 307200 : 256256;
    channel_init(pal, 1337);
    display_init();
    stream_reset(mode, 0.85f, 1500);
    assert(stream_push(3, phase, 4, 0) == -1);
    assert(stream_push(0, phase, -1, 0) == -1);
    assert(stream_push(0, NULL, 8, 1) == -1 && stream_samples(0) == 0);
    fm_cvbs_init(&previous, 15360000, 1);
    previous.despike = CVBS_CLICK_IMPULSES;
    previous.steady_black = 1;
#ifdef CVBS_BURST_REF
    previous.late_core = 1;
#endif
    uint64_t count = 0, last = 0;
    for (int f = 0; f < 14; f++) {
        make_chart(f);
        int n = channel_field(&image[0][0][0], phase, 60, 0, 0, 0, 1);
        assert(n == length);
        for (int j = 0; j < n; j += IQP_SMALL_N) {
            int k = n - j < (int)IQP_SMALL_N ? n - j : (int)IQP_SMALL_N;
            int ends = fm_cvbs_process_phase8(&previous, phase + j, k);
            if (ends) {
                display_field(0, &previous);
                count += ends;
                last = (uint64_t)f * length + j + k;
            }
            const uint8_t *old = stream_y(0);
            assert(stream_push(0, phase + j, k, 0) == ends);
            if (!ends)
                assert(stream_y(0) == old);
            if (ends || (f > 2 && j == 64 * IQP_SMALL_N)) {
                /* Check the completed field and check that the next field
                 * growing in the other buffer cannot change these pixels. */
                assert(!memcmp(display_y(0), stream_y(0), AREA));
                assert(!memcmp(display_uv(0), stream_uv(0), AREA / 2));
                assert(display_height(0) == stream_height(0));
            }
        }
        for (int i = 1; i < 3; i++) {
            stream_push(i, phase, n, 0);
            assert(stream_samples(i) == (uint64_t)(f + 1) * length);
            assert(stream_fields(i) == count && stream_last(i) == last);
            assert(!memcmp(stream_y(0), stream_y(i), AREA));
            assert(!memcmp(stream_uv(0), stream_uv(i), AREA / 2));
        }
        if (f == 7)
            stream_clear_stats();
    }
    assert(stream_height(1) == h && stream_decoder(0)->v_locked);
    stream_stats_t a, b;
    stream_stats(0, &a);
    stream_stats(1, &b);
    assert(a.fields == 6 && b.fields == 6);
    assert(a.rows >= 5 * PIC_H && a.batches > a.fields && a.pieces > a.fields);
    assert(!a.buffer_max_us && a.state_bytes > 2 * AREA);
    assert(b.decode_p99_us <= b.decode_max_us && b.filter_p99_us <= b.filter_max_us);
    assert(b.late_rows <= b.rows && b.late_batches <= b.batches);
    if (mode == STREAM_FIELD) {
        assert(b.buffer_mean_us > 5000 && b.buffer_max_us > 12000);
        assert(b.late_rows > b.rows / 2);
    } else
        assert(!b.buffer_max_us);
    printf("%s mode %d: streaming equals batch, held mean %.0f us, p99 decode %.1f us, filter %.1f us\n",
           pal ? "PAL" : "NTSC", mode, b.buffer_mean_us, b.decode_p99_us, b.filter_p99_us);

    const uint32_t lost = (uint32_t)(2 * length);
    int skipped = fm_cvbs_skip(&previous, lost);
    assert(skipped >= 2);
    assert(stream_push(0, NULL, 0, lost) == skipped);
    stream_stats(0, &a);
    assert(a.lost_samples == lost && a.skipped_fields == (unsigned)skipped);
    assert(stream_fields(0) == count + skipped && stream_last(0) == stream_samples(0));
    assert(stream_fields(2) == count && stream_last(2) == last);
    assert(stream_decoder(0)->cur_line == previous.cur_line);
    assert(stream_push(0, phase, 113, 27) >= 0);
    assert(stream_samples(0) == (uint64_t)14 * length + lost + 140);
}

int main(void) {
    for (int pal = 0; pal <= 1; pal++) {
        compare(pal, STREAM_BASE);
        compare(pal, STREAM_TRIAL);
        compare(pal, STREAM_FIELD);
    }
    puts("Stream checks passed");
    return 0;
}
