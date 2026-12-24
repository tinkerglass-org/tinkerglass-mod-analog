// SPDX-License-Identifier: AGPL-3.0-or-later
#include "replay.h"
#include "../../../view/iq_pack.h"
#include "../../../view/iqlp.h"
#include "../../../view/mrc4.h"
#include "../../../view/pair.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static char path[] = "/tmp/analog-replay-XXXXXX";
static uint8_t out[65536], lut[IQP_LUT_SIZE];
static uint32_t gap;
static FILE *fp;

static void begin(void) {
    fp = fopen(path, "wb");
    assert(fp);
}

static void put16(unsigned n) {
    fputc(n & 255, fp);
    fputc((n >> 8) & 255, fp);
}

/* Build explicit little-endian packets without using the reader's code or
 * any native struct layout. Test malformed sizes by writing fewer bytes. */
static void packet(unsigned seq, unsigned fmt, unsigned n, uint32_t lost, const uint8_t *body,
                   size_t bytes) {
    fputs("IQP1", fp);
    put16(seq);
    fputc((int)fmt, fp);
    fputc(3, fp);
    put16(n);
    put16(489);
    put16(lost);
    put16(lost >> 16);
    if (bytes)
        assert(fwrite(body, 1, bytes, fp) == bytes);
}

static void bad(const char *why) {
    assert(!fclose(fp));
    assert(replay_open(path) < 0 && strstr(replay_error(), why));
    assert(replay_next(out, &gap) < 0 && strstr(replay_error(), why));
}

static void timing(void) {
    uint8_t a[] = {9, 11, 13, 15};
    begin();
    packet(65534, IQP_FMT_PHASE8, 4, 0, a, 4);
    packet(65535, IQP_FMT_PHASE8 | IQP_FMT_PAUSE, 0, 15360, NULL, 0);
    packet(0, IQP_FMT_PHASE8, 4, 9, a, 4);
    packet(1, IQP_FMT_PHASE8 | 0x10, 4, 0, a, 4);
    /* A split packet on the same antenna must retain the +8 rotation. */
    uint8_t tail[] = {17, 19};
    packet(2, IQP_FMT_PHASE8 | 0x10, 1, 0, tail, 1);
    packet(3, IQP_FMT_PHASE8 | 0x10, 1, 0, tail + 1, 1);
    packet(4, IQP_FMT_PHASE8, 4, 0, a, 4);
    assert(!fclose(fp));
    assert(!replay_open(path));
    assert(replay_next(out, &gap) == 4 && !gap && !memcmp(out, a, 4));
    assert(replay_next(out, &gap) == 4 && gap == 15369 && !memcmp(out, a, 4));
    assert(replay_next(out, &gap) == 4 && !gap && out[0] == 17 && out[3] == 23);
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 25);
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 27);
    assert(replay_next(out, &gap) == 4 && !gap && out[0] == 29 && out[3] == 35);
    assert(!replay_next(out, &gap) && !gap);
    replay_close();
    assert(!replay_open_derived(path));
    assert(replay_next(out, &gap) == 4 && !gap && !memcmp(out, a, 4));
    assert(replay_next(out, &gap) == 4 && gap == 15369 && !memcmp(out, a, 4));
    assert(replay_next(out, &gap) == 4 && !gap && !memcmp(out, a, 4));
    assert(replay_next(out, &gap) == 1 && out[0] == 17);
    assert(replay_next(out, &gap) == 1 && out[0] == 19);
    replay_close();
}

static void singletons(void) {
    /* One antenna per PH8X2 packet. Exercise the multibyte join path too. */
    uint8_t p[] = {0, 0, 0, 0, 11, 0};
    begin();
    packet(0, IQP_FMT_PH8X2 | 0x10, 1, 0, p, sizeof p);
    p[4] = 14;
    packet(1, IQP_FMT_PH8X2 | 0x10, 1, 0, p, sizeof p);
    p[4] = 7;
    packet(2, IQP_FMT_PH8X2, 1, 0, p, sizeof p);
    p[4] = 21;
    packet(3, IQP_FMT_PH8X2 | 0x10, 1, 5, p, sizeof p);
    packet(4, IQP_FMT_PH8X2, 1, 0, p, sizeof p);
    assert(!fclose(fp) && !replay_open(path));
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 11);
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 14);
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 17);
    /* After loss, keep the rotation but do not extrapolate across the gap. */
    assert(replay_next(out, &gap) == 1 && gap == 5 && out[0] == 31);
    assert(replay_next(out, &gap) == 1 && !gap && out[0] == 31);
    replay_close();
}

static void formats(void) {
    enum { N = 256 };
    uint8_t data[N * 8], expected[N], iq44[N];
    for (unsigned k = 0; k < sizeof data; ++k)
        data[k] = (uint8_t)(k * 29 + 7);
    iqp_build_phase_lut(lut);
    iqp_build_iq44_lut(iq44);
    begin();
    packet(1, IQP_FMT_IQ44, N, 0, data, N);
    assert(!fclose(fp) && !replay_open(path));
    assert(replay_next(out, &gap) == N && !gap);
    for (int k = 0; k < N; ++k)
        assert(out[k] == iq44[data[k]]);
    replay_close();
    assert(replay_open_derived(path) < 0 && strstr(replay_error(), "requires PHASE8"));

    data[0] = 2;
    data[1] = 3;
    data[2] = IQP_PH8X2_PAIR;
    data[3] = 0;
    begin();
    packet(0, IQP_FMT_PH8X2, N, 0, data, IQP_PH8X2_PRELUDE + 2 * N);
    assert(!fclose(fp) && !replay_open(path));
    pair_t pair = {0};
    pair_phase(&pair, data, N, 0, lut, expected);
    assert(replay_next(out, &gap) == N && !memcmp(out, expected, N));
    replay_close();

    begin();
    packet(1, IQP_FMT_IQ8X4, N, 0, data, sizeof data);
    assert(!fclose(fp));
    for (int width = 10; width <= 20; width += 10) {
        mrc4_t m = {.dc = width == 10 ? 2 : 3};
        iqlp_t lp = {0};
        mrc4_iq(&m, (const int8_t *)data, N, iqlp_i(&lp), iqlp_q(&lp));
        iqlp_phase(&lp, N, lut, expected);
        assert(!replay_open_mode(path, width, 0));
        assert(replay_next(out, &gap) == N && !memcmp(out, expected, N));
        replay_close();
    }
}

static void cp(void) {
    enum { N = IQP_SMALL_N, COMPACT = IQP_IQ8_MRC4_PRELUDE + 2 * N };
    uint8_t p[IQP_SMALL_BYTES - 16] = {0}, expected[N];
    p[3] = 2;
    for (int i = 16; i < COMPACT; ++i)
        p[i] = (uint8_t)(13 * i + (i % 17));
    p[sizeof p - 1] = 0x5a;
    iqlp_t lp = {0};
    iqlp_load8(&lp, (const int8_t *)p + 16, N, 2);
    iqlp_phase(&lp, N, lut, expected);
    for (int padded = 0; padded <= 1; ++padded) {
        begin();
        packet(8, IQP_FMT_IQ8_MRC4, N, 0, p, padded ? sizeof p : COMPACT);
        packet(9, IQP_FMT_IQ8_MRC4 | IQP_FMT_PAUSE, N, 9000, p, padded ? sizeof p : COMPACT);
        assert(!fclose(fp));
        assert(!replay_open_mode(path, 20, padded));
        assert(replay_next(out, &gap) == N && !gap && !memcmp(out, expected, N));
        assert(replay_next(out, &gap) == N && gap == 9000 && !memcmp(out, expected, N));
        assert(!replay_next(out, &gap));
        replay_close();
        assert(replay_open_mode(path, 20, !padded) < 0);
    }
    p[sizeof p - 1] = 0;
    begin();
    packet(0, IQP_FMT_IQ8_MRC4, N, 0, p, sizeof p);
    assert(!fclose(fp) && replay_open_mode(path, 20, 1) < 0);
    assert(strstr(replay_error(), "incomplete"));
}

static void reset(void) {
    /* Enough packets for the DC tracker to move beyond its learning period. */
    enum { N = 8192, FRAMES = 41 };
    static uint8_t data[N], first[FRAMES][N];
    begin();
    for (unsigned f = 0; f < FRAMES; ++f) {
        for (unsigned i = 0; i < N; ++i) {
            const int a = (int)(i * (23 + f) & 255u);
            data[i] = (uint8_t)(a + (int)lrint(4 * cos(a * M_PI / 128)));
        }
        packet(f, IQP_FMT_PHASE8, N, 0, data, N);
    }
    assert(!fclose(fp));
    int changed = 0;
    for (int run = 0; run < 2; ++run) {
        assert(!replay_open(path));
        for (int f = 0; f < FRAMES; ++f) {
            assert(replay_next(out, &gap) == N && gap == 0);
            if (run)
                assert(!memcmp(out, first[f], N));
            else
                memcpy(first[f], out, N);
            if (f == FRAMES - 1)
                changed = memcmp(out, data, N);
        }
        assert(!replay_next(out, &gap));
    }
    assert(changed);
    replay_close();
    assert(!replay_open_derived(path));
    for (int i = 0; i < FRAMES; ++i)
        assert(replay_next(out, &gap) == N && gap == 0);
    assert(!memcmp(out, data, N));
    replay_close();
}

static void long_frames(void) {
    static uint8_t phase[IQP_FRAME_MAX];
    memset(phase, 123, sizeof phase);
    begin();
    packet(24, IQP_FMT_PHASE8, 32752, 9, phase, 32752);
    packet(25, IQP_FMT_PHASE8, IQP_FRAME_MAX, 0, phase, sizeof phase);
    assert(!fclose(fp) && !replay_open(path));
    assert(replay_next(out, &gap) == 32752 && gap == 9 && !memcmp(out, phase, 32752));
    assert(replay_next(out, &gap) == IQP_FRAME_MAX && !gap && !memcmp(out, phase, sizeof phase));
    assert(!replay_next(out, &gap));
    replay_close();
}

static void malformed(void) {
    uint8_t a[128] = {0};
    begin();
    bad("empty");
    begin();
    fputs("IQP", fp);
    bad("truncated header");
    begin();
    fwrite(a, 1, 16, fp);
    bad("expected IQP1");
    begin();
    packet(0, 7, 4, 0, a, 4);
    bad("unsupported");
    begin();
    packet(0, 5, 8193, 0, a, 4);
    bad("block limit");
    begin();
    packet(0, 1, 65521, 0, a, 4);
    bad("IQP1 limit");
    begin();
    packet(0, 0x41, 4, 0, a, 4);
    bad("reserved");
    begin();
    packet(0, 0x81, 4, 0, a, 4);
    bad("pause");
    begin();
    packet(0, 1, 4, 0, a, 4);
    packet(0, 1, 4, 2, a, 4);
    bad("sequence");
    begin();
    packet(0, 1, 4, 0, a, 4);
    packet(2, 1, 4, 2, a, 4);
    bad("sequence");
    begin();
    packet(0, 1, 4, 0, a, 4);
    packet(1, 2, 4, 0, a, 4);
    bad("changed");
    begin();
    packet(0, 1, 4, 0, a, 4);
    packet(1, 1, 0, 1, NULL, 0);
    bad("at EOF");
    begin();
    packet(0, 1, 0, UINT32_MAX, NULL, 0);
    packet(1, 1, 4, 1, a, 4);
    bad("overflow");
    begin();
    packet(1, 1, 4, 0, a, 4);
    packet(2, 1, 4, 0, a, 3);
    bad("truncated payload");
    begin();
    packet(0, 5, 16, 0, a, 47);
    bad("truncated payload");
    begin();
    packet(0, 4, 16, 0, a, 127);
    bad("truncated payload");
    begin();
    packet(0, 3, 16, 0, a, 35);
    bad("truncated payload");
    a[3] = 4;
    begin();
    packet(0, 5, 16, 0, a, 48);
    bad("scale");
    begin();
    packet(0, 3, 16, 0, a, 36);
    bad("prelude");
    assert(replay_open_mode(path, 5, 0) < 0);
    assert(replay_open_mode(path, 10, 2) < 0);
    assert(replay_open(".") < 0);
}

int main(void) {
    int fd = mkstemp(path);
    assert(fd >= 0 && !close(fd));
    timing();
    singletons();
    formats();
    cp();
    reset();
    long_frames();
    malformed();
    assert(!unlink(path));
    puts("IQP1 replay passed: all formats, filter history, timing, reset, corrupted files");
}
