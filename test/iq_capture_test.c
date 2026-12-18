// SPDX-License-Identifier: AGPL-3.0-or-later
#define CAPTURE_DRAIN_TIMEOUT_MS 150
#include "../view/iq_capture.c"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void fill_pattern(uint8_t *buf, size_t n, uint8_t seed)
{
    for (size_t i = 0; i < n; i++) buf[i] = (uint8_t)(seed + i * 17u);
}

int main(void)
{
    /* ---- payload size helper across all 4 formats ---- */
    CHECK(iqp_payload_bytes(IQP_FMT_PHASE8, 100) == 100u);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ44, 100) == 100u);
    CHECK(iqp_payload_bytes(IQP_FMT_PH8X2, 100) == 204u);
    CHECK(iqp_payload_bytes(IQP_FMT_PH8X2, 0) == 0u);
    CHECK(iqp_payload_bytes(IQP_FMT_IQ8X4, 100) == 800u);
    CHECK(iqp_payload_bytes((uint8_t)(IQP_FMT_IQ8X4 | (2u << 4) | IQP_FMT_PAUSE), 50) == 400u);

    /* ---- roundtrip capture -> file -> capture_read_frame for all 4 formats ---- */
    char path[] = "/tmp/tg-capture-XXXXXX";
    const int fd = mkstemp(path);
    CHECK(fd >= 0);
    close(fd);

    capture_t *cap = capture_open(path, 512u * 1024u);
    CHECK(cap != NULL);

    const uint8_t fmts[4] = {
        (uint8_t)(IQP_FMT_PHASE8 | (1u << 4)),
        (uint8_t)(IQP_FMT_IQ44 | (2u << 4)),
        (uint8_t)(IQP_FMT_PH8X2 | (3u << 4)),
        (uint8_t)(IQP_FMT_IQ8X4 | (0u << 4)),
    };
    const uint16_t ns[4] = { 512, 256, 300, 400 };
    uint8_t payloads[4][400 * 8];

    for (int i = 0; i < 4; i++) {
        const uint32_t plen = iqp_payload_bytes(fmts[i], ns[i]);
        fill_pattern(payloads[i], plen, (uint8_t)(i * 31 + 5));
        struct iqp_frame_hdr h = {
            .magic = IQP_MAGIC,
            .seq = (uint16_t)(10 + i),
            .fmt = fmts[i],
            .shift = (uint8_t)(IQP_GAIN_ZERO + 12 + i),
            .n = ns[i],
            .peak = (uint16_t)(900 + i * 50),
            .lost = (uint32_t)(i * 7),
        };
        CHECK(capture_push(cap, &h, payloads[i]) == 0);
    }

    CHECK(capture_close(cap, NULL) == 0);

    FILE *fp = fopen(path, "rb");
    CHECK(fp != NULL);
    radio_frame_t r;
    for (int i = 0; i < 4; i++) {
        memset(&r, 0, sizeof r);
        CHECK(capture_read_frame(fp, &r, 0) == 0);
        CHECK(r.u.h.magic == IQP_MAGIC);
        CHECK(r.u.h.seq == (uint16_t)(10 + i));
        CHECK(r.u.h.fmt == fmts[i]);
        CHECK(r.u.h.n == ns[i]);
        CHECK(r.u.h.lost == (uint32_t)(i * 7));
        CHECK(r.led == 1 && r.gain == 12 + i);
        const uint32_t plen = iqp_payload_bytes(fmts[i], ns[i]);
        CHECK(memcmp(r.u.bytes + sizeof r.u.h, payloads[i], plen) == 0);
    }
    /* EOF without loop returns -1; with loop rewinds to frame 0 */
    CHECK(capture_read_frame(fp, &r, 0) == -1);
    CHECK(capture_read_frame(fp, &r, 1) == 0);
    CHECK(r.u.h.seq == 10);
    fclose(fp);
    unlink(path);

    /* ---- drop accounting: pending_lost is folded into the next written frame ---- */
    char path2[] = "/tmp/tg-capture-drop-XXXXXX";
    const int fd2 = mkstemp(path2);
    CHECK(fd2 >= 0);
    close(fd2);
    cap = capture_open(path2, CAPTURE_RING_MIN);
    CHECK(cap != NULL);

    /* Freeze the writer by holding the mutex is not possible externally, so verify stats & huge burst */
    uint8_t big[3966 * 8];
    fill_pattern(big, sizeof big, 3);
    struct iqp_frame_hdr bh = {
        .magic = IQP_MAGIC,
        .seq = 1,
        .fmt = IQP_FMT_IQ8X4,
        .shift = IQP_GAIN_ZERO,
        .n = 3966,
        .peak = 1000,
        .lost = 0,
    };
    for (int i = 0; i < 64; i++) {
        bh.seq = (uint16_t)i;
        capture_push(cap, &bh, big);
    }
    capture_stats_t cs;
    capture_stats(cap, &cs);
    CHECK(cs.frames + cs.dropped_frames == 64u);
    CHECK(capture_close(cap, NULL) == 0);
    unlink(path2);

    /* ---- stalled pipe: capture_close() aborts after bounded drain timeout instead of hanging ---- */
    int pfd[2];
    CHECK(pipe(pfd) == 0);
    const int saved_stdout = dup(STDOUT_FILENO);
    CHECK(saved_stdout >= 0 && dup2(pfd[1], STDOUT_FILENO) >= 0);
    close(pfd[1]);
    cap = capture_open("-", CAPTURE_RING_MIN);
    CHECK(cap != NULL);
    /* Push more than a typical pipe buffer (64 KB) so write_all blocks on EAGAIN */
    for (int i = 0; i < 8; i++) {
        bh.seq = (uint16_t)i;
        capture_push(cap, &bh, big);
    }
    capture_stats_t stalled_cs = { 0 };
    CHECK(capture_close(cap, &stalled_cs) == -1);
    CHECK(stalled_cs.write_errors > 0);
    CHECK(dup2(saved_stdout, STDOUT_FILENO) >= 0);
    close(saved_stdout);
    close(pfd[0]);

    if (fails) return 1;
    puts("capture: ok");
    return 0;
}
