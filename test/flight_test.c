// SPDX-License-Identifier: AGPL-3.0-or-later
/* Feed the real reader and viewer counters without USB, a screen or a writing thread. */
#define g_out radio_out
#define g_fields radio_field_info
#include "../view/radio.c"
#undef g_fields
#undef g_out
static int viewer_main(int, char **) __attribute__((unused));
#define main viewer_main
#include "../view/view.c"
#undef main
#include <assert.h>

static void frame(void) {
    static uint8_t data[RADIO_FRAME];
    const struct iqp_frame_hdr h = { .magic = IQP_MAGIC, .fmt = IQP_FMT_PHASE8, .n = RADIO_FRAME - sizeof h };
    memcpy(data, &h, sizeof h);
    R.buf = data; R.head = R.have = 1; R.off = 0; R.len = sizeof data;
    assert(take_frame(sizeof data) == 0);
}

static void frame_sizes(void) {
    static radio_frame_t r;
    FILE *fp = tmpfile();
    assert(fp);
    const unsigned fmt[] = { IQP_FMT_PHASE8, IQP_FMT_IQ44, IQP_FMT_PH8X2 | IQP_FMT_PAUSE | 0x10, IQP_FMT_IQ8_MRC4, IQP_FMT_IQ8X4 };
    const unsigned sizes[] = { 7, 7, 4 + 2 * 7, 16 + 2 * 7, 8 * 7 };
    uint8_t data[56];
    for (unsigned i = 0; i < sizeof data; i++) data[i] = (uint8_t)(i + 1);
    struct iqp_frame_hdr h = { .magic = IQP_MAGIC, .n = 7 };
    for (unsigned i = 0; i < sizeof fmt / sizeof fmt[0]; i++) {
        h.fmt = (uint8_t)fmt[i];
        assert(fwrite(&h, sizeof h, 1, fp) == 1);
        assert(fwrite(data, 1, sizes[i], fp) == sizes[i]);
    }
    rewind(fp);
    for (unsigned i = 0; i < sizeof fmt / sizeof fmt[0]; i++) {
        assert(!replay(fp, &r) && r.u.h.fmt == fmt[i]);
        assert(!memcmp(r.u.bytes + sizeof h, data, sizes[i]));
    }
    assert(!replay(fp, &r) && r.u.h.fmt == fmt[0]);
    fclose(fp);

    /* A partial four-antenna frame cannot be decoded even if it holds n bytes. */
    fp = tmpfile();
    assert(fp && fwrite(&h, sizeof h, 1, fp) == 1 && fwrite(data, 1, 55, fp) == 55);
    rewind(fp);
    assert(replay(fp, &r) < 0);
    fclose(fp);
    static uint8_t usb[RADIO_FRAME_2];
    R.buf = usb; R.head = R.have = 1; R.off = 0; R.len = sizeof usb;
    memcpy(usb, &h, sizeof h);
    assert(take_frame(sizeof h + 55) < 0);
    h.fmt = IQP_FMT_PHASE8; h.n = OFFSET_BLOCK + 1;
    memcpy(usb, &h, sizeof h); R.off = 0;
    assert(take_frame(sizeof usb) < 0 && R.wr == 0);
    h.fmt = IQP_FMT_PH8X2 | IQP_FMT_PAUSE; h.n = 7;
    memcpy(usb, &h, sizeof h); R.off = 0;
    assert(!take_frame(sizeof usb) && R.wr == 1);
    radio_done();

    /* A request carries field timing above the frame count. A fresh ring resets the sample position. */
    static struct {
        rsp_t reply;
        struct iqp_frame_hdr header;
        uint8_t payload[IQP_IQ8_MRC4_PRELUDE + 2 * 8];
        struct iqp_stats stats;
    } packet = {
        .reply = { MAGIC, CMD_IQ_STREAM_PACKED, IQP_STATUS(8, IQP_FMT_IQ8_MRC4, 0), 0 },
        .header = { .magic = IQP_MAGIC, .fmt = IQP_FMT_IQ8_MRC4, .n = 8, .lost = 3 },
        .stats = { .magic = IQP_STATS_MAGIC },
    };
    const req_t q = { MAGIC, CMD_IQ_STREAM_PACKED, { hb_a0(1, 16000), RADIO_ALL, 8, IQP_F_CONTINUE } };
    R.buf = (uint8_t *)&packet; R.off = 0; R.len = sizeof packet;
    assert(!chunk(&q, NULL) && R.off == sizeof packet && R.wr == 2);
    const radio_frame_t *next = radio_next(0);
    assert(next && next->run == 1 && next->pos == 3 && R.pos == 11);
    radio_done();
    R.wr = R.rd = 0;
    R.st = (radio_stats_t){ 0 };
}

static void last_line(void) {
    V.f = &P.f[0];
    V.f->h = V.lines = FIELD_H;
    V.sent = 456; P.sent[0] = 123;
    field_grow(FIELD_H + 1);
    assert(P.sent[0] == 123);
    V.f = NULL; V.lines = 0;
}

static void backlog_test(void) {
    C.rd = UINT32_MAX - 1; C.wr = C.rd + 4;
    for (unsigned i = 0; i < 4; i++) {
        block_t *b = &C.b[(C.rd + i) % BLOCKS];
        b->t_us = 1 + i * 4000; b->n = 4000; b->lost = 10;
    }
    g_low_latency = 1;
    check_backlog();
    assert(C.skipped == 0 && C.backlog_us == 12000);
    C.b[1].t_us++;
    g_low_latency = 0;
    check_backlog();
    assert(C.skipped == 0 && C.backlog_us == 12001);
    g_low_latency = 1;
    check_backlog();
    assert(C.rd == 0 && C.skipped == 2 && C.b[0].lost == 8030 && C.b[1].lost == 10);
    check_backlog();
    assert(C.skipped == 2);
    C.wr = BLOCKS; C.b[BLOCKS - 1].t_us = 90000;
    C.b[0].lost = UINT32_MAX;
    check_backlog();
    assert(C.rd == BLOCKS - 1 && C.b[C.rd].lost == UINT32_MAX);
    g_low_latency = 0;
    C.wr = C.rd = C.skipped = 0; C.backlog_us = 0;
}

int main(void) {
    backlog_test();
    static radio_frame_t ring[RING];
    R.ring = ring;
    cond_init();
    frame_sizes();
    last_line();
    g_status = "analog.status";
    assert(sem_init(&g_later.sem, 0, 0) == 0);
    const uint64_t start = 1000000;
    R.st.frame_bytes = 123456789; R.st.queue_peak = RING;
    flight_report(5800, start, start);
    assert(!R.st.queue_peak && !g_later.f[LATER_PROFILE].full);

    for (unsigned i = 0; i < RING + 1; i++) frame();
    assert(R.st.overruns == 1 && R.st.frame_bytes == 123456789 + (RING + 1) * RADIO_FRAME);
    for (unsigned i = 0; i < RING; i++) {
        assert(radio_next(0) == &ring[i]);
        radio_done();
    }
    frame();
    assert(radio_next(0)->u.h.lost == RADIO_FRAME - sizeof(struct iqp_frame_hdr));
    R.st.restarts++; R.st.silent_ms = 321;
    flight_report(5800, start + 250000, start);
    assert(strstr(g_later.f[LATER_STREAM].text, "321 ms"));
    assert(R.st.queue_peak == RING && !g_later.f[LATER_FLIGHT].full);
    g_later.f[LATER_STREAM].full = 0;

    C.wr = 2; C.peak = 5; C.pairs[0] = 1; C.pairs[1] = 3;
    unsigned bins[65] = { [3] = 94, [12] = 4, [64] = 2 };
    assert(delay_percentile(bins, 100, 50) == 3 && delay_percentile(bins, 100, 95) == 12);
    assert(delay_percentile(bins, 100, 99) == 64 && delay_percentile(bins, 0, 95) == -1);
    G.delay[2] = G.delay[4] = 1;
    C.backlog_us = 15125; C.skipped = 4;
    G.n = 2; G.sum = 6000; G.max = 4000; G.tears = 1;
    g_out.shown = 500; g_out.late = 3; g_out.no_buffer = 1; g_out.recovered = 4;
    g_out.missed = g_out.missed_clear = 1;
    V.lost = RADIO_RATE / 10;
    R.st.restarts++;
    const hb_report_t hb = { .on = { 1, 0 }, .looked = 1, .used = 1 };
    headband_heard(R.run, &hb, WEAK_DB - 1);
    flight_log(LATER_GAIN, "gain event");
    flight_report(5800, start + 10000000, start);
    assert(strstr(web_perf, ",3.000,1,1,1\n"));
    const char *log = g_later.f[LATER_FLIGHT].text, *perf = g_later.f[LATER_PROFILE].text;
    assert(g_later.f[LATER_STREAM].full && g_later.f[LATER_GAIN].full);
    assert(strstr(log, "decoder 1.00%") && strstr(log, "restarts 2") && strstr(log, "pairs 75%"));
    assert(strstr(log, "headband 100/0 %") && strstr(log, "100% under"));
    assert(strstr(perf, "window=10.000") && strstr(perf, "usb_frame_MiB_s=0.10"));
    assert(strstr(perf, "radio_queue=1 radio_peak=128 radio_overruns=1 decoder_queue=2 decoder_peak=5"));
    assert(strstr(perf, "shown_fields=500 late_fields=3 no_buffer=1 recovered_fields=4"));
    assert(strstr(perf, "line_panel_mean_ms=3.000 line_panel_max_ms=4.000 line_groups=2 missed_groups=1 "));
    assert(strstr(perf, "missed_fields=1 missed_clear_fields=1 "));
    assert(strstr(perf, "line_panel_p50_ms=2 line_panel_p95_ms=4 line_panel_p99_ms=4 "));
    assert(strstr(perf, "backlog_max_ms=15.125 skipped_blocks=4 low_latency=0\n"));

    g_later.f[LATER_STREAM].full = g_later.f[LATER_FLIGHT].full = g_later.f[LATER_PROFILE].full = 0;
    radio_done(); C.rd = C.wr;
    flight_report(5800, start + 20500000, start);
    assert(!g_later.f[LATER_STREAM].full && strstr(log, "restarts 0") && strstr(log, "pairs 0%"));
    assert(!strstr(log, "headband"));
    assert(strstr(perf, "window=10.500") && strstr(perf, "usb_frame_MiB_s=0.00"));
    assert(strstr(perf, "radio_queue=0 radio_peak=1 radio_overruns=0 decoder_queue=0 decoder_peak=2"));
    assert(strstr(perf, "shown_fields=0 late_fields=0 no_buffer=0 recovered_fields=0"));
    assert(strstr(perf, "line_panel_mean_ms=-1.000 line_panel_max_ms=-1.000 line_groups=0 missed_groups=0 "));
    assert(strstr(perf, "missed_fields=0 missed_clear_fields=0 "));
    assert(strstr(perf, "line_panel_p95_ms=-1 line_panel_p99_ms=-1 backlog_max_ms=0.000 skipped_blocks=0"));
    R.st.failed = 1;
    flight_report(5800, start + 20500001, start);
    assert(strstr(g_later.f[LATER_STREAM].text, "given up"));
    sem_destroy(&g_later.sem);
    return 0;
}
