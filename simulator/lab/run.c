// SPDX-License-Identifier: AGPL-3.0-or-later
/* Internal worker launched by run.py. stdin carries an ASCII plan followed
 * by optional RGBA. stdout, when enabled, is paired NV12 preview video. */
#include "quality.h"
#include "target.h"
#include "rf/rf.h"
#include "stream/stream.h"
#include "replay/replay.h"
#include "../../view/iq_pack.h"
#include <math.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>

enum { W = PIC_W, H = PIC_H, N = W * H, RATE = 15360000 };
static uint8_t rgba[640 * 288 * 4], phase[RF_CAPACITY], ref[RF_CAPACITY], previous[3][N];
static uint64_t last[3];
static int have_previous;
static FILE *csv, *archive;

static void die(const char *message) {
    fprintf(stderr, "Receiver lab: %s\n", message);
    exit(1);
}

static void push(const uint8_t *bytes, int n, uint32_t gap) {
    if (archive) {
        static uint16_t seq;
        uint8_t head[] = {
            'I',       'Q',      'P',    '1', seq, seq >> 8, IQP_FMT_PHASE8 | (gap ? IQP_FMT_PAUSE : 0),
            0,         n,        n >> 8, 0,   0,   gap,      gap >> 8,
            gap >> 16, gap >> 24};
        ++seq;
        if (fwrite(head, 1, sizeof head, archive) != sizeof head ||
            fwrite(bytes, 1, n, archive) != (size_t)n)
            die("capture write failed");
    }
    for (int k = 0; k < 2; k++)
        if (stream_push(k, bytes, n, gap) < 0)
            die("invalid receiver packet");
}

static double alignment(int k) {
    int32_t a, b;
    float unused, period;
    const fm_cvbs_demod_t *clean = stream_decoder(2);
    if (!fm_cvbs_field(stream_decoder(k), &a, &unused) || !fm_cvbs_field(clean, &b, &period) ||
        period <= 0 || clean->p_est <= 0)
        return -1;
    return fabs(remainder((double)a - b, period)) / clean->p_est;
}

// Half-size both pictures together so a blind test can never drift out of sync.
static void preview(void) {
    static uint8_t video[N * 3 / 4];
    for (int k = 0; k < 2; ++k) {
        const uint8_t *y = stream_y(k), *uv = stream_uv(k);
        for (int j = 0; j < H / 2; j++) {
            uint8_t *dst = video + j * W + k * W / 2;
            const uint8_t *src = y + 2 * j * W;
            for (int i = 0; i < W; i += 2)
                dst[i / 2] = (src[i] + src[i + 1] + src[i + W] + src[i + W + 1] + 2) / 4;
        }
        for (int j = 0; j < H / 4; j++) {
            uint8_t *dst = video + N / 2 + j * W + k * W / 2;
            const uint8_t *src = uv + 2 * j * W;
            for (int i = 0; i < W; i += 4)
                for (int c = 0; c < 2; c++)
                    dst[i / 2 + c] =
                        (src[i + c] + src[i + 2 + c] + src[i + W + c] + src[i + W + 2 + c] + 2) / 4;
        }
    }
    if (fwrite(video, 1, sizeof video, stdout) != sizeof video)
        die("preview pipe failed");
}

static void mark(void) {
    for (int k = 0; k < 3; k++)
        last[k] = stream_fields(k);
}

static void score(int tick, int chart, int captured, int height, uint64_t gap, int video) {
    const char *names[] = {"A", "B"};
    int clean_ok = !captured && stream_fields(2) - last[2] == 1 && stream_height(2) == height &&
                   stream_decoder(2)->v_locked && stream_decoder(2)->hsync_locked;
    unsigned changed = 0, chroma = 0;
    const uint8_t *a = stream_y(0), *b = stream_y(1), *u = stream_uv(0), *v = stream_uv(1);
    for (int j = 0; j < N; j++)
        changed += a[j] != b[j];
    for (int j = 0; j < N / 2; j++)
        chroma += u[j] != v[j];
    for (int k = 0; k < 2; k++) {
        const fm_cvbs_demod_t *d = stream_decoder(k);
        uint64_t fresh = stream_fields(k) - last[k];
        int h = stream_height(k);
        int lock = d->v_locked && d->hsync_locked && h == height;
        fprintf(csv, "%d,%s,%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%d,%d,%d,%u,%u,", tick,
                names[k], stream_samples(k), stream_last(k), gap, fresh, h, d->v_locked, d->hsync_locked,
                changed, chroma);
        double interval = stream_interval_us(k);
        if (interval >= 0)
            fprintf(csv, "%.4f", interval);
        fputc(',', csv);
        if (captured) {
            fprintf(csv, ",%d,,,,,,,,,\n", lock && fresh == 1 && !gap);
            continue;
        }
        double align = alignment(k);
        // Modulo phase alone can make an entire field slip look aligned.
        uint64_t t = stream_last(k), ref_t = stream_last(2);
        uint64_t delta = t > ref_t ? t - ref_t : ref_t - t;
        int same_field = delta < (height == 288 ? 153600u : 128128u);
        int valid = clean_ok && same_field && lock && fresh == 1 && align >= 0 && align <= 1 && !gap;
        fprintf(csv, "%.6f,%d,%d", align, valid, clean_ok);
        if (!clean_ok) {
            fputs(",,,,,,,,\n", csv);
            continue;
        }
        quality_t q =
            quality(stream_y(k), stream_uv(k), stream_y(2), stream_uv(2),
                    have_previous ? previous[k] : NULL, have_previous ? previous[2] : NULL, chart);
        fprintf(csv, ",%.6f,%.6f,%d,%.6f,%.6f,%.6f,%.6f,%.6f\n", q.y_mae, q.uv_mae, q.large, q.edge_pct,
                q.osd_pct, q.wire_pct, q.temporal_mae, q.motion_mae);
    }
    if (clean_ok)
        for (int k = 0; k < 3; k++)
            memcpy(previous[k], stream_y(k), N);
    have_previous = clean_ok;
    mark();
    if (video)
        preview();
}

static void timing(int captured) {
    FILE *fp = fopen("timing.csv", "w");
    if (!fp)
        die("cannot open timing.csv");
    fputs("path,pieces,batches,rows,late_batches,late_rows,fields,skipped_fields,lost_samples,"
          "state_bytes,decode_us,filter_us,trial_us,decode_p99_us,decode_max_us,filter_p99_us,"
          "filter_max_us,trial_p99_us,trial_max_us,buffer_mean_us,buffer_max_us,late_max_us,"
          "lead_us,blocked_rows,pending_peak,row_state_bytes,trial_calls,buffer_p99_us,latency_mean_us,latency_p99_us,latency_max_us,process_peak_kib\n",
          fp);
    struct rusage usage = {0};
    getrusage(RUSAGE_SELF, &usage);
    for (int k = 0; k < (captured ? 2 : 3); k++) {
        stream_stats_t s;
        stream_stats(k, &s);
        fprintf(fp, "%s", k == 0 ? "A" : k == 1 ? "B" : "reference");
#define COUNT(x) fprintf(fp, ",%" PRIu64, s.x)
#define TIME(x) fprintf(fp, ",%.4f", s.x)
        COUNT(pieces);
        COUNT(batches);
        COUNT(rows);
        COUNT(late_batches);
        COUNT(late_rows);
        COUNT(fields);
        COUNT(skipped_fields);
        COUNT(lost_samples);
        COUNT(state_bytes);
        TIME(decode_us);
        TIME(filter_us);
        TIME(trial_us);
        TIME(decode_p99_us);
        TIME(decode_max_us);
        TIME(filter_p99_us);
        TIME(filter_max_us);
        TIME(trial_p99_us);
        TIME(trial_max_us);
        TIME(buffer_mean_us);
        TIME(buffer_max_us);
        TIME(late_max_us);
        TIME(lead_us);
        COUNT(blocked_rows);
        COUNT(pending_peak);
        COUNT(row_state_bytes);
        COUNT(trial_calls);
        TIME(buffer_p99_us);
        TIME(latency_mean_us);
        TIME(latency_p99_us);
        TIME(latency_max_us);
        fprintf(fp, ",%ld\n", usage.ru_maxrss);
    }
    if (ferror(fp) || fclose(fp))
        die("timing write error");
}

int main(int argc, char **argv) {
    int pal, bw, fields, warmup, source, save, preview_count, small_cp, drop_at, drop, restart, gap_at,
        hits;
    unsigned seed, gap;
    int derived, acquire;
    float strength, cnr, echo, interference, fade, ppm;
    double lead;
    if (argc != 2 ||
        scanf("%d%d%d%d%d%d%d%d%u%f%lf%f%f%f%f%d%f%d%d%d%d%u%d%d", &pal, &bw, &fields, &warmup, &source,
              &save, &preview_count, &small_cp, &seed, &strength, &lead, &cnr, &echo, &interference, &fade,
              &hits, &ppm, &drop_at, &drop, &restart, &gap_at, &gap, &derived, &acquire) != 24 ||
        getchar() != '\n' || (pal != 0 && pal != 1) || gap > 240000)
        die("invalid run plan");
    int height = pal ? 288 : 240, captured = source == 2;
    if (captured) {
        if ((derived ? replay_open_derived(argv[1]) : replay_open_mode(argv[1], bw, small_cp)) < 0)
            die(replay_error());
    } else {
        rf_reset(pal, seed, bw);
        if (save && !(archive = fopen("signal.iqp", "wb")))
            die("cannot save signal");
    }
    csv = fopen("fields.csv", "w");
    if (!csv)
        die("cannot open fields.csv");
    fputs("interval,path,samples,last_completion,lost,completed,height,vlock,hlock,changed_y,"
          "changed_uv,latency_us,phase_lines,valid,clean_ok,y_mae,uv_mae,large,edge_pct,osd_pct,wire_pct,"
          "temporal_mae,motion_mae\n",
          csv);
    stream_reset(RUN_MODE, strength, lead);
    int scored = 0;
    if (captured) {
        /* A recording has no known camera timebase. Group whole packets in
         * nominal field windows. Never interpolate missed samples. */
        uint64_t clock = 0, window = 0;
        while (scored < fields) {
            uint64_t skipped = 0, start = clock;
            int n;
            do {
                uint32_t missing = 0;
                n = replay_next(phase, &missing);
                if (n < 0)
                    die(replay_error());
                if (!n)
                    break;
                push(phase, n, missing);
                skipped += missing;
                clock += missing + (uint64_t)n;
            } while (clock < window + (pal ? 307200 : 256256));
            if (clock > start) {
                scored++;
                score(scored, 0, 1, height, skipped, scored <= preview_count);
            }
            if (!n)
                break;
            window = clock / (pal ? 307200 : 256256) * (pal ? 307200 : 256256);
        }
        replay_close();
    } else {
        for (int t = 1 - warmup; t <= fields; t++) {
            if (!source)
                draw_target(rgba, height, t <= 1 ? 0 : (unsigned)(t - 1));
            else if (t == 1 - warmup || t > 1) {
                size_t length = 640 * height * 4;
                if (fread(rgba, 1, length, stdin) != length)
                    die("video ended early");
            }
            if (t == 1) {
                stream_clear_stats();
                mark();
            }
            int lost = t > 0 && t == gap_at ? (int)gap : 0;
            float db = t > 0 && t >= drop_at && t < drop_at + drop ? -18 : cnr;
            int n = (acquire && t <= 0) ? rf_field(rgba, phase, ref, 60, 0, 0, 0, 0, ppm, 0)
                                        : rf_field(rgba, phase, ref, db, echo, interference, fade, hits,
                                                   ppm, t > 0 && t == restart);
            if (n <= lost || n > RF_CAPACITY)
                die("RF packet length out of range");
            for (int j = lost; j < n; j += IQP_SMALL_N)
                push(phase + j, n - j > (int)IQP_SMALL_N ? (int)IQP_SMALL_N : n - j, j == lost ? lost : 0);
            for (int j = 0; j < n; j += IQP_SMALL_N)
                if (stream_push(2, ref + j, n - j > (int)IQP_SMALL_N ? (int)IQP_SMALL_N : n - j, 0) < 0)
                    die("bad reference packet");
            if (t > 0) {
                score(t, !source, 0, height, lost, t <= preview_count);
                scored++;
            }
        }
    }
    if (!scored)
        die("no scored data");
    if (ferror(csv) || fclose(csv) || fflush(stdout))
        die("output error");
    if (archive && (ferror(archive) || fclose(archive)))
        die("signal write error");
    timing(captured);
    return 0;
}
