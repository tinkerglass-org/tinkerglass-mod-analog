// SPDX-License-Identifier: AGPL-3.0-or-later
#define _POSIX_C_SOURCE 200809L
#include "stream.h"
#include "display.h"
#include "../../../view/iq_pack.h"
#include <stdlib.h>
#include <string.h>
#include <time.h>
#ifdef LAB_TRIAL
#include "experiment.h"
#endif
#ifdef LAB_ROWS
#include "rows.h"
#endif

enum { RATE = 15360000, AREA = PIC_W * PIC_H, BINS = 4096 };
typedef struct {
    uint8_t y[AREA], uv[AREA / 2];
} nv12_t;
typedef struct {
    fm_cvbs_demod_t d;
    field_t field;
    parity_t parity;
    calm_t calm;
    scaler_t scaler;
    nv12_t frame[2];
    int locked, front, shown_height, arrived, processed, rows, mode, bypass;
    uint64_t samples, last, fields;
    double ready[FIELD_H], decoder_free, scaler_free;
} path_t;

typedef struct {
    uint64_t hist[BINS], count, max_ns;
    double total_us;
} timer_data_t;
typedef struct {
    timer_data_t decode, filter, trial, hold, latency;
    double interval_us;
    uint64_t interval_rows;
    stream_stats_t totals;
    double buffer_row_us, staging_us;
} meters_t;

static path_t paths[3];
static meters_t meters[3];
static float strength;
static double lead;

static uint64_t now_ns(void) {
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t))
        abort();
    return (uint64_t)t.tv_sec * 1000000000 + t.tv_nsec;
}

/* Nanosecond bins for short samples; keep eight significant bits for longer
 * ones. No growing event list, and no sorting on the measured path. */
static double sample(timer_data_t *t, uint64_t n, unsigned weight) {
    double us = n / 1000.0;
    if (n > t->max_ns)
        t->max_ns = n;
    t->total_us += us * weight;
    t->count += weight;
    unsigned base = 0;
    while (n >= 256) {
        n >>= 1;
        base += 128;
    }
    unsigned bin = base + (unsigned)n;
    t->hist[bin < BINS ? bin : BINS - 1] += weight;
    return us;
}

static double record(timer_data_t *t, uint64_t start) {
    return sample(t, now_ns() - start, 1);
}

static double p99(const timer_data_t *t) {
    if (!t->count)
        return 0;
    uint64_t sum = 0, rank = t->count - t->count / 100;
    for (int i = 0; i < BINS - 1; ++i) {
        sum += t->hist[i];
        if (sum < rank)
            continue;
        unsigned shift = i < 256 ? 0 : i / 128 - 1;
        uint64_t hi = ((uint64_t)(i - 128 * shift + 1) << shift) - 1;
        return (hi < t->max_ns ? hi : t->max_ns) / 1000.0;
    }
    return t->max_ns / 1000.0;
}

void stream_clear_stats(void) {
    memset(meters, 0, sizeof meters);
}

double stream_interval_us(int i) {
    meters_t *m = &meters[i];
    double mean = m->interval_rows ? m->interval_us / m->interval_rows : -1;
    m->interval_us = 0;
    m->interval_rows = 0;
    return mean;
}

void stream_stats(int i, stream_stats_t *out) {
    meters_t *m = &meters[i];
    *out = m->totals;
    out->pieces = m->decode.count;
    out->batches = m->filter.count;
    out->decode_us = m->decode.total_us;
    out->filter_us = m->filter.total_us + m->staging_us;
    out->trial_us = m->trial.total_us;
    out->decode_p99_us = p99(&m->decode);
    out->filter_p99_us = p99(&m->filter);
    out->trial_p99_us = p99(&m->trial);
    out->decode_max_us = m->decode.max_ns / 1000.0;
    out->filter_max_us = m->filter.max_ns / 1000.0;
    out->trial_max_us = m->trial.max_ns / 1000.0;
    out->trial_calls = m->trial.count;
    out->latency_mean_us = out->rows ? m->latency.total_us / out->rows : 0;
    out->latency_p99_us = p99(&m->latency);
    out->latency_max_us = m->latency.max_ns / 1000.0;
    out->buffer_p99_us = p99(&m->hold);
#ifdef LAB_ROWS
    if (paths[i].mode == STREAM_ROWS)
        out->row_state_bytes = lab_rows_bytes();
#endif
    out->buffer_mean_us = out->rows ? m->buffer_row_us / out->rows : 0;
    out->lead_us = lead;
    out->state_bytes = sizeof(path_t);
#ifdef LAB_TRIAL
    if (paths[i].mode == STREAM_FIELD)
        out->state_bytes += sizeof(fm_cvbs_demod_t);
#endif
}

static void begin(path_t *p) {
    if (p->d.v_locked && !p->locked)
        memset(&p->parity, 0, sizeof p->parity);
    p->locked = p->d.v_locked;
    p->field.lower = parity_next(&p->parity, p->d.vs_frac);
    p->field.h = p->d.out_h == 288 ? 288 : 240;
    p->arrived = p->processed = p->rows = p->bypass = 0;
}

void stream_reset(int mode, float amount, double lead_us) {
    picture_init(PIC_W, PIC_H);
    g_calm = g_hold_lost = 1;
    strength = amount;
    lead = lead_us;
    stream_clear_stats();
#ifdef LAB_TRIAL
    lab_reset();
#endif
#ifdef LAB_ROWS
    lab_rows_reset();
#endif
    memset(paths, 0, sizeof paths);
    for (int i = 0; i < 3; ++i) {
        path_t *p = &paths[i];
        p->mode = mode == STREAM_COMPARE && i == 0 ? STREAM_FIELD
                  : i == 1                         ? (mode == STREAM_COMPARE ? STREAM_ROWS : mode)
                                                   : STREAM_BASE;
        fm_cvbs_init(&p->d, RATE, 1);
        p->d.despike = CVBS_CLICK_IMPULSES;
        p->d.steady_black = 1;
#ifdef CVBS_BURST_REF
        p->d.late_core = g_calm;
#endif
        memset(p->frame[0].y, 16, AREA);
        memset(p->frame[0].uv, 128, AREA / 2);
        begin(p);
    }
}

static void batch(path_t *p, meters_t *m, int end) {
    uint64_t start = now_ns();
    uint64_t extra = 0;
    field_t *f = &p->field;
    int l = p->processed;
    if (!l)
        picture_begin(&p->scaler, f);
#ifdef LAB_ROWS
    if (p->mode == STREAM_ROWS && !p->bypass) {
        uint64_t before = now_ns();
        lab_rows_apply(f, &p->d, l, end, strength);
        extra = now_ns() - before;
        p->scaler_free += sample(&m->trial, extra, 1);
    }
#endif
    field_calm(&p->calm, f, l, end);
    picture_across(&p->scaler, f, l, end);
    int rows = picture_ready(&p->scaler, f, p->rows, end);
    nv12_t *dst = &p->frame[!p->front];
    if (rows > p->rows)
        picture_down(&p->scaler, f, dst->y, dst->uv, PIC_W, p->rows, rows);
    p->processed = end;
    p->rows = rows;
    p->scaler_free += sample(&m->filter, now_ns() - start - extra, 1);
}

#ifdef LAB_TRIAL
/* A decoder can revisit lines during sync acquisition. Give the whole-field
 * adapter exactly the rows the viewer took at first arrival. The decoder's
 * current height can already refer to the next field. */
static void filter_field(path_t *p) {
    static fm_cvbs_demod_t held;
    field_t *f = &p->field;
    held = p->d;
    held.out_h = f->h;
    size_t n = (size_t)f->h;
    memcpy(held.out_y, f->y, n * FIELD_W);
    for (int c = 0; c < 2; ++c)
        memcpy(held.out_c[c], f->c[c], n * (FIELD_W / 2));
    memcpy(held.line_noise, f->noise, n);
    memcpy(held.tip_noise, f->tip, n);
    memcpy(held.click, f->click, n * (FIELD_W / 8));
#ifdef CVBS_BURST_REF
    memcpy(held.line_colour, f->colour, n);
    memcpy(held.line_core, f->core, n);
#endif
    const fm_cvbs_demod_t *picture = lab_picture(&held, strength);
    memcpy(f->y, picture->out_y, n * FIELD_W);
    for (int c = 0; c < 2; ++c)
        memcpy(f->c[c], picture->out_c[c], n * (FIELD_W / 2));
}
#endif

/* Model two serial workers per receiver on a common sample clock. No path
 * inherits CPU time from another one, the replay source or the scorer. */
static void release(path_t *p, meters_t *m, double arrival, int limit) {
    if (p->scaler_free < p->decoder_free)
        p->scaler_free = p->decoder_free;
#ifdef LAB_TRIAL
    if (p->mode == STREAM_FIELD && !p->bypass) {
        uint64_t start = now_ns();
        filter_field(p);
        p->scaler_free += record(&m->trial, start);
    }
#endif
    while (p->processed < limit) {
        /* Replay exactly the same line batches for a field-only filter.
         * Its earliest rows waited until the completion piece arrived. */
        double ready = p->ready[p->processed];
        int end = p->processed + 1;
        while (end < limit && end < p->processed + 8 && p->ready[end] == ready)
            end++;
        int previous = p->rows;
        batch(p, m, end);
        int rows = p->rows - previous;
        if (!rows)
            continue;
        double wait = arrival - ready;
        stream_stats_t *s = &m->totals;
        s->rows += rows;
        m->buffer_row_us += wait * rows;
        sample(&m->hold, (uint64_t)(wait * 1000 + .5), (unsigned)rows);
        if (wait > lead)
            s->blocked_rows += rows;
        if (wait > s->buffer_max_us)
            s->buffer_max_us = wait;
        // Both clocks are absolute. Subtract once so overlapping work counts only once.
        double latency = p->scaler_free - ready;
        sample(&m->latency, (uint64_t)(latency * 1000 + .5), (unsigned)rows);
        m->interval_us += latency * rows;
        m->interval_rows += rows;
        double late = latency - lead;
        if (late > 0) {
            s->late_batches++;
            s->late_rows += rows;
            if (late > s->late_max_us)
                s->late_max_us = late;
        }
    }
}

static int piece(path_t *p, meters_t *m, const uint8_t *phase, uint32_t n) {
    p->samples += n;
    const double arrival = p->samples * (1000000.0 / RATE);
    int ends;
    uint64_t start = now_ns();
    if (!phase) {
        ends = fm_cvbs_skip(&p->d, n);
#ifdef LAB_TRIAL
        if (p->mode == STREAM_TRIAL)
            lab_reset(); /* auxiliary state cannot infer the gap */
#endif
    }
#ifdef LAB_TRIAL
    else if (p->mode == STREAM_FIELD || p->mode == STREAM_TRIAL)
        ends = lab_process(&p->d, phase, (int)n);
#endif
    else
        ends = fm_cvbs_process_phase8(&p->d, phase, n);
    double cost = record(&m->decode, start);
    if (p->decoder_free < arrival)
        p->decoder_free = arrival;
    p->decoder_free += cost;

    if (!phase) {
        m->totals.lost_samples += n;
        m->totals.skipped_fields += ends;
    }
    int lines = ends ? p->field.h : p->d.cur_line - (p->d.out_h == 288 ? 23 : 20);
    if (lines < 0)
        lines = 0;
    if (lines > p->field.h)
        lines = p->field.h;
    /* A partial field must not prime filter history. A streaming trial
     * may already have emitted earlier lines when a rewind occurs. */
    if ((p->mode == STREAM_FIELD || p->mode == STREAM_ROWS) && !p->bypass &&
        (!phase || lines < p->arrived)) {
        uint64_t reset = now_ns();
#ifdef LAB_TRIAL
        if (p->mode == STREAM_FIELD)
            lab_reset();
#endif
#ifdef LAB_ROWS
        if (p->mode == STREAM_ROWS)
            lab_rows_reset();
#endif
        if (p->scaler_free < p->decoder_free)
            p->scaler_free = p->decoder_free;
        p->scaler_free += record(&m->trial, reset);
        p->bypass = 1;
    }
    if (!phase && !ends)
        return 0;
    if (lines > p->arrived) {
        uint64_t before = now_ns();
        copy_lines(&p->field, &p->d, p->arrived, lines);
        if (p->scaler_free < p->decoder_free)
            p->scaler_free = p->decoder_free;
        double copy_us = (now_ns() - before) / 1000.0;
        p->scaler_free += copy_us;
        m->staging_us += copy_us;
    }
    while (p->arrived < lines)
        p->ready[p->arrived++] = arrival;
    int limit = p->mode == STREAM_FIELD && !ends ? 0 : p->arrived;
#ifdef LAB_ROWS
    if (p->mode == STREAM_ROWS && !p->bypass && p->arrived) {
        if (p->scaler_free < p->decoder_free)
            p->scaler_free = p->decoder_free;
        uint64_t before = now_ns();
        limit = lab_rows_ready(&p->d, p->field.h, p->arrived, ends != 0, strength);
        p->scaler_free += record(&m->trial, before);
        if (limit < p->processed || limit > p->arrived || (ends && limit != p->field.h))
            return -1;
    }
#endif
    if (limit > p->processed)
        release(p, m, arrival, limit);
    uint64_t pending = (uint64_t)(p->arrived - p->processed);
    if (pending > m->totals.pending_peak)
        m->totals.pending_peak = pending;
    if (ends) {
        if (ends > 1)
            p->parity.n += (unsigned)(ends - 1);
        p->front = !p->front;
        p->last = p->samples;
        p->shown_height = p->field.h;
        p->fields += ends;
        m->totals.fields += ends;
        begin(p);
    }
    return ends;
}

int stream_push(int i, const uint8_t *phase, int n, uint32_t lost) {
    if ((unsigned)i >= 3 || n < 0 || (n && !phase))
        return -1;
    path_t *p = &paths[i];
    meters_t *m = &meters[i];
    int ends = lost ? piece(p, m, NULL, lost) : 0;
    if (ends < 0)
        return -1;
    while (n > 0) {
        int k = n < (int)IQP_SMALL_N ? n : (int)IQP_SMALL_N;
        int next = piece(p, m, phase, (uint32_t)k);
        if (next < 0)
            return -1;
        ends += next;
        n -= k;
        phase += k;
    }
    return ends;
}

const fm_cvbs_demod_t *stream_decoder(int i) {
    return &paths[i].d;
}
uint64_t stream_samples(int i) {
    return paths[i].samples;
}
uint64_t stream_fields(int i) {
    return paths[i].fields;
}
uint64_t stream_last(int i) {
    return paths[i].last;
}
const uint8_t *stream_y(int i) {
    return paths[i].frame[paths[i].front].y;
}
const uint8_t *stream_uv(int i) {
    return paths[i].frame[paths[i].front].uv;
}
int stream_height(int i) {
    return paths[i].shown_height;
}
