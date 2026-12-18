// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * analog_view: analog video from the goggles' own radio on the panels.
 *
 *   radio thread    samples from USB into a ring                             radio.c
 *   cleaning thread the receiver's DC offset, frame by frame                 offset.c
 *   main thread     FM and video decoding, line by line                      fm_cvbs_demod.c
 *   scaler thread   each line into the panel-sized picture as it comes in,   picture.c
 *                   right into the one that is on the panel
 *   pacing thread   the panel's refresh, kept just behind those lines         pace.h
 *   writing thread  the status and other small files on flash                later.h
 *   display         VIDEO0 plane below the stock UI                          screen.c
 */
#include <fcntl.h>
#include <getopt.h>
#include <math.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <sys/resource.h>
#include <time.h>
#include <unistd.h>
#include "antenna.h"
#include "fm_cvbs_demod.h"
#include "settings.h"
#include "load.h"
#include "offset.h"
#include "pair.h"
#include "mrc4.h"
#include "iqlp.h"
#include "gain.h"
#include "queue_notify.h"
#include "gfsk.h"
#include "headband.h"
#include "hud.h"
#include "later.h"
#include "pace.h"
#include "picture.h"
#include "radio.h"
#include "scan.h"
#include "screen.h"
#include "service.h"
#include "trim.h"
#include "video.h"
#include "tg_contract.h"
#include "../gen/tg_analog_contract.h"


/* Ahead of the goggles' other programs, which keep all four cores busy: with normal priority half of a
 * field's time went by waiting for a core. Below the radio's thread (radio.c); together the threads
 * need less than two cores. */
static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static volatile int g_exit;
static void on_signal(int s) { (void)s; g_exit = 1; }
static const char *g_status, *g_name = "";
static int g_low_latency;              /* fixed for the life of this viewer */

/* ---- decoder → scaler: fields that are still growing ---- */
#define FIELDS 3
static struct {
    pthread_mutex_t mu; pthread_cond_t cv;
    field_t f[FIELDS];
    unsigned begun, taken;      /* fields started by the decoder / finished by the scaler */
    int lines[FIELDS];          /* decoded so far */
    double sent[FIELDS];        /* when the last of them was complete on the air, but for the radio's constant delay */
    int state[FIELDS];          /* GROWING, SHOW, or DROP */
    int clear[FIELDS];          /* SHOW: a clear picture */
    int quit;
} P = { .mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER };
enum { GROWING, SHOW, DROP };

typedef struct {
    unsigned shown, no_buffer, recovered, late, missed, missed_clear;
    uint64_t lat_sum, lat_max, scale_us;
} output_t;
static output_t g_out;          /* protected by P.mu */

static output_t output_take(void) {
    pthread_mutex_lock(&P.mu);
    const output_t out = g_out;
    g_out = (output_t){ 0 };
    pthread_mutex_unlock(&P.mu);
    return out;
}

/* ---- the panel's refresh (pace.h) ---- */
static struct {
    pthread_mutex_t mu;
    pace_t p;
    int on, quit;               /* on: the panel can follow */
    unsigned delay[65];                 /* estimated row delay in ms, 64 includes the tail */
    unsigned sets, n, tears; double sum, max;           /* of the rows: from the radio to the panel */
} G = { .mu = PTHREAD_MUTEX_INITIALIZER };

#define STARTS 6
#define SYNCS  7
static void pace_now(void) {
    int h, v, ok = 0, tries = 0, fast = 0;
    double missed = 0, first = 0, t[SYNCS];
    pthread_mutex_lock(&G.mu);
    h = G.p.h1; v = G.p.v1;
    const int lock = G.p.lock;
    const double at = G.p.at, T = h * (double)v / PACE_PIXELS / (1 + G.p.clock * 1e-6), warm = G.p.warm;
    pthread_mutex_unlock(&G.mu);
    do {
        int h0, v0;
        screen_timing(&h0, &v0);
        const double after = fast ? SCREEN_START_FAST : h == h0 && v == v0 ? SCREEN_START : SCREEN_START_NEW, takes = h0 * (double)v0 / PACE_PIXELS + after;
        ok = screen_stop(h, v) == 0;
        const double soon = (double)now_us() + 300 + takes, start = at + ceil((soon - at) / T) * T - takes;
        for (double d; (d = start - (double)now_us()) > 0;) if (d > 200) usleep((useconds_t)(d - 100));
        ok = screen_start() == 0 && ok;
        int n = 0;
        screen_vsync();                 /* the first one is not always one */
        for (int i = 0; ok && i < 2 * SYNCS && n < SYNCS; i++) if (screen_vsync() == 0) t[n++] = (double)now_us();
        ok = ok && n == SYNCS;
        if (ok) missed = pace_missed(at, T, t, n);
        if (!tries) first = missed;
        fast = pace_same(after + missed, SCREEN_START_FAST, T);         /* the next one is rather of the same kind */
    } while (++tries < STARTS && ok && pace_again(missed, tries, lock));
    pthread_mutex_lock(&G.mu);
    pace_set(&G.p);
    G.on = ok; G.sets += (unsigned)tries;
    if (!ok) G.p.trim = G.p.clock = 0;
    pthread_mutex_unlock(&G.mu);
    if (!ok) trim_set(0);               /* whole fields from now on: nothing moves the clock any more */
    fprintf(stderr, "panel: %dx%d, %.2f Hz, after %d tries, off by %.1f ms (at first %.1f), camera to slow down by %.1f ppm%s\n", h, v, 1e6 / T, tries, missed / 1e3, first / 1e3, warm * 1e6, ok ? "" : ", failed");
}

static void *pacer(void *arg) {
    (void)arg;
    first_in_line(7);
    for (;;) {
        pthread_mutex_lock(&G.mu);
        const int on = G.on, quit = G.quit, due = G.p.due;
        pthread_mutex_unlock(&G.mu);
        if (quit) return NULL;
        if (on && due) pace_now();
        if (!on || screen_vsync() < 0) { usleep(20000); continue; }
        const double t = (double)now_us();
        pthread_mutex_lock(&G.mu);
        pace_vsync(&G.p, t);
        const double clock = pace_clock(&G.p);
        const int move = clock != G.p.clock;
        G.p.clock = clock;
        pthread_mutex_unlock(&G.mu);
        if (move) trim_set(clock);
    }
}

/* The skew belongs to the goggles, not to the camera: it is kept next to the status file */
static char g_clock[300];
static skew_t g_skew;                   /* the cleaner's */
static unsigned g_seconds;              /* measured */

static void clock_read(void) {
    double ppm;
    FILE *f = g_clock[0] ? fopen(g_clock, "r") : NULL;
    const int good = f && fscanf(f, "skew_ppm=%lf", &ppm) == 1 && fabs(ppm) * 1e-6 < PACE_SKEW_MAX;
    if (f) fclose(f);
    if (good) skew_init(&g_skew, ppm * 1e-6, SKEW_KNOWN); else skew_init(&g_skew, PACE_SKEW, SKEW_GUESS);
}

static void clock_frame(const radio_frame_t *r) {
    if (r->u.h.lost) skew_gap(&g_skew);
    if (!skew_frame(&g_skew, r->u.h.n * 1e6 / RADIO_RATE, (double)r->t_us)) return;
    pthread_mutex_lock(&G.mu);
    G.p.skew = skew_now(&g_skew);
    g_seconds++;
    pthread_mutex_unlock(&G.mu);
}

/* Once a second */
static void clock_keep(void) {
    static unsigned next = 15;          /* s: good to 0.3 ppm by then */
    static int off;
    char t[200];
    pthread_mutex_lock(&G.mu);
    const pace_t p = G.p;
    const unsigned s = g_seconds;
    pthread_mutex_unlock(&G.mu);
    if (p.off && !off) {
        snprintf(t, sizeof t, "panel: %.1f ms ahead, given up: whole fields from now on\n", p.ahead / 1e3);
        off = later(LATER_LOG, "", t);
    }
    if (s < next || !g_clock[0]) return;
    snprintf(t, sizeof t, "skew_ppm=%.2f\n", p.skew * 1e6);
    if (!later(LATER_CLOCK, g_clock, t)) return;
    next = s + 60;
    snprintf(t, sizeof t, "panel: skew %.2f ppm, field %.3f us, rows %.2f ms ahead, clock %+.1f ppm\n", p.skew * 1e6, p.field, p.ahead / 1e3, p.clock);
    later(LATER_LOG, "", t);
}

/* The pacer learns from clear pictures only: what it finds in noise is no camera's timing. What is shown does not
 * depend on it: once the panel runs at the camera's rate, rows go into the picture on it, noise or not, so that the way
 * a field reaches the panel never changes with what is in it. Whole fields only before that and after it gave up. */
static int g_learn;
static int g_width = PIC_W, g_height = PIC_H;      /* the picture's, set before the HUD starts */

static const char *shape_name(int shape) {
    return shape == PIC_SHAPE_169 ? "16:9" : shape == PIC_SHAPE_2X ? "Native 2x" : "4:3";
}

static void show_black(void) {
    screen_buf_t *b = screen_get();
    if (!b) return;
    memset(b->y, 16, (size_t)b->stride * g_height);
    memset(b->uv, 128, (size_t)b->stride * g_height / 2);
    screen_push(b);
}

static void *scaler(void *arg) {
    (void)arg;
    static scaler_t s;
    static calm_t calm;
    first_in_line(4);
    for (;;) {
        pthread_mutex_lock(&P.mu);
        while (P.taken == P.begun && !P.quit) pthread_cond_wait(&P.cv, &P.mu);
        const int quit = P.quit;
        const unsigned i = P.taken % FIELDS;
        pthread_mutex_unlock(&P.mu);
        if (quit) return NULL;

        field_t *f = &P.f[i];
        picture_begin(&s, f);
        screen_buf_t *b = NULL;
        int seen = 0, lines = 0, rows = 0, state, delayed = 0, missed = 0;
        uint64_t busy = 0;
        pthread_mutex_lock(&G.mu);
        const int follow = G.on && !G.p.off;
        const int learn = follow && __atomic_load_n(&g_learn, __ATOMIC_RELAXED);
        int chase = follow && G.p.set && (f->h == 288) == (pace_period(&G.p) > 18000);
        pace_begin(&G.p);
        if (!learn) G.p.n = 0;
        pthread_mutex_unlock(&G.mu);
        if (chase && !(b = screen_front())) chase = 0;
        do {
            pthread_mutex_lock(&P.mu);
            while (P.lines[i] == seen && P.state[i] == GROWING && !P.quit) pthread_cond_wait(&P.cv, &P.mu);
            const int have = P.lines[i];
            const double sent = P.sent[i];
            state = P.quit ? DROP : P.state[i];
            pthread_mutex_unlock(&P.mu);
            if (state == DROP) break;
            /* A buffer may return while this field grows. Retry only on a decoder
             * update, keeping every unscaled line for the first successful try. */
            seen = have;
            if (!b) b = screen_get();
            const uint64_t t0 = g_status ? 0 : now_us();
            if (b) {
                /* a few lines at a time: their scaled copies are still in the cache when used */
                for (int l = lines; l < have || (state == SHOW && rows < g_height);) {
                    const int e = l + 8 < have ? l + 8 : have;
                    field_calm(&calm, f, l, e);
                    picture_across(&s, f, l, e);
                    l = e;
                    const int r = state == SHOW && l >= have ? g_height : picture_ready(&s, f, rows, l);
                    if (r > rows) {
                        picture_down(&s, f, b->y, b->uv, b->stride, rows, r);
                        if (chase) screen_rows(b, rows, r);
                        if (follow) {
                            const double t = (double)now_us();
                            pthread_mutex_lock(&G.mu);
                            if (G.p.vsync > 0) {
                                const double w = pace_rows(&G.p, rows, t), all = t + w - (sent - (have - rows * f->h / g_height) * (f->h == 288 ? 64.0 : 63.5556));
                                if (chase) {
                                    if (w > pace_period(&G.p) - 2000) { G.tears++; missed = 1; }
                                    G.delay[all <= 0 ? 0 : all >= 64000 ? 64 : (int)((all + 500) / 1000)]++;
                                    G.n++; G.sum += all; if (all > G.max) G.max = all;
                                }
                            }
                            pthread_mutex_unlock(&G.mu);
                        }
                        rows = r;
                    }
                }
            } else { delayed = 1; continue; }
            lines = have;
            if (!g_status) busy += now_us() - t0;
        } while (state == GROWING);

        if (learn && b && state == SHOW && P.clear[i]) {
            pthread_mutex_lock(&G.mu);
            pace_end(&G.p);
            pthread_mutex_unlock(&G.mu);
        }
        int shown = chase && state == SHOW;
        uint64_t lat = 0;
        if (!chase && b) {
            if (state == SHOW) {
                shown = screen_push(b) == 0;
                if (!g_status && shown) lat = now_us() - f->t_us;
            } else screen_put_back(b);
        }
        pthread_mutex_lock(&P.mu);
        g_out.no_buffer += (unsigned)(!b && state == SHOW);
        g_out.recovered += (unsigned)(delayed && shown);
        if (shown) {
            if (missed) { g_out.missed++; g_out.missed_clear += (unsigned)P.clear[i]; }
            g_out.shown++; g_out.scale_us += busy; g_out.lat_sum += lat;
            if (lat > g_out.lat_max) g_out.lat_max = lat;
        }
        P.taken++;
        pthread_mutex_unlock(&P.mu);
    }
}

/* ---- decoding ---- */
static fm_cvbs_demod_t D;
static struct {
    field_t *f; unsigned slot; int lines;       /* the field being decoded; NULL: nobody wants it */
    parity_t parity;
    uint32_t hsync0;                            /* the decoder's line sync count when it began */
    unsigned jumps, steps;                      /* phase jumps in this field */
    unsigned fields, synced;
    uint64_t busy, lost; double sent;           /* sent: see P.sent */
} V;

/* Where the camera's fields begin, in the radio's samples: the decoder knows a line's begin to a fraction of one */
static struct { uint64_t samples; double at[2]; int have, done, pal; rate_t r; } K;

static void camera_rate(void) {
    if (K.done || D.cur_line < 30 || !D.hsync_locked) return;
    K.done = 1;
    const int pal = D.out_h == 288;
    const double line = RADIO_RATE / (pal ? 15625.0 : 15734.2657);
    if (pal != K.pal) {                 /* the camera was switched: nothing of the other standard fits */
        K.pal = pal; K.have = 0; K.r.n = 0;
        pthread_mutex_lock(&G.mu);
        pace_new(&G.p);
        G.p.set = 0;
        pthread_mutex_unlock(&G.mu);
    }
    const double at = (double)(K.samples - (uint64_t)D.ph_pend_n) - (D.vb_len - (double)D.line_start) - D.cur_line * line;
    if (K.have == 2) {
        const double d = at - K.at[0];
        if (fabs(d / ((pal ? 625 : 525) * line) - 1) < 0.005) rate_pair(&K.r, d);
    } else K.have++;
    K.at[0] = K.at[1]; K.at[1] = at;
    double field, warm;
    if (K.r.n % 8 || !rate_now(&K.r, &field, &warm)) return;
    pthread_mutex_lock(&G.mu);
    G.p.field = field * 1e6 / RADIO_RATE;
    G.p.warm = warm;
    pthread_mutex_unlock(&G.mu);
}

static void field_begin(void) {
    K.done = 0;
    /* a new field phase (the decoder's flywheel locked onto one): the votes of the old one say nothing */
    static int v_locked;
    if (D.v_locked && !v_locked) memset(&V.parity, 0, sizeof V.parity);
    v_locked = D.v_locked;
    const int lower = parity_next(&V.parity, D.vs_frac);
    V.hsync0 = D.hsync_count; V.lines = 0; V.f = NULL;
    pthread_mutex_lock(&P.mu);
    if (P.begun - P.taken < FIELDS) {
        V.slot = P.begun % FIELDS;
        V.f = &P.f[V.slot];
        V.f->h = D.out_h == 288 ? 288 : 240;
        V.f->lower = lower;
        P.lines[V.slot] = 0; P.state[V.slot] = GROWING;
        P.begun++;
        pthread_cond_signal(&P.cv);
    } else g_out.late++;
    pthread_mutex_unlock(&P.mu);
}

static void field_grow(int lines) {
    if (!V.f) return;
    if (lines > V.f->h) lines = V.f->h;
    if (lines <= V.lines) return;
    const size_t n = (size_t)(lines - V.lines);
    memcpy(V.f->y[V.lines], D.out_y[V.lines], n * FIELD_W);
    for (int p = 0; p < 2; p++) memcpy(V.f->c[p][V.lines], D.out_c[p][V.lines], n * FIELD_W / 2);
    memcpy(V.f->noise + V.lines, D.line_noise + V.lines, (size_t)(lines - V.lines));
    V.lines = lines;
    pthread_mutex_lock(&P.mu);
    P.lines[V.slot] = lines; P.sent[V.slot] = V.sent;
    pthread_cond_signal(&P.cv);
    pthread_mutex_unlock(&P.mu);
}

/* Fields with and without a clear picture in a row, for the offset's measurement: what it finds in noise is
 * nonsense, and written to the radio it would keep the picture from coming back. */
#define SURE_AFTER   8                  /* fields */
#define FORGET_AFTER 45
#define GONE_AFTER   180                /* 3 s: the picture that comes next is a new one (pace_new) */
static int g_good, g_bad, g_chase = 1;
static uint64_t g_kept;                 /* the decoder's lines at the last field's end, those on time at bit 32; atomic, for the HUD */
static unsigned g_fields, g_synced;     /* since the start */

static uint64_t g_jumps, g_steps;       /* since the start, as g_fields */
static unsigned g_lines;

/* Every field is shown, however bad: a pilot gets out from behind an obstacle with what is left in the snow. */
static void field_end(uint64_t t_us) {
    V.fields++;
    const unsigned lines = D.hsync_count - V.hsync0;
    const int clear = lines > 200 && V.jumps * 100ull < V.steps * (uint64_t)NOISE_CLEAR;
    g_jumps += V.jumps; g_steps += V.steps; g_lines += lines;
    V.jumps = V.steps = 0;
    V.synced += (unsigned)clear;
    if (!clear || !K.done) K.have = 0;
    if (g_bad == GONE_AFTER) {
        K.r.n = 0;
        pthread_mutex_lock(&G.mu);
        pace_new(&G.p);
        pthread_mutex_unlock(&G.mu);
    }
    __atomic_store_n(&g_bad, clear ? 0 : g_bad + 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_good, clear ? g_good + 1 : 0, __ATOMIC_RELAXED);
    __atomic_store_n(&g_fields, g_fields + 1, __ATOMIC_RELAXED);
    __atomic_store_n(&g_synced, g_synced + (unsigned)clear, __ATOMIC_RELAXED);
    __atomic_store_n(&g_kept, (uint64_t)D.hsync_on_time << 32 | D.line_ctr, __ATOMIC_RELAXED);
    __atomic_store_n(&g_learn, g_good >= 10 || (g_learn && g_bad < 30), __ATOMIC_RELAXED);
    if (V.f) {
        field_grow(V.f->h);
        V.f->t_us = t_us;
    }
    pthread_mutex_lock(&P.mu);
    if (V.f) { P.state[V.slot] = SHOW; P.clear[V.slot] = clear; }
    pthread_cond_signal(&P.cv);
    pthread_mutex_unlock(&P.mu);
    V.f = NULL;
}

/* ---- radio → decoder: a frame at a time ---- */
static FILE *g_file;                    /* a recording instead of the radio */
static float g_antnow[4];               /* smoothed over 70 ms for the HUD, atomic */
#define BLOCKS 128u
typedef struct {
    uint64_t t_us; double ideal;
    uint32_t lost, epoch, pos, run;
    int n, ant, gain, led;
    unsigned jumps, prefix;
    union {
        uint8_t ph[OFFSET_BLOCK];
        cvbs_piece_t pieces[(OFFSET_BLOCK + CVBS_PIECE - 1) / CVBS_PIECE];
    };
} block_t;
static int g_click;                    /* the cleaner snapshots it once per frame */
static struct {
    pthread_mutex_t mu; pthread_cond_t ready, space;
    block_t b[BLOCKS];
    unsigned wr, rd, peak, skipped;
    uint64_t backlog_us;
    int end;                    /* 1: no more input, 2: it broke */
    int level, gain;            /* peak and gain of the same radio frame */
    unsigned pairs[2];          /* frames with one antenna, with several */
    double power[4];            /* all four combined: each antenna's power, summed over frames */
    uint64_t busy; double sum; unsigned count;          /* of offset_remove */
    unsigned ant[4], changes;                           /* blocks from each antenna; changes between them */
} C = { .mu = PTHREAD_MUTEX_INITIALIZER, .ready = PTHREAD_COND_INITIALIZER, .space = PTHREAD_COND_INITIALIZER };

/* C.mu held. Measure the buffered duration, not the number of USB transfers.
 * Keep the newest block and feed missing samples through the normal sync gap path. */
static void check_backlog(void) {
    if (C.wr - C.rd < 2) return;
    const uint64_t newest = C.b[(C.wr - 1) % BLOCKS].t_us;
    const uint64_t oldest = C.b[C.rd % BLOCKS].t_us;
    if (newest <= oldest) return;
    const uint64_t span = newest - oldest;
    if (span > C.backlog_us) C.backlog_us = span;
    const uint64_t budget = TG_PLAYBACK_BACKLOG_MS * 1000u;
    if (!g_low_latency || span <= budget) return;
    /* Hysteresis keeps a brief overrun from introducing a gap every block. */
    uint64_t lost = 0;
    while (C.wr - C.rd > 1) {
        const block_t *b = &C.b[C.rd % BLOCKS];
        if (b->t_us >= newest - budget / 2) break;
        lost += b->lost + (uint64_t)b->n;
        C.skipped++;
        queue_consume(C.wr, &C.rd, BLOCKS, &C.space);
    }
    block_t *next = &C.b[C.rd % BLOCKS];
    lost += next->lost;
    next->lost = lost > UINT32_MAX ? UINT32_MAX : (uint32_t)lost;
}

static struct { uint32_t min, max, n; uint64_t sum; } g_level;     /* the frames' peak, full scale 2047 */
/* The last frame's for the HUD, in one atomic word: peak, gain + 128 at bit 16, the antennas in it at bit 24, the
 * headband's in place of A2 and A3 at bit 28. No lock: the
 * HUD's thread is last in line for a core, and while it held one the radio's frames would wait for it. */
static uint32_t g_heard;

/* No picture for a while: what was learnt of the offset may be noise */
static void offset_doubt(void) {
    if (!g_file && __atomic_load_n(&g_bad, __ATOMIC_RELAXED) >= FORGET_AFTER) for (int a = 0; a < 4; a++) offset_forget(a);
}

/* From the first block at a new gain on (radio_frame_t.gain_epoch) the offsets are learnt again. Only the cleaner uses it. */
static uint32_t g_epoch;
static int g_gain, g_auto = 1;

/* Only the cleaner touches this discriminator history. No table init or
 * framebuffer access. The decoder owns sync, colour history and field order. */
static void prepare(block_t *b, const uint8_t *ph) {
    static fm_cvbs_demod_t front;
    if (b->lost) front.ph_pend_n = front.spk_have = front.imp_e = 0;
    front.despike = __atomic_load_n(&g_click, __ATOMIC_RELAXED);
    b->prefix = (unsigned)front.ph_pend_n;
    b->jumps = noise_steps(ph, b->n);
    for (unsigned at = 0; at < (unsigned)b->n; at += CVBS_PIECE) {
        const unsigned left = (unsigned)b->n - at;
        fm_cvbs_prepare(&front, ph + at, left < CVBS_PIECE ? left : CVBS_PIECE, &b->pieces[at / CVBS_PIECE]);
    }
}

static void block_done(block_t *b, uint8_t *ph, const radio_frame_t *r, int pair, const float *power) {
    /* The radio's own small steps hardly move the offset (0.5 to 3.5 % over 40 dB, 2026-12-12), and learning it again at each
     * of them would leave it unsettled */
    static int at;
    if (b->epoch != g_epoch && (!b->led || abs(b->gain - at) >= 6)) { at = b->gain; offset_regain(); }
    g_epoch = b->epoch;
    const uint64_t t0 = g_status ? 0 : now_us();
    float d[2];
    const int sure = g_file || __atomic_load_n(&g_good, __ATOMIC_RELAXED) >= SURE_AFTER;
    static antenna_join_t join;
    const int change = b->ant != join.ant;
    offset_remove(ph, b->n, b->ant, sure, d);
    offset_doubt();
    antenna_join(&join, ph, b->n, b->ant, !b->lost);
    if (g_low_latency) prepare(b, ph);
    b->t_us = r->t_us;
    /* Publish the frame's statistics with the block. Only the interactive
     * report needs per-block timings and level averages. */
    pthread_mutex_lock(&C.mu);
    C.level = r->u.h.peak; C.gain = hud_peak_gain(g_file != NULL, b->gain, g_gain);
    if (g_status) {
        if (power) for (int a = 0; a < 4; a++) C.power[a] += power[a];
        if (pair >= 0) C.pairs[pair]++;
    } else {
        const uint32_t pk = r->u.h.peak;
        if (!g_level.n || pk < g_level.min) g_level.min = pk;
        if (pk > g_level.max) g_level.max = pk;
        g_level.sum += pk; g_level.n++;
        C.busy += now_us() - t0; C.sum += (double)(d[0] * d[0] + d[1] * d[1]);
        C.count++; C.ant[b->ant]++; C.changes += (unsigned)change;
    }
    queue_publish(&C.wr, C.rd, &C.peak, &C.ready);
    while (C.wr - C.rd >= BLOCKS && !C.end) pthread_cond_wait(&C.space, &C.mu);
    pthread_mutex_unlock(&C.mu);
}

/* The four antennas' bias in quarters: -0.47 per part from the dump's >> 4, -0.72 at 20 MHz with the hook's averaging
 * of two records (both round down; measured on recordings 2026-12-10) */
static int g_mrc4_dc;
static int g_lowpass;                   /* settings' channel_filter, atomic: read by the cleaner */

static uint32_t g_flags;                /* the stream's, IQP_F_* */

/* the frames' peak (full scale 2047) less the gain it was taken at: not an RSSI */
static int signal_db(int peak, int gain) {
    return (int)lrint(20 * log10((peak < 1 ? 1 : peak) / 2047.0)) - gain - 30;
}

/* A frame's four antenna powers, for radio.log and the HUD; `frames` in about 70 ms */
static void four_heard(const float p[4], int frames) {
    for (int a = 0; a < 4; a++) { float f = g_antnow[a] + (p[a] - g_antnow[a]) / (float)frames; __atomic_store(&g_antnow[a], &f, __ATOMIC_RELAXED); }
}

/* The radio's looks at the headband's antennas, for radio.log: how many, how many of them found the headband's in use, the
 * changes, and what they brought: the sum of the four receivers against the same with the fold-out antennas, in dB */
#define WEAK_DB (-75)
typedef struct { unsigned looks[HB_SIDES], on[HB_SIDES], changes, weak; double db, weak_db; } looks_t;
static looks_t g_looks;                 /* under C.mu */
/* The sum with the antenna in use over the sum with the other one, from hb_gain's 1 / 128 */
static double headband_db(int gain) { return gain > 0 ? 10 * log10(1 - gain / 128.0) : -10 * log10(1 + gain / 128.0); }
static void headband_heard(uint32_t run, const hb_report_t *r, int signal) {
    static uint8_t was[HB_SIDES]; static uint32_t was_run;
    if (run != was_run) { was_run = run; memset(was, 0, sizeof was); }
    const int s = r->side, changed = (r->on[0] != was[0]) + (r->on[1] != was[1]);
    const double db = r->looked && r->used ? headband_db(r->gain) : 0;
    was[0] = r->on[0]; was[1] = r->on[1];
    if (!r->looked && !changed) return;
    pthread_mutex_lock(&C.mu);
    g_looks.changes += (unsigned)changed;
    if (r->looked) {
        g_looks.looks[s]++; g_looks.on[s] += r->used; g_looks.db += db;
        if (signal < WEAK_DB) { g_looks.weak++; g_looks.weak_db += db; }
    }
    pthread_mutex_unlock(&C.mu);
}

/* A frame is a block: waiting for more would only add delay */
static void clean(const radio_frame_t *r) {
    static uint8_t iq44[256];
    static uint32_t lost;
    lost += r->u.h.lost;
    if (!r->u.h.n) return;
    const uint8_t *src = r->u.bytes + sizeof r->u.h;
    block_t *b = &C.b[C.wr % BLOCKS];
    static uint8_t scratch[OFFSET_BLOCK];
    uint8_t *ph = g_low_latency ? scratch : b->ph;
    b->n = r->u.h.n; b->ant = (int)IQP_FMT_ANT(r->u.h.fmt); b->lost = lost; b->epoch = r->gain_epoch; b->ideal = skew_ideal(&g_skew);
    b->gain = r->gain; b->led = r->led; b->pos = r->pos; b->run = r->run;
    lost = 0;
    float now[4];
    const float *power = NULL;
    int combined = -1;
    if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ44) {
        if (!iq44[0]) iqp_build_iq44_lut(iq44);
        for (int i = 0; i < b->n; i++) ph[i] = iq44[src[i]];
    } else if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ8X4) {
        static mrc4_t m; static uint8_t lut[IQP_LUT_SIZE]; static int built;
        static iqlp_t lp; static int lp_on;
        if (!built) { iqp_build_phase_lut(lut); built = 1; }
        m.dc = __atomic_load_n(&g_mrc4_dc, __ATOMIC_RELAXED);
        const int lp_want = __atomic_load_n(&g_lowpass, __ATOMIC_RELAXED);
        if (lp_want != lp_on || b->lost) { iqlp_reset(&lp); lp_on = lp_want; }   /* no history across a gap */
        if (lp_on && b->n <= IQLP_MAX) {
            mrc4_iq(&m, (const int8_t *)src, b->n, iqlp_i(&lp), iqlp_q(&lp));
            iqlp_phase(&lp, b->n, lut, ph);
        } else mrc4_phase(&m, (const int8_t *)src, b->n, lut, ph);
        power = m.p;
        combined = 1;
        four_heard(m.p, 256);
    } else if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_PH8X2) {
        static pair_t pair; static uint8_t lut[IQP_LUT_SIZE]; static int built;
        if (!built) { iqp_build_phase_lut(lut); built = 1; }
        pair_phase(&pair, src, b->n, b->ant, lut, ph);
        combined = (src[2] & IQP_PH8X2_PAIR) != 0;
    } else if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ8_MRC4) {
        static uint8_t lut[IQP_LUT_SIZE]; static int built;
        static iqlp_t lp; static int lp_on;
        if (!built) { iqp_build_phase_lut(lut); built = 1; }
        const int lp_want = __atomic_load_n(&g_lowpass, __ATOMIC_RELAXED);
        if (lp_want != lp_on || b->lost) { iqlp_reset(&lp); lp_on = lp_want; }
        uint32_t p[4];
        memcpy(p, src, sizeof p);
        if (b->n > IQLP_MAX) b->n = IQLP_MAX;       /* no frame is longer */
        iqlp_load8(&lp, (const int8_t *)src + IQP_IQ8_MRC4_PRELUDE, b->n, (int)(IQP_IQ8_MRC4_UP(p[0]) & 3u));
        if (lp_on) iqlp_phase(&lp, b->n, lut, ph);
        else iqlp_bare(&lp, b->n, lut, ph);
        for (int a = 0; a < 4; a++) now[a] = (float)IQP_IQ8_MRC4_POWER(p[a]);
        four_heard(now, 128);
        const hb_report_t hb = hb_report(p[1], p[2]);
        headband_heard(r->run, &hb, signal_db(r->u.h.peak, r->gain));
        power = now;
        combined = 1;
    } else memcpy(ph, src, (size_t)b->n);
    block_done(b, ph, r, combined, power);
}

/* A field has ended: the radio hears where line 0 of the new one was, for its looks at the headband's antennas.
 * `end`: the stream position after the last sample the decoder has */
#define LOST_AFTER 60                   /* fields without a picture: nothing to spoil */
static void fields_tell(const block_t *b, uint32_t end) {
    if (g_file) return;
    static int unknown;                 /* fields in a row */
    int32_t ago = 0;
    float period;
    uint32_t len16 = HB_NONE;
    if (fm_cvbs_field(&D, &ago, &period)) { len16 = (uint32_t)lrintf(period / 16.0f); unknown = 0; }
    else if (!D.flywheel) len16 = HB_HOME;
    else if (g_bad >= LOST_AFTER) { len16 = HB_FREE; unknown = 0; }
    else if (++unknown >= LOST_AFTER) len16 = HB_HOME;     /* a picture, but the flywheel does not lock onto it */
    radio_fields(b->run, end - (uint32_t)ago, len16);
}

static void decode(const block_t *b) {
    const uint64_t t0 = g_status ? 0 : now_us();
    V.jumps += g_low_latency ? b->jumps : noise_steps(b->ph, b->n);
    V.steps += (unsigned)b->n;
    V.lost += b->lost;
    K.samples += b->lost;
    /* A retained piece can start with samples held over from the skipped
     * block. Their time is already in K.samples and will be decoded below. */
    const unsigned prefix = g_low_latency ? b->prefix : 0;
    const int gone = b->lost > prefix ? fm_cvbs_skip(&D, b->lost - prefix) : 0;
    if (gone > 1) V.parity.n += (unsigned)(gone - 1);  /* parity_next tells the fields apart by counting them */
    if (gone > 0) { field_end(b->t_us); field_begin(); }
    /* Pieces shorter than the vertical blanking (20 lines): when one ends a field, the decoder has
     * not started to draw the next one over it. */
    for (unsigned n = (unsigned)b->n, k, i = 0; n; n -= k, i++) {
        k = n < CVBS_PIECE ? n : CVBS_PIECE;
        const int ends = g_low_latency ? fm_cvbs_finish(&D, &b->pieces[i])
                                       : fm_cvbs_process_phase8(&D, b->ph + i * CVBS_PIECE, k);
        V.sent = b->ideal - (n - k + (unsigned)D.ph_pend_n + D.vb_len - (double)D.line_start) * 1e6 / RADIO_RATE;
        if (ends) { field_end(b->t_us); field_begin(); fields_tell(b, b->pos + (unsigned)b->n - (n - k)); }
        else field_grow(D.cur_line - (D.out_h == 288 ? 23 : 20));
        K.samples += k;
        camera_rate();
    }
    if (!g_status) V.busy += now_us() - t0;
}

/* ---- */
static void level_report(void);
static void report(double s) {
    level_report();
    pthread_mutex_lock(&G.mu);
    if (G.n) printf("line to panel %.1f ms (max %.1f), ahead %.1f ms, missed %.1f%%, panel %dx%d, field %.3f us, skew %.1f ppm, set %u times | ", G.sum / G.n / 1e3, G.max / 1e3, G.p.ahead / 1e3,
                    100.0 * G.tears / G.n, G.p.h, G.p.v, G.p.field, G.p.skew * 1e6, G.sets);
    G.n = G.tears = 0; G.sum = G.max = 0;
    pthread_mutex_unlock(&G.mu);
    static unsigned f0, y0; static uint64_t b0, lost0;
    const output_t out = output_take();
    radio_stats_t r; screen_stats_t d;
    radio_stats(&r, 0); screen_stats(&d);
    const unsigned f = V.fields - f0, sh = out.shown;
    printf("%.1f fields/s (%u%% synced) %s%s, shown %.1f/s, after the last line %.1f ms (max %.1f), decode %.1f ms, scale %.1f ms"
           " | lost %.2f%%, ring overruns %u, restarts %u | no buffer %u, late %u, display skipped %u, errors %u\n",
           f / s, f ? (V.synced - y0) * 100 / f : 0, D.detected_std == CVBS_STD_PAL ? "PAL" : "NTSC",
           D.color_locked ? " colour" : "", sh / s, sh ? out.lat_sum / 1e3 / sh : 0, out.lat_max / 1e3,
           f ? (V.busy - b0) / 1e3 / f : 0, sh ? out.scale_us / 1e3 / sh : 0,
           (V.lost - lost0) * 100.0 / (RADIO_RATE * s), r.overruns, r.restarts, out.no_buffer, out.late, d.dropped, d.errors);
    fflush(stdout);
    f0 = V.fields; y0 = V.synced; b0 = V.busy; lost0 = V.lost;
}

#define GAIN_FAST_START 20              /* dB: a window with the external amplifiers on, which the radio can follow the level in */
#define LED_AGAIN (GAIN_RATE / 20)      /* 50 ms: once it has followed it, its stopping means that a chip did not answer */
#define LED_AFTER (GAIN_RATE / 2)       /* samples, 0.5 s: what the radio may take to find a window it can follow the level in */
static void flight_log(int slot, const char *f, ...) __attribute__((format(printf, 2, 3)));
static void gain_follow(const radio_frame_t *r) {
    const struct iqp_frame_hdr *h = &r->u.h;
    static int waited;
    if (r->led) {
        g_gain = r->gain;
        waited = LED_AFTER - LED_AGAIN;
        return;
    }
    if ((g_flags & IQP_F_FAST_GAIN) && waited <= LED_AFTER) {
        if ((waited += h->n) <= LED_AFTER) return;
        /* From here on gain.h. The radio's range is wider, and its registers are not what the window set */
        const uint8_t fm = h->fmt & IQP_FMT_MASK;
        const int max = (fm == IQP_FMT_IQ8X4 || fm == IQP_FMT_IQ8_MRC4) ? GAIN_MAX8 : GAIN_MAX;
        g_gain = g_gain < GAIN_MIN ? GAIN_MIN : g_gain > max ? max : g_gain;
        radio_gain_again(g_gain);
        flight_log(LATER_GAIN, "the radio does not follow the level, the goggles do");
        return;
    }
    static gain_t k; static int begun;
    const uint8_t fm = h->fmt & IQP_FMT_MASK;
    const int step = (fm == IQP_FMT_IQ8X4 || fm == IQP_FMT_IQ8_MRC4) ? 16 : 1;
    if (begun != step) { begun = step; gain_init_step(&k, step); }
    const int g = gain_frame(&k, h->n, h->peak, g_gain);
    if (g != g_gain) radio_gain(g_gain = g);
}

static void level_report(void) {
    pthread_mutex_lock(&C.mu);
    if (g_level.n) printf("level %u..%u, mean %u, gain %d | ", g_level.min, g_level.max, (unsigned)(g_level.sum / g_level.n), C.gain);
    memset(&g_level, 0, sizeof g_level);
    if (C.count) printf("offset %.1f%% (%.2f ms per ms) | ", 100 * sqrt(C.sum / C.count), C.busy / 1e3 / C.count);
    if (C.count) printf("antennas %u/%u/%u/%u%%, %u changes | ", C.ant[0] * 100 / C.count, C.ant[1] * 100 / C.count, C.ant[2] * 100 / C.count, C.ant[3] * 100 / C.count, C.changes);
    C.busy = 0; C.sum = 0; C.count = 0; C.changes = 0; memset(C.ant, 0, sizeof C.ant);
    pthread_mutex_unlock(&C.mu);
}

/* A recorded stream (header + samples per frame) at its own pace, over and over */
static int replay(FILE *fp, radio_frame_t *r) {
    size_t got = fread(&r->u.h, 1, sizeof r->u.h, fp);
    if (!got && feof(fp)) {
        rewind(fp);
        got = fread(&r->u.h, 1, sizeof r->u.h, fp);
    }
    if (got != sizeof r->u.h || r->u.h.magic != IQP_MAGIC) return -1;
    const unsigned bytes = radio_frame_bytes(r->u.h.fmt, r->u.h.n);
    if (!bytes) return -1;
    const size_t payload = bytes - sizeof r->u.h;
    if (fread(r->u.bytes + sizeof r->u.h, 1, payload, fp) != payload) return -1;
    static uint64_t start, samples;
    if (!start) start = now_us();
    samples += r->u.h.n + r->u.h.lost;
    const uint64_t due = start + samples * 1000000u / RADIO_RATE;
    for (uint64_t t; (t = now_us()) < due;) usleep((useconds_t)(due - t));
    r->t_us = now_us();
    return 0;
}

static uint32_t heard(const radio_frame_t *r) {
    const struct iqp_frame_hdr *h = &r->u.h;
    const uint8_t *pl = r->u.bytes + sizeof *h;
    const uint32_t fmt = h->fmt & IQP_FMT_MASK;
    uint32_t ants = 1u << IQP_FMT_ANT(h->fmt);
    if (fmt == IQP_FMT_IQ8_MRC4) {
        uint32_t p[3];
        memcpy(p, pl, sizeof p);
        const hb_report_t hb = hb_report(p[1], p[2]);
        ants |= (uint32_t)(hb.on[0] | hb.on[1] << 1) << 4;
    }
    if (fmt == IQP_FMT_IQ8X4 || fmt == IQP_FMT_IQ8_MRC4) ants |= 15u;
    else if (fmt == IQP_FMT_PH8X2 && (pl[2] & IQP_PH8X2_PAIR)) ants |= 1u << (pl[0] & 3u);
    return h->peak | (uint32_t)(hud_peak_gain(g_file != NULL, r->gain, g_gain) + 128) << 16 | ants << 24;
}

static void *cleaner(void *arg) {
    (void)arg;
    static radio_frame_t rec;
    first_in_line(6);
    int end = 0;
    while (!end && !__atomic_load_n(&C.end, __ATOMIC_RELAXED)) {
        radio_frame_t *r = g_file ? (replay(g_file, &rec) == 0 ? &rec : NULL) : radio_next(500);
        if (!r) {
            radio_stats_t st; radio_stats(&st, 0);
            if (g_file || st.failed) end = 2;
            continue;
        }
        if (r->u.h.n) __atomic_store_n(&g_heard, heard(r), __ATOMIC_RELAXED);
        clock_frame(r);
        if (!g_file && g_auto) gain_follow(r);
        clean(r);
        if (!g_file) radio_done();
    }
    pthread_mutex_lock(&C.mu);
    if (!C.end) __atomic_store_n(&C.end, end, __ATOMIC_RELAXED);
    pthread_cond_signal(&C.ready);
    pthread_mutex_unlock(&C.mu);
    return NULL;
}

/* While the screen is not free yet: for the service, we are alive, and it is still "starting" */
static int still_wanted(void) {
    if (g_status) utimensat(AT_FDCWD, g_status, NULL, 0);
    return !g_exit;
}

static int g_video = 1;                 /* status()'s verdict; atomic */

/* For the HUD's thread, every 200 ms: the lines on time of the last second. Not the fields status() calls clear: a
 * transmitter that deviates far measures as noise with a clean picture */
static void hud_sample(hud_in_t *in) {
    static hud_lines_t lines;
    const uint32_t w = __atomic_load_n(&g_heard, __ATOMIC_RELAXED);
    in->ants = w >> 24 & 15u;
    in->headband = w >> 28 & 3u;
    for (int a = 0; a < 4; a++) __atomic_load(&g_antnow[a], &in->power[a], __ATOMIC_RELAXED);
    in->video = w ? __atomic_load_n(&g_video, __ATOMIC_RELAXED) : 0;
    in->sync = hud_lines(&lines, __atomic_load_n(&g_kept, __ATOMIC_RELAXED));
    in->signal_db = w ? signal_db((int)(w & 0xffffu), (int)(w >> 16 & 255u) - 128) : 0;
    in->four = in->ants == 0x0fu;                   /* IQ8X4 carries all four */
    in->channel = g_name;
    in->bars_beside = g_width < TG_SCREEN_W;         /* black bars beside a 4:3 picture */
}

/* Include a compact sample in the existing status write. The standalone web
 * panel can read a file, but cannot tail the multi-megabyte radio log. */
static char web_perf[96];

static void status(int mhz) {
    static unsigned fields, synced, lines, on_time, line_ctr;
    static video_t v = VIDEO_INIT;
    static uint64_t jumps, steps;
    char t[320];
    pthread_mutex_lock(&C.mu);
    const int peak = C.level, gain = C.gain;
    pthread_mutex_unlock(&C.mu);
    const unsigned n = g_fields - fields, ok = g_synced - synced;
    fields = g_fields; synced = g_synced;
    const uint64_t s = g_steps - steps;
    const unsigned pct = s ? (unsigned)((g_jumps - jumps) * 100 / s) : 0, l = n ? (g_lines - lines) / n : 0;
    const unsigned all = D.line_ctr - line_ctr, kept = all ? (D.hsync_on_time - on_time) * 100 / all : 0;
    jumps = g_jumps; steps = g_steps; lines = g_lines; line_ctr = D.line_ctr; on_time = D.hsync_on_time;
    const video_second_t sec = { .fields = n, .clear = ok, .noise = pct, .syncs = l, .on_time = kept };
    const int locking = g_fields < 60, video = video_next(&v, &sec, locking), link = video_link(&sec, locking);
    const int battery = hud_battery_known();
    __atomic_store_n(&g_video, video, __ATOMIC_RELAXED);
    snprintf(t, sizeof t, "state=viewing\nlink=%d\nvideo=%d\nnoise=%u\nsync=%u\nlines=%u\nsignal_db=%d\nchannel=%s\nfreq_mhz=%d\nstandard=%s\nhud_battery=%d\n%s",
             link, video, pct, n ? 100 * ok / n : 0, kept, signal_db(peak, gain), g_name, mhz,
             D.out_h == 288 ? "PAL" : "NTSC", battery, web_perf);
    /* It is on flash: at once when something changed, else every 3 s (the service waits 6) */
    static int was = -1, same;
    const int now = link | video << 1 | (D.out_h == 288) << 2 | battery << 3;
    if (g_fields >= 60 && now == was && ++same < 3) return;
    if (later(LATER_STATUS, g_status, t)) { was = now; same = 0; }
}

static void beside_status(char *out, size_t n, const char *name) {
    const char *e = g_status ? strrchr(g_status, '/') : NULL;
    snprintf(out, n, "%.*s%s", (int)(e ? e + 1 - g_status : 0), g_status ? g_status : "", name);
}

/* What a flight looked like, for reading afterwards (service.log is emptied when it grows): every 10 s the picture and
 * the radio's numbers, and every break of the stream as it happens. Wall time, so that it lines up with the flight.
 * Written by later.h's thread; a line that comes while the one before is still being written is dropped. */
static void flight_log(int slot, const char *f, ...) {
    char path[300], line[sizeof g_later.f[0].text];
    if (!g_status) return;
    beside_status(path, sizeof path, "radio.log");
    const time_t t = time(NULL);
    struct tm tm;
    localtime_r(&t, &tm);
    int n = snprintf(line, sizeof line, "%04d-%02d-%02d %02d:%02d:%02d ", tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour, tm.tm_min, tm.tm_sec);
    va_list a;
    va_start(a, f);
    vsnprintf(line + n, sizeof line - n - 1, f, a);
    va_end(a);
    n = (int)strlen(line);
    line[n] = '\n';
    line[n + 1] = 0;
    later_to(slot, path, line, 1);
}

/* The settings file, read again every second on later.h's thread: the picture's threads do not wait for flash */
static analog_settings_t g_set_next;
static int g_set_read;                  /* atomic: g_set_next holds a reading not taken yet */
static void settings_fetch(void) {
    if (__atomic_load_n(&g_set_read, __ATOMIC_ACQUIRE)) return;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &g_set_next);
    __atomic_store_n(&g_set_read, 1, __ATOMIC_RELEASE);
}

/* Sample clocks only at report time; these are CPU times, not wall time in the DSP stages. */
static int64_t cpu_us(clockid_t clock) {
    struct timespec ts;
    if (clock_gettime(clock, &ts) != 0) return -1;
    return (int64_t)ts.tv_sec * 1000000 + ts.tv_nsec / 1000;
}

static int delay_percentile(const unsigned *bins, unsigned rows, unsigned pct) {
    if (!rows) return -1;
    unsigned rank = (rows * pct + 99) / 100;
    for (int i = 0; i <= 64; i++) {
        if (bins[i] >= rank) return i;
        rank -= bins[i];
    }
    return -1;
}

static void profile_report(uint64_t t, uint64_t start, double s, const radio_stats_t *r, const radio_stats_t *old,
                           unsigned depth, unsigned peak, double span_ms, unsigned skipped, int loss) {
    static int64_t process0 = -1, decode0 = -1;
    const int64_t process = cpu_us(CLOCK_PROCESS_CPUTIME_ID), decode = cpu_us(CLOCK_THREAD_CPUTIME_ID);
    const double process_pct = process >= process0 && process0 >= 0 && s > 0 ? (process - process0) / (10000.0 * s) : -1;
    const double decode_pct = decode >= decode0 && decode0 >= 0 && s > 0 ? (decode - decode0) / (10000.0 * s) : -1;
    process0 = process; decode0 = decode;
    if (s <= 0) return;
    pthread_mutex_lock(&G.mu);
    const unsigned rows = G.n, misses = G.tears;
    unsigned bins[65];
    memcpy(bins, G.delay, sizeof bins);
    memset(G.delay, 0, sizeof bins);
    const double mean = rows ? G.sum / rows / 1000.0 : -1, max = rows ? G.max / 1000.0 : -1;
    G.n = G.tears = 0; G.sum = G.max = 0;
    pthread_mutex_unlock(&G.mu);
    const output_t out = output_take();
    snprintf(web_perf, sizeof web_perf, "perf=%llu,%.1f,%.3f,%d,%d,%d\n",
             (unsigned long long)t, process_pct, mean, out.no_buffer || out.late,
             misses || out.missed, loss || r->ring_lost != old->ring_lost);
    flight_log(LATER_PROFILE, "perf t=%.0f window=%.3f process_cpu_pct=%.1f decoder_cpu_pct=%.1f "
               "usb_frame_MiB_s=%.2f radio_queue=%u radio_peak=%u radio_overruns=%u decoder_queue=%u decoder_peak=%u "
               "shown_fields=%u late_fields=%u no_buffer=%u recovered_fields=%u "
               "line_panel_mean_ms=%.3f line_panel_max_ms=%.3f line_groups=%u missed_groups=%u "
               "missed_fields=%u missed_clear_fields=%u line_panel_p50_ms=%d line_panel_p95_ms=%d line_panel_p99_ms=%d "
               "backlog_max_ms=%.3f skipped_blocks=%u low_latency=%d",
               (t - start) / 1e6, s, process_pct, decode_pct, (r->frame_bytes - old->frame_bytes) / (s * 1048576.0),
               r->queue_depth, r->queue_peak, r->overruns - old->overruns, depth, peak,
               out.shown, out.late, out.no_buffer, out.recovered, mean, max, rows, misses, out.missed, out.missed_clear,
               delay_percentile(bins, rows, 50), delay_percentile(bins, rows, 95), delay_percentile(bins, rows, 99),
               span_ms, skipped, g_low_latency);
}

static void flight_report(int mhz, uint64_t t, uint64_t start) {
    static uint64_t last, lost0, jumps0, steps0;
    static unsigned fields0, synced0;
    static radio_stats_t r0;
    static uint32_t seen_restarts;
    static int seen_failed;
    const int due = !last || t - last >= 10000000u;
    radio_stats_t r;
    radio_stats(&r, due);
    if (r.restarts != seen_restarts || r.failed != seen_failed)
        flight_log(LATER_STREAM, "stream broke after %u ms without the radio's reports%s", r.silent_ms, r.failed ? ", given up" : ", starting it again");
    seen_restarts = r.restarts; seen_failed = r.failed;
    if (!due) return;
    if (!last) {
        last = t; r0 = r;
        profile_report(t, start, 0, &r, &r0, 0, 0, 0, 0, 0);
        return;
    }
    const double s = (t - last) / 1e6, rate = RADIO_RATE * s;
    const unsigned f = V.fields - fields0;
    double ap[4], at = 0;
    pthread_mutex_lock(&C.mu);
    const int pk = C.level, gain = C.gain;
    const unsigned depth = C.wr - C.rd, peak = C.peak;
    const double span_ms = C.backlog_us / 1000.0;
    const unsigned skipped = C.skipped;
    C.peak = depth; C.skipped = 0; C.backlog_us = 0;
    const unsigned one = C.pairs[0], two = C.pairs[1];
    C.pairs[0] = C.pairs[1] = 0;
    for (int a = 0; a < 4; a++) { ap[a] = C.power[a]; at += ap[a]; C.power[a] = 0; }
    const looks_t lk = g_looks;
    memset(&g_looks, 0, sizeof g_looks);
    pthread_mutex_unlock(&C.mu);
    char share[160] = "";
    if (at > 0) snprintf(share, sizeof share, " | antennas %.0f/%.0f/%.0f/%.0f %%", ap[0] * 100 / at, ap[1] * 100 / at, ap[2] * 100 / at, ap[3] * 100 / at);
    const unsigned looks = lk.looks[0] + lk.looks[1];
    if (looks) {
        const size_t k = strlen(share);
        snprintf(share + k, sizeof share - k, " | headband %u/%u %%, %.0f looks/s, %u changes, %+.1f dB",
                 lk.on[0] * 100 / (lk.looks[0] ? lk.looks[0] : 1), lk.on[1] * 100 / (lk.looks[1] ? lk.looks[1] : 1), looks / s, lk.changes,
                 lk.db / looks * HB_SIDES);
        const size_t w = strlen(share);
        if (lk.weak) snprintf(share + w, sizeof share - w, " (%+.1f in %u%% under %d dB)", lk.weak_db / lk.weak * HB_SIDES, lk.weak * 100 / looks, WEAK_DB);
    }
    flight_log(LATER_FLIGHT, "t=%.0f %d MHz bw=%s fields/s=%.1f synced=%u%% noise=%.1f%% signal_db=%d gain=%d | lost: decoder %.2f%% ring %.2f%% "
               "pauses %u (%.0f ms) | gain changes %u, restarts %u | hook %.1f cycles/sample, usb %.1f | pairs %u%%%s",
               (t - start) / 1e6, mhz, (g_flags & IQP_F_BW(15)) == IQP_F_BW(5) ? "20" : "10", f / s, f ? (V.synced - synced0) * 100 / f : 0,
               g_steps - steps0 ? (g_jumps - jumps0) * 100.0 / (g_steps - steps0) : 0, signal_db(pk, gain), gain,
               (V.lost - lost0) * 100.0 / rate, (r.ring_lost - r0.ring_lost) * 100.0 / rate, r.pauses - r0.pauses, (r.paused - r0.paused) * 1000.0 / RADIO_RATE,
               r.gains - r0.gains, r.restarts - r0.restarts, r.packed - r0.packed ? (double)(r.pack_cycles - r0.pack_cycles) / (r.packed - r0.packed) : 0,
               r.packed - r0.packed ? (double)(r.usb_cycles - r0.usb_cycles) / (r.packed - r0.packed) : 0, one + two ? two * 100u / (one + two) : 0u, share);
    profile_report(t, start, s, &r, &r0, depth, peak, span_ms, skipped, V.lost != lost0);
    last = t; lost0 = V.lost; jumps0 = g_jumps; steps0 = g_steps; fields0 = V.fields; synced0 = V.synced; r0 = r;
}

int main(int argc, char **argv) {
    int mhz = 0, secs = 0, antennas = RADIO_ALL;
    uint32_t flags = RADIO_FLAGS;
    int fixed_flags = 0;
    analog_settings_t set;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &set);
    const char *file = NULL;
    struct sigaction sa = { .sa_handler = on_signal };
    sigaction(SIGINT, &sa, NULL); sigaction(SIGTERM, &sa, NULL); sigaction(SIGHUP, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    if (argc == 3 && !strcmp(argv[1], "serve")) return service(TG_PATH_ANALOG_DIR, "/proc/self/exe", argv[2], &g_exit);
    if (argc == 3 && !strcmp(argv[1], "load")) return radio_load(argv[2], &g_exit) < 0 ? (radio_stock(1), 1) : 0;
    if (argc == 2 && !strcmp(argv[1], "stock")) return gfsk_back(), radio_stock(1) < 0;
    if (argc >= 3 && !strcmp(argv[1], "scan")) {
        const int common = argc > 3 && !strcmp(argv[3], "common");
        if (argc > 4 && !strcmp(argv[4], "live")) {
            const uint64_t req_id = argc > 5 ? (uint64_t)strtoull(argv[5], NULL, 16) : 0;
            const int r = scan_live(argv[2], common, req_id, &g_exit);
            return r == -2 ? SCAN_DEAF : r == -3 ? SCAN_NO_IPC : r < 0;
        }
        const int r = scan(argv[2], common, &g_exit);
        return r == -2 ? SCAN_DEAF : r < 0;
    }
    for (int c; (c = getopt(argc, argv, "f:t:r:F:g:a:s:n:w")) != -1;) {
        if (c == 'f') mhz = atoi(optarg);
        else if (c == 't') secs = atoi(optarg);
        else if (c == 'r') file = optarg;
        else if (c == 'F') { flags = (uint32_t)strtoul(optarg, NULL, 0); fixed_flags = 1; }
        else if (c == 'g') { g_gain = atoi(optarg); g_auto = 0; }
        else if (c == 'a') antennas = atoi(optarg);
        else if (c == 's') g_status = optarg;
        else if (c == 'n') g_name = optarg;
        else if (c == 'w') g_chase = 0;         /* whole fields only */
        else mhz = 0, optind = argc;
    }
    if (!mhz == !file) {
        fprintf(stderr, "usage: %s -f MHz [-a antenna: 1, 2, 4, 8; 15 = the best] | -r recording   [-t seconds] [-g gain] [-F stream flags]\n"
                        "       %s load <hook> | stock        restart the radio with the hook or without\n"
                        "       %s scan <results> [common]\n"
                        "       %s serve <hook>               what the menu starts (service.c)\n", argv[0], argv[0], argv[0], argv[0]);
        return 2;
    }

    int rc = 1, scaling = 0, cleaning = 0, pacing = 0;
    pthread_t th, cl, pa;
    if (file && !(g_file = fopen(file, "rb"))) { perror(file); return 1; }
    if (!file && radio_open() < 0) return 1;
    const int fast = !file && g_auto && !fixed_flags;
    if (fast) g_gain = GAIN_FAST_START;
    if (!file) radio_gain(g_gain);
    if (!file && radio_tune(mhz) < 0) { fprintf(stderr, "radio: cannot tune to %d MHz\n", mhz); goto out; }
    g_low_latency = set.low_latency;
    g_width = set.shape == PIC_SHAPE_169 ? PIC_WIDE : set.shape == PIC_SHAPE_2X ? PIC_2X_W : PIC_W;
    g_height = set.shape == PIC_SHAPE_2X ? PIC_2X_H : PIC_H;
    picture_init(g_width, g_height);
    fm_cvbs_init(&D, RADIO_RATE, 1);
    settings_apply(&set, &D.despike, &D.steady_black, &g_calm, &g_lowpass, &D.flywheel, &g_hold_lost);
    g_click = D.despike;
    if (screen_open(g_width, g_height, still_wanted) < 0) goto out;
    show_black();
    int h, v;
    if (g_status) beside_status(g_clock, sizeof g_clock, "radio-clock");
    clock_read();
    pace_init(&G.p, skew_now(&g_skew));
    G.p.lock = g_chase && trim_open() == 0;
    pace_window(&G.p, ((TG_SCREEN_H - g_height) / 2) & ~1, g_height);
    if ((G.on = g_chase && screen_timing(&h, &v) == 0)) { G.p.h = h; G.p.v = v; }
    if (pthread_create(&pa, NULL, pacer, NULL) != 0) goto out;
    pacing = 1;
    if (pthread_create(&th, NULL, scaler, NULL) != 0) goto out;
    scaling = 1;
    if (later_start() < 0) goto out;
    if (!fixed_flags) {
        flags = (set.wide ? RADIO_FLAGS_20 : RADIO_FLAGS)
              | (set.combine == 2 ? IQP_F_FOUR : set.combine ? IQP_F_COMBINE : 0u)
              | (set.combine == 2 && set.cp_offload ? IQP_F_CP_OFFLOAD : 0u)
              | (fast ? IQP_F_FAST_GAIN : 0u);
    }
    __atomic_store_n(&g_mrc4_dc, (flags & IQP_F_BW(15)) == IQP_F_BW(5) ? 3 : 2, __ATOMIC_RELAXED);
    g_flags = flags;
    if (!file && g_status) hud_start(hud_sample, TG_PATH_CONFIG "/" SETTINGS_FILE);   /* before first_in_line: not real-time */
    if (!file && g_status)
        flight_log(LATER_FLIGHT, "picture starts: %s, %d MHz, %s MHz wide, gain %d, %s, antennas: %s%s", g_name, mhz,
                   (flags & IQP_F_BW(15)) == IQP_F_BW(5) ? "20" : "10", g_gain, shape_name(set.shape),
                   flags & IQP_F_FOUR ? "all four combined" : flags & IQP_F_COMBINE ? "the best two combined" : "single",
                   flags & IQP_F_CP_OFFLOAD ? " (CP offload)" : "");
    if (!file && radio_start(antennas, flags) < 0) goto out;
    if (!file) {
        /* A stream in which the radio writes every sample twice loses half of them to its ring (seen 2026-12-10). The hook held a
         * window from before the antennas' modes were evened out; it waits now (hook.c, WIN_PREPARED), and 18 of 18 fresh
         * starts were right (2026-12-12). Kept for a cause not known yet: the log tells when it was needed. */
        uint64_t from = now_us(), most = 2000000;       /* the first frame can take 0.6 s; then some requests' worth */
        while (now_us() - from < most) if (radio_next(20)) { radio_done(); if (most > 80000) { from = now_us(); most = 80000; } }
        radio_stats_t rs;
        radio_stats(&rs, 0);
        if (rs.packed && rs.ring_lost * 4 > rs.packed) {
            flight_log(LATER_FLIGHT, "radio: %.0f%% lost at the start, the stream starts again", rs.ring_lost * 100.0 / (double)(rs.packed + rs.ring_lost));
            radio_stop();
            if (radio_start(antennas, flags) < 0) goto out;
        }
    }

    const uint64_t start = now_us();
    uint64_t last = start, next_flight = start + 250000;
    if (g_status) flight_report(mhz, start, start);
    field_begin();
    first_in_line(5);
    if (pthread_create(&cl, NULL, cleaner, NULL) != 0) goto out;
    cleaning = 1;
    rc = 0;
    while (!g_exit && (!secs || now_us() - start < (uint64_t)secs * 1000000u)) {
        pthread_mutex_lock(&C.mu);
        if (C.wr == C.rd && !C.end) {
            struct timespec ts;
            clock_gettime(CLOCK_REALTIME, &ts);
            ts.tv_sec++;
            while (C.wr == C.rd && !C.end) if (pthread_cond_timedwait(&C.ready, &C.mu, &ts) != 0) break;
        }
        if (!file) check_backlog();
        const int have = C.wr != C.rd, end = C.end;
        pthread_mutex_unlock(&C.mu);
        if (have) {
            decode(&C.b[C.rd % BLOCKS]);
            pthread_mutex_lock(&C.mu);
            queue_consume(C.wr, &C.rd, BLOCKS, &C.space);
            pthread_mutex_unlock(&C.mu);
        } else if (end) {
            if (g_status) flight_report(mhz, now_us(), start);
            fprintf(stderr, "the stream broke\n"); rc = 1; break;
        }
        const uint64_t t = now_us();
        if (!g_status && t - last >= 2000000) { report((t - last) / 1e6); last = t; }
        if (g_status && t - last >= (g_fields < 60 ? 250000 : 1000000)) {
            status(mhz); clock_keep(); last = t;
            /* the filters change at once; another bandwidth, antennas, shape or offload start again, which the service does */
            const int wide = set.wide, combine = set.combine, shape = set.shape, cp_off = set.cp_offload;
            if (__atomic_load_n(&g_set_read, __ATOMIC_ACQUIRE)) {
                set = g_set_next;
                __atomic_store_n(&g_set_read, 0, __ATOMIC_RELEASE);
                settings_apply(&set, &D.despike, &D.steady_black, &g_calm, &g_lowpass, &D.flywheel, &g_hold_lost);
                __atomic_store_n(&g_click, D.despike, __ATOMIC_RELAXED);
            }
            later_call(LATER_READ, settings_fetch);
            if (!file && set.low_latency != g_low_latency) { rc = VIEW_RESTART; break; }
            if (!file && !fixed_flags && set.wide != wide) { flight_log(LATER_FLIGHT, "bandwidth set to %s MHz: the picture starts again", set.wide ? "20" : "10"); rc = VIEW_RESTART; break; }
            if (!file && set.shape != shape) { flight_log(LATER_FLIGHT, "picture shape set to %s: the picture starts again", shape_name(set.shape)); rc = VIEW_RESTART; break; }
            if (!file && !fixed_flags && set.combine != combine) { flight_log(LATER_FLIGHT, "antennas: %s, the picture starts again", set.combine == 2 ? "all four combined" : set.combine ? "two combined" : "the best one"); rc = VIEW_RESTART; break; }
            if (!file && !fixed_flags && set.combine == 2 && set.cp_offload != cp_off) { flight_log(LATER_FLIGHT, "CP offload %s: the picture starts again", set.cp_offload ? "on" : "off"); rc = VIEW_RESTART; break; }
        }
        /* Radio statistics need a mutex; do not take it for each of the thousands of blocks per second. */
        if (g_status && t >= next_flight) { flight_report(mhz, t, start); next_flight = t + 250000; }
    }
out:
    if (cleaning) {
        pthread_mutex_lock(&C.mu);
        __atomic_store_n(&C.end, 1, __ATOMIC_RELAXED);
        pthread_cond_signal(&C.space);
        pthread_mutex_unlock(&C.mu);
        pthread_join(cl, NULL);
    }
    if (scaling) {
        pthread_mutex_lock(&P.mu); P.quit = 1; pthread_cond_signal(&P.cv); pthread_mutex_unlock(&P.mu);
        pthread_join(th, NULL);
    }
    if (pacing) {
        pthread_mutex_lock(&G.mu); G.quit = 1; pthread_mutex_unlock(&G.mu);
        pthread_join(pa, NULL);
    }
    hud_stop();
    later_stop();
    trim_close();
    screen_close();
    radio_close();
    fflush(NULL);
    _exit(rc);                  /* not through the destructors of DJI's libraries */
}
