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
#include "../files_lock.h"
#include "antenna.h"
#include "iq_capture.h"
#include "dvr_ring.h"
#include "fm_cvbs_demod.h"
#include "settings.h"
#include "load.h"
#include "offset.h"
#include "pair.h"
#include "mrc4.h"
#include "iqlp.h"
#include "gain.h"
#include "gfsk.h"
#include "headband.h"
#include "hud.h"
#include "later.h"
#include "pace.h"
#include "picture.h"
#include "quickkey.h"
#include "radio.h"
#include "scan.h"
#include "screen.h"
#include "service.h"
#include "trim.h"
#include "video.h"
#include "tg_contract.h"
#include "tg_analog_contract.h"


/* Ahead of the goggles' other programs, which keep all four cores busy: with normal priority half of a
 * field's time went by waiting for a core. Below the radio's thread (radio.c); together the threads
 * need less than two cores. */
static void first_in_line(int prio) {
    const struct sched_param sp = { .sched_priority = prio };
    if (pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) != 0) setpriority(PRIO_PROCESS, 0, -10);
}

static volatile int g_exit;
static void on_signal(int s) { (void)s; g_exit = 1; }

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

static struct { unsigned shown, no_buffer, late; uint64_t lat_sum, lat_max, scale_us; } g_out;

/* ---- the panel's refresh (pace.h) ---- */
static struct {
    pthread_mutex_t mu;
    pace_t p;
    int on, quit;               /* on: the panel can follow */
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

/* ---- rolling DVR recovery buffer & in-place replay ---- */
static struct {
    pthread_mutex_t mu;
    dvr_ring_t *ring;
    int cap_secs;
    int suggest_on;
    int replay_secs;            /* 0 = live, else 5/10/15 */
    int paused;
    int avail_secs;
    int replaying;              /* atomic mirror of replay_secs > 0 */
    int has_video;              /* atomic: updated by status() */
    size_t r_start, r_count, r_pos, r_shown;
    uint64_t r_next_us;
    uint64_t suggest_retry_us;
    char cmd_path[300];
} DVR = { .mu = PTHREAD_MUTEX_INITIALIZER };

static void dvr_launch_cb(void) {
    if (!quickkey_launch_dvr()) {
        pthread_mutex_lock(&DVR.mu);
        if (DVR.ring) dvr_ring_clear_suggested(DVR.ring);
        DVR.suggest_retry_us = now_us() + 500000u;
        pthread_mutex_unlock(&DVR.mu);
    }
}

static void dvr_configure(int secs, int suggest) {
    dvr_ring_t *next = NULL, *old = NULL;
    pthread_mutex_lock(&DVR.mu);
    DVR.suggest_on = suggest ? 1 : 0;
    const int need_resize = secs != DVR.cap_secs && !DVR.replay_secs;
    pthread_mutex_unlock(&DVR.mu);
    if (!need_resize) return;

    if (secs > 0) next = dvr_ring_create(secs, TG_DVR_FPS, (uint64_t)TG_DVR_HOLD_AFTER_LOSS_MS * 1000u);

    pthread_mutex_lock(&DVR.mu);
    if (secs != DVR.cap_secs && !DVR.replay_secs) {
        old = DVR.ring;
        DVR.ring = next;
        DVR.cap_secs = next ? secs : 0;
        DVR.avail_secs = 0;
        next = NULL;
    }
    pthread_mutex_unlock(&DVR.mu);
    dvr_ring_destroy(old);
    dvr_ring_destroy(next);
}

static void dvr_poll_cmd(void) {
    if (!DVR.cmd_path[0]) return;
    struct stat st;
    if (stat(DVR.cmd_path, &st) != 0) return;
    const int lock = files_lock(DVR.cmd_path);
    if (lock < 0) return;
    FILE *f = fopen(DVR.cmd_path, "r");
    char buf[4096] = "";
    size_t n = 0;
    if (f) {
        n = fread(buf, 1, sizeof buf - 1, f);
        fclose(f);
    }
    unlink(DVR.cmd_path);
    close(lock);
    buf[n] = 0;
    if (n == 0) return;

    int wake = 0;
    pthread_mutex_lock(&DVR.mu);
    for (char *save = NULL, *line = strtok_r(buf, "\r\n", &save); line; line = strtok_r(NULL, "\r\n", &save)) {
        if (!strncmp(line, "replay ", 7)) {
            const int want = atoi(line + 7);
            size_t start = 0, count = 0;
            if (DVR.ring && want > 0 && dvr_ring_window(DVR.ring, want, &start, &count)) {
                dvr_ring_set_locked(DVR.ring, 1);
                DVR.replay_secs = want;
                DVR.paused = 0;
                DVR.r_start = start;
                DVR.r_count = count;
                DVR.r_pos = 0;
                DVR.r_shown = 0;
                DVR.r_next_us = 0;
                __atomic_store_n(&DVR.replaying, 1, __ATOMIC_RELEASE);
                wake = 1;
            }
        } else if (!strncmp(line, "step ", 5)) {
            if (DVR.replay_secs > 0 && DVR.r_count > 0) {
                const long delta = strtol(line + 5, NULL, 10);
                long pos = (long)DVR.r_shown + delta;
                if (pos < 0) pos = 0;
                if ((size_t)pos >= DVR.r_count) pos = (long)(DVR.r_count - 1);
                DVR.r_shown = (size_t)pos;
                DVR.r_pos = (size_t)pos;
                if (delta == 1 || delta == -1) DVR.paused = 1;
                DVR.r_next_us = 0;
                wake = 1;
            }
        } else if (!strncmp(line, "pause", 5)) {
            if (DVR.replay_secs > 0) {
                DVR.paused = !DVR.paused;
                if (DVR.paused) DVR.r_pos = DVR.r_shown;
                else if (DVR.r_count > 0) DVR.r_pos = (DVR.r_shown + 1) % DVR.r_count;
                DVR.r_next_us = 0;
                wake = 1;
            }
        } else if (!strncmp(line, "stop", 4)) {
            if (DVR.replay_secs > 0) {
                DVR.replay_secs = 0;
                DVR.paused = 0;
                if (DVR.ring) dvr_ring_set_locked(DVR.ring, 0);
                __atomic_store_n(&DVR.replaying, 0, __ATOMIC_RELEASE);
                wake = 1;
            }
        } else if (!strncmp(line, "retry", 5)) {
            if (DVR.ring) dvr_ring_clear_suggested(DVR.ring);
            DVR.suggest_retry_us = now_us() + 500000u;
        }
    }
    pthread_mutex_unlock(&DVR.mu);
    if (wake) {
        pthread_mutex_lock(&P.mu);
        pthread_cond_broadcast(&P.cv);
        pthread_mutex_unlock(&P.mu);
    }
}

static void dvr_record_field(const field_t *f) {
    if (!__atomic_load_n(&DVR.cap_secs, __ATOMIC_RELAXED)) return;
    const uint64_t t = now_us();
    const int has_video = __atomic_load_n(&DVR.has_video, __ATOMIC_RELAXED);
    int launch = 0;
    pthread_mutex_lock(&DVR.mu);
    if (DVR.ring && !DVR.replay_secs) {
        dvr_ring_push(DVR.ring, f, has_video, t);
        DVR.avail_secs = dvr_ring_available_secs(DVR.ring);
        if (DVR.suggest_on && t >= DVR.suggest_retry_us && dvr_ring_should_suggest(DVR.ring, t,
                (uint64_t)TG_DVR_MIN_VIDEO_MS * 1000u, (uint64_t)TG_DVR_SUGGEST_AFTER_LOSS_MS * 1000u))
            launch = 1;
    }
    pthread_mutex_unlock(&DVR.mu);
    if (launch && !later_call(LATER_DVR, dvr_launch_cb)) {
        pthread_mutex_lock(&DVR.mu);
        if (DVR.ring) dvr_ring_clear_suggested(DVR.ring);
        DVR.suggest_retry_us = now_us() + 500000u;
        pthread_mutex_unlock(&DVR.mu);
    }
}

static void dvr_render_step(scaler_t *s) {
    static field_t rf;
    const uint64_t t = now_us();
    const uint64_t step_us = 1000000u / TG_DVR_FPS;
    int have = 0;
    pthread_mutex_lock(&DVR.mu);
    if (DVR.ring && DVR.replay_secs > 0 && DVR.r_count > 0 && (DVR.r_next_us == 0 || t >= DVR.r_next_us)) {
        const size_t idx = DVR.r_pos;
        if (dvr_ring_unpack(DVR.ring, DVR.r_start + idx, &rf) == 0) {
            have = 1;
            DVR.r_shown = idx;
            if (!DVR.paused) DVR.r_pos = (idx + 1) % DVR.r_count;
            if (DVR.r_next_us == 0) DVR.r_next_us = t + step_us;
            else {
                DVR.r_next_us += step_us;
                if (DVR.r_next_us + step_us <= t) DVR.r_next_us = t + step_us;
            }
        }
    }
    pthread_mutex_unlock(&DVR.mu);
    if (!have) return;
    screen_buf_t *b = screen_get();
    if (!b) return;
    picture_begin(s, &rf);
    picture_across(s, &rf, 0, rf.h);
    picture_down(s, &rf, b->y, b->uv, b->stride, 0, PIC_H);
    screen_push(b);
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
        const int replaying = __atomic_load_n(&DVR.replaying, __ATOMIC_ACQUIRE);
        if (replaying) dvr_render_step(&s);
        pthread_mutex_lock(&P.mu);
        if (replaying) {
            if (P.taken == P.begun && !P.quit) {
                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_nsec += 33000000L;
                if (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
                pthread_cond_timedwait(&P.cv, &P.mu, &ts);
            }
            if (P.taken == P.begun || P.quit) {
                const int q = P.quit;
                pthread_mutex_unlock(&P.mu);
                if (q) return NULL;
                continue;
            }
            const unsigned i = P.taken % FIELDS;
            if (P.state[i] == GROWING && !P.quit) {
                struct timespec ts;
                clock_gettime(CLOCK_REALTIME, &ts);
                ts.tv_nsec += 33000000L;
                if (ts.tv_nsec >= 1000000000L) { ts.tv_nsec -= 1000000000L; ts.tv_sec++; }
                pthread_cond_timedwait(&P.cv, &P.mu, &ts);
            }
            const int q = P.quit;
            if (P.state[i] != GROWING) P.taken++;
            pthread_mutex_unlock(&P.mu);
            if (q) return NULL;
            continue;
        }
        while (P.taken == P.begun && !P.quit) pthread_cond_wait(&P.cv, &P.mu);
        const int quit = P.quit;
        const unsigned i = P.taken % FIELDS;
        pthread_mutex_unlock(&P.mu);
        if (quit) return NULL;

        field_t *f = &P.f[i];
        picture_begin(&s, f);
        screen_buf_t *b = NULL;
        int lines = 0, rows = 0, state;
        uint64_t busy = 0;
        pthread_mutex_lock(&G.mu);
        const int follow = G.on && !G.p.off;
        const int learn = follow && __atomic_load_n(&g_learn, __ATOMIC_RELAXED);
        const int chase = follow && G.p.set && (f->h == 288) == (pace_period(&G.p) > 18000);
        pace_begin(&G.p);
        if (!learn) G.p.n = 0;
        pthread_mutex_unlock(&G.mu);
        if (chase) b = screen_front();
        do {
            pthread_mutex_lock(&P.mu);
            while (P.lines[i] == lines && P.state[i] == GROWING && !P.quit) pthread_cond_wait(&P.cv, &P.mu);
            const int have = P.lines[i];
            const double sent = P.sent[i];
            state = P.quit ? DROP : P.state[i];
            pthread_mutex_unlock(&P.mu);
            if (state == DROP) break;
            if (!b && !(b = screen_get())) { g_out.no_buffer++; state = DROP; }
            const uint64_t t0 = now_us();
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
                                    if (w > pace_period(&G.p) - 2000) G.tears++;
                                    G.n++; G.sum += all; if (all > G.max) G.max = all;
                                }
                            }
                            pthread_mutex_unlock(&G.mu);
                        }
                        rows = r;
                    }
                }
            }
            lines = have;
            busy += now_us() - t0;
        } while (state == GROWING);

        if (learn && state == SHOW && P.clear[i]) {
            pthread_mutex_lock(&G.mu);
            pace_end(&G.p);
            pthread_mutex_unlock(&G.mu);
        }
        if (chase) {
            if (state == SHOW) { g_out.shown++; g_out.scale_us += busy; }
        } else if (b && state == SHOW) {
            const int ok = screen_push(b) == 0;
            const uint64_t lat = now_us() - f->t_us;
            if (ok) { g_out.shown++; g_out.lat_sum += lat; if (lat > g_out.lat_max) g_out.lat_max = lat; }
            g_out.scale_us += busy;
        } else if (b) screen_put_back(b);
        pthread_mutex_lock(&P.mu);
        /* a field we gave up on (no buffer) may still be growing: it is ours until it ends */
        while (P.state[i] == GROWING && !P.quit) pthread_cond_wait(&P.cv, &P.mu);
        const int decoded = P.quit ? DROP : P.state[i];
        pthread_mutex_unlock(&P.mu);
        if (decoded == SHOW) dvr_record_field(f);
        pthread_mutex_lock(&P.mu);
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
    unsigned jumps, steps;                      /* noise(), of this field */
    unsigned fields, synced;
    uint64_t busy; double sent;                 /* sent: see P.sent */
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
        pthread_cond_broadcast(&P.cv);
    } else g_out.late++;
    pthread_mutex_unlock(&P.mu);
}

static void field_grow(int lines) {
    if (!V.f || lines <= V.lines) return;
    if (lines > V.f->h) lines = V.f->h;
    const size_t n = (size_t)(lines - V.lines);
    memcpy(V.f->y[V.lines], D.out_y[V.lines], n * FIELD_W);
    for (int p = 0; p < 2; p++) memcpy(V.f->c[p][V.lines], D.out_c[p][V.lines], n * FIELD_W / 2);
    memcpy(V.f->noise + V.lines, D.line_noise + V.lines, (size_t)(lines - V.lines));
    V.lines = lines;
    pthread_mutex_lock(&P.mu);
    P.lines[V.slot] = lines; P.sent[V.slot] = V.sent;
    pthread_cond_broadcast(&P.cv);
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

static void noise(const uint8_t *ph, int n) {
    V.jumps += noise_steps(ph, n); V.steps += (unsigned)n;
}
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
    pthread_cond_broadcast(&P.cv);
    pthread_mutex_unlock(&P.mu);
    V.f = NULL;
}

/* ---- radio → decoder: a frame at a time ---- */
static FILE *g_file;                    /* a recording instead of the radio */
static capture_t *g_capture;            /* raw baseband tee (-c) */
static unsigned g_pairs[2];             /* two-antenna frames with one antenna, with two */
static double g_antp[4];                /* all four combined: each antenna's power, summed over frames */
static float g_antnow[4];               /* the same, smoothed (70 ms), for the HUD; atomic */
#define BLOCKS 128u
typedef struct { uint64_t t_us; double ideal; uint32_t lost, epoch, pos, run; int n, ant, gain, led; uint8_t ph[OFFSET_BLOCK]; } block_t;
static struct {
    pthread_mutex_t mu; pthread_cond_t cv;
    block_t b[BLOCKS];
    unsigned wr, rd;
    int end;                    /* 1: no more input, 2: it broke */
    uint64_t busy; double sum; unsigned count;          /* of offset_remove */
    unsigned ant[4], changes;                           /* blocks from each antenna; changes between them */
} C = { .mu = PTHREAD_MUTEX_INITIALIZER, .cv = PTHREAD_COND_INITIALIZER };

static int g_peak[4], g_ant;            /* by antenna; the one in use */
/* The last frame's for the HUD, in one atomic word: peak, gain + 128 at bit 16, the antennas in it at bit 24, the
 * headband's in place of A2 and A3 at bit 28. No lock: the
 * HUD's thread is last in line for a core, and while it held one the radio's frames would wait for it. */
static uint32_t g_heard;
static int g_peak_gain[4];              /* the gain each peak was taken at (the cleaner's g_gain then) */

/* No picture for a while: what was learnt of the offset may be noise */
static void offset_doubt(void) {
    if (!g_file && __atomic_load_n(&g_bad, __ATOMIC_RELAXED) >= FORGET_AFTER) for (int a = 0; a < 4; a++) offset_forget(a);
}

/* From the first block at a new gain on (radio_frame_t.gain_epoch) the offsets are learnt again. Only the cleaner uses it. */
static uint32_t g_epoch;

static void block_done(block_t *b, uint64_t t_us) {
    /* The radio's own small steps hardly move the offset (0.5 to 3.5 % over 40 dB, 2026-12-12), and learning it again at each
     * of them would leave it unsettled */
    static int at;
    if (b->epoch != g_epoch && (!b->led || abs(b->gain - at) >= 6)) { at = b->gain; offset_regain(); }
    g_epoch = b->epoch;
    const uint64_t t0 = now_us();
    float d[2];
    const int sure = g_file || __atomic_load_n(&g_good, __ATOMIC_RELAXED) >= SURE_AFTER;
    static antenna_join_t join;
    const int change = b->ant != join.ant;
    offset_remove(b->ph, b->n, b->ant, sure, d);
    offset_doubt();
    antenna_join(&join, b->ph, b->n, b->ant, !b->lost);
    const float a = sqrtf(d[0] * d[0] + d[1] * d[1]);
    b->t_us = t_us;
    pthread_mutex_lock(&C.mu);
    C.busy += now_us() - t0; C.sum += (double)(a * a); C.count++; C.ant[b->ant]++; C.changes += (unsigned)change;
    C.wr++;
    pthread_cond_broadcast(&C.cv);
    while (C.wr - C.rd >= BLOCKS && !C.end) pthread_cond_wait(&C.cv, &C.mu);
    pthread_mutex_unlock(&C.mu);
}

/* The four antennas' bias in quarters: -0.47 per part from the dump's >> 4, -0.72 at 20 MHz with the hook's averaging
 * of two records (both round down; measured on recordings 2026-12-10) */
static int g_mrc4_dc;
static int g_lowpass;                   /* settings' channel_filter, atomic: read by the cleaner */

static int g_gain, g_auto = 1;
static uint32_t g_flags;                /* the stream's, IQP_F_* */

/* the frames' peak (full scale 2047) less the gain it was taken at: not an RSSI */
static int signal_db(int peak, int gain) {
    return (int)lrint(20 * log10((peak < 1 ? 1 : peak) / 2047.0)) - gain - 30;
}

/* A frame's four antenna powers, for radio.log and the HUD; `frames` in about 70 ms */
static void four_heard(const float p[4], int frames) {
    pthread_mutex_lock(&C.mu);
    for (int a = 0; a < 4; a++) g_antp[a] += p[a];
    pthread_mutex_unlock(&C.mu);
    for (int a = 0; a < 4; a++) { float f = g_antnow[a] + (p[a] - g_antnow[a]) / (float)frames; __atomic_store(&g_antnow[a], &f, __ATOMIC_RELAXED); }
    __atomic_fetch_add(&g_pairs[1], 1u, __ATOMIC_RELAXED);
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
    b->n = r->u.h.n; b->ant = (int)IQP_FMT_ANT(r->u.h.fmt); b->lost = lost; b->epoch = r->gain_epoch; b->ideal = skew_ideal(&g_skew);
    b->gain = r->gain; b->led = r->led; b->pos = r->pos; b->run = r->run;
    lost = 0;
    if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ44) {
        if (!iq44[0]) iqp_build_iq44_lut(iq44);
        for (int i = 0; i < b->n; i++) b->ph[i] = iq44[src[i]];
    } else if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_IQ8X4) {
        static mrc4_t m; static uint8_t lut[IQP_LUT_SIZE]; static int built;
        static iqlp_t lp; static int lp_on;
        if (!built) { iqp_build_phase_lut(lut); built = 1; }
        m.dc = __atomic_load_n(&g_mrc4_dc, __ATOMIC_RELAXED);
        const int lp_want = __atomic_load_n(&g_lowpass, __ATOMIC_RELAXED);
        if (lp_want != lp_on || b->lost) { iqlp_reset(&lp); lp_on = lp_want; }   /* no history across a gap */
        if (lp_on && b->n <= IQLP_MAX) {
            mrc4_iq(&m, (const int8_t *)src, b->n, iqlp_i(&lp), iqlp_q(&lp));
            iqlp_phase(&lp, b->n, lut, b->ph);
        } else mrc4_phase(&m, (const int8_t *)src, b->n, lut, b->ph);
        four_heard(m.p, 256);
    } else if ((r->u.h.fmt & IQP_FMT_MASK) == IQP_FMT_PH8X2) {
        static pair_t pair; static uint8_t lut[IQP_LUT_SIZE]; static int built;
        if (!built) { iqp_build_phase_lut(lut); built = 1; }
        pair_phase(&pair, src, b->n, b->ant, lut, b->ph);
        __atomic_fetch_add(&g_pairs[(src[2] & IQP_PH8X2_PAIR) ? 1 : 0], 1u, __ATOMIC_RELAXED);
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
        if (lp_on) iqlp_phase(&lp, b->n, lut, b->ph);
        else iqlp_bare(&lp, b->n, lut, b->ph);
        float now[4];
        for (int a = 0; a < 4; a++) now[a] = (float)IQP_IQ8_MRC4_POWER(p[a]);
        four_heard(now, 128);
        const hb_report_t hb = hb_report(p[1], p[2]);
        headband_heard(r->run, &hb, signal_db(r->u.h.peak, r->gain));
    } else memcpy(b->ph, src, (size_t)b->n);
    block_done(b, r->t_us);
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

#define PIECE 2048u                     /* samples: the scaler gets new lines this often, 2 at a time */
static void decode(const block_t *b) {
    const uint64_t t0 = now_us();
    const uint8_t *ph = b->ph;
    noise(ph, b->n);
    K.samples += b->lost;
    const int gone = b->lost ? fm_cvbs_skip(&D, b->lost) : 0;
    if (gone > 1) V.parity.n += (unsigned)(gone - 1);  /* parity_next tells the fields apart by counting them */
    if (gone > 0) { field_end(b->t_us); field_begin(); }
    /* Pieces shorter than the vertical blanking (20 lines): when one ends a field, the decoder has
     * not started to draw the next one over it. */
    for (unsigned n = (unsigned)b->n, k; n; n -= k, ph += k) {
        k = n < PIECE ? n : PIECE;
        const int ends = fm_cvbs_process_phase8(&D, ph, k) > 0;
        V.sent = b->ideal - (n - k + (unsigned)D.ph_pend_n + D.vb_len - (double)D.line_start) * 1e6 / RADIO_RATE;
        if (ends) { field_end(b->t_us); field_begin(); fields_tell(b, b->pos + (unsigned)b->n - (n - k)); }
        else field_grow(D.cur_line - (D.out_h == 288 ? 23 : 20));
        K.samples += k;
        camera_rate();
    }
    V.busy += now_us() - t0;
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
    static unsigned f0, y0, sh0, n0, l0; static uint64_t b0, sc0, lost0;
    extern uint64_t g_lost;
    radio_stats_t r; screen_stats_t d;
    radio_stats(&r); screen_stats(&d);
    const unsigned f = V.fields - f0, sh = g_out.shown - sh0;
    printf("%.1f fields/s (%u%% synced) %s%s, shown %.1f/s, after the last line %.1f ms (max %.1f), decode %.1f ms, scale %.1f ms"
           " | lost %.2f%%, ring overruns %u, restarts %u | no buffer %u, late %u, display skipped %u, errors %u\n",
           f / s, f ? (V.synced - y0) * 100 / f : 0, D.detected_std == CVBS_STD_PAL ? "PAL" : "NTSC",
           D.color_locked ? " colour" : "", sh / s, sh ? g_out.lat_sum / 1e3 / sh : 0, g_out.lat_max / 1e3,
           f ? (V.busy - b0) / 1e3 / f : 0, sh ? (g_out.scale_us - sc0) / 1e3 / sh : 0,
           (g_lost - lost0) * 100.0 / (RADIO_RATE * s), r.overruns, r.restarts, g_out.no_buffer - n0, g_out.late - l0, d.dropped, d.errors);
    fflush(stdout);
    f0 = V.fields; y0 = V.synced; sh0 = g_out.shown; n0 = g_out.no_buffer; l0 = g_out.late;
    b0 = V.busy; sc0 = g_out.scale_us; lost0 = g_lost;
    g_out.lat_sum = g_out.lat_max = 0;
}
uint64_t g_lost;
static struct { uint32_t min, max, n; uint64_t sum; } g_level;     /* the frames' peak, full scale 2047 */

#define GAIN_FAST_START 20              /* dB: a window with the external amplifiers on, which the radio can follow the level in */
#define LED_AGAIN (GAIN_RATE / 20)      /* 50 ms: once it has followed it, its stopping means that a chip did not answer */
#define LED_AFTER (GAIN_RATE / 2)       /* samples, 0.5 s: what the radio may take to find a window it can follow the level in */
static void flight_log(const char *f, ...);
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
        flight_log("the radio does not follow the level, the goggles do");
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
    if (g_level.n) printf("level %u..%u, mean %u, gain %d | ", g_level.min, g_level.max, (unsigned)(g_level.sum / g_level.n), g_gain);
    memset(&g_level, 0, sizeof g_level);
    if (C.count) printf("offset %.1f%% (%.2f ms per ms) | ", 100 * sqrt(C.sum / C.count), C.busy / 1e3 / C.count);
    if (C.count) printf("antennas %u/%u/%u/%u%%, %u changes | ", C.ant[0] * 100 / C.count, C.ant[1] * 100 / C.count, C.ant[2] * 100 / C.count, C.ant[3] * 100 / C.count, C.changes);
    C.busy = 0; C.sum = 0; C.count = 0; C.changes = 0; memset(C.ant, 0, sizeof C.ant);
    pthread_mutex_unlock(&C.mu);
}

/* A recorded stream (header + samples per frame) at its own pace, over and over */
static int replay(FILE *fp, radio_frame_t *r) {
    if (capture_read_frame(fp, r, 1) < 0) return -1;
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
            radio_stats_t st; radio_stats(&st);
            if (g_file || st.failed) end = 2;
            continue;
        }
        pthread_mutex_lock(&C.mu);
        g_lost += r->u.h.lost;
        if (r->u.h.n) {
            const uint32_t pk = r->u.h.peak;
            g_ant = (int)IQP_FMT_ANT(r->u.h.fmt);
            g_peak[g_ant] = (int)pk;
            g_peak_gain[g_ant] = hud_peak_gain(g_file != NULL, r->gain, g_gain);   /* one pair, under C.mu */
            if (!g_level.n || pk < g_level.min) g_level.min = pk;
            if (pk > g_level.max) g_level.max = pk;
            g_level.sum += pk; g_level.n++;
        }
        pthread_mutex_unlock(&C.mu);
        if (r->u.h.n) __atomic_store_n(&g_heard, heard(r), __ATOMIC_RELAXED);
        clock_frame(r);
        if (!g_file && g_auto) gain_follow(r);
        if (g_capture && !g_file) capture_push(g_capture, &r->u.h, r->u.bytes + sizeof r->u.h);
        clean(r);
        if (!g_file) radio_done();
    }
    pthread_mutex_lock(&C.mu);
    if (!C.end) C.end = end;
    pthread_cond_broadcast(&C.cv);
    pthread_mutex_unlock(&C.mu);
    return NULL;
}

/* Once a second, for the menu and for the service, which takes an old file for a hang */
static const char *g_status, *g_name = "";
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

static void status(int mhz, int update_video) {
    static unsigned fields, synced, lines, on_time, line_ctr;
    static video_t v = VIDEO_INIT;
    static uint64_t jumps, steps;
    static int last_link, last_video, last_db;
    static unsigned last_pct, last_sync, last_kept;
    char t[384];
    if (update_video) {
        pthread_mutex_lock(&C.mu);
        const int peak = g_peak[g_ant], gain = g_peak_gain[g_ant];
        pthread_mutex_unlock(&C.mu);
        const unsigned n = g_fields - fields, ok = g_synced - synced;
        fields = g_fields; synced = g_synced;
        const uint64_t s = g_steps - steps;
        const unsigned pct = s ? (unsigned)((g_jumps - jumps) * 100 / s) : 0, l = n ? (g_lines - lines) / n : 0;
        const unsigned all = D.line_ctr - line_ctr, kept = all ? (D.hsync_on_time - on_time) * 100 / all : 0;
        jumps = g_jumps; steps = g_steps; lines = g_lines; line_ctr = D.line_ctr; on_time = D.hsync_on_time;
        const video_second_t sec = { .fields = n, .clear = ok, .noise = pct, .syncs = l, .on_time = kept };
        const int locking = g_fields < 60;
        last_video = video_next(&v, &sec, locking);
        last_link = video_link(&sec, locking);
        last_pct = pct;
        last_sync = n ? 100 * ok / n : 0;
        last_kept = kept;
        last_db = signal_db(peak, gain);
        __atomic_store_n(&g_video, last_video, __ATOMIC_RELAXED);
        /* Require both link and video so starting on an empty channel never counts static as valid video */
        __atomic_store_n(&DVR.has_video, last_link && last_video, __ATOMIC_RELAXED);
    }
    const int battery = hud_battery_known();
    pthread_mutex_lock(&DVR.mu);
    const int dvr_cap = DVR.cap_secs, dvr_secs = DVR.avail_secs, dvr_rep = DVR.replay_secs, dvr_pau = DVR.paused;
    const size_t dvr_pos = DVR.r_shown, dvr_len = DVR.r_count;
    pthread_mutex_unlock(&DVR.mu);
    snprintf(t, sizeof t, "state=viewing\nlink=%d\nvideo=%d\nnoise=%u\nsync=%u\nlines=%u\nsignal_db=%d\nchannel=%s\nfreq_mhz=%d\nstandard=%s\nhud_battery=%d\n"
             "dvr_cap=%d\ndvr_secs=%d\ndvr_replay=%d\ndvr_paused=%d\ndvr_pos=%zu\ndvr_len=%zu\n",
             last_link, last_video, last_pct, last_sync, last_kept, last_db, g_name, mhz,
             D.out_h == 288 ? "PAL" : "NTSC", battery, dvr_cap, dvr_secs, dvr_rep, dvr_pau, dvr_pos, dvr_len);
    /* It is on flash: at once when something changed, else every 3 s (the service waits 6) */
    static int was = -1, same;
    const int now = last_link | last_video << 1 | (D.out_h == 288) << 2 | battery << 3
                  | (dvr_cap > 0) << 4 | (dvr_secs > 0) << 5 | (dvr_rep > 0) << 6 | dvr_pau << 7;
    if (!dvr_rep && g_fields >= 60 && now == was && ++same < 3) return;
    if (later(LATER_STATUS, g_status, t)) { was = now; same = 0; }
}

static void beside_status(char *out, size_t n, const char *name) {
    const char *e = g_status ? strrchr(g_status, '/') : NULL;
    snprintf(out, n, "%.*s%s", (int)(e ? e + 1 - g_status : 0), g_status ? g_status : "", name);
}

/* What a flight looked like, for reading afterwards (service.log is emptied when it grows): every 10 s the picture and
 * the radio's numbers, and every break of the stream as it happens. Wall time, so that it lines up with the flight.
 * Written by later.h's thread; a line that comes while the one before is still being written is dropped. */
static void flight_log(const char *f, ...) {
    char path[300], line[640];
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
    later_to(LATER_FLIGHT, path, line, 1);
}

/* The settings file, read again every second on later.h's thread: the picture's threads do not wait for flash */
static analog_settings_t g_set_next;
static int g_set_read;                  /* atomic: g_set_next holds a reading not taken yet */
static void settings_fetch(void) {
    if (__atomic_load_n(&g_set_read, __ATOMIC_ACQUIRE)) return;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &g_set_next);
    __atomic_store_n(&g_set_read, 1, __ATOMIC_RELEASE);
}

static void flight_report(int mhz, uint64_t t, uint64_t start) {
    static uint64_t last, lost0, jumps0, steps0;
    static unsigned single0, pair0;
    static unsigned fields0, synced0;
    static radio_stats_t r0;
    radio_stats_t r;
    radio_stats(&r);
    if (r.restarts != r0.restarts || r.failed != r0.failed)
        flight_log("stream broke after %u ms without the radio's reports%s", r.silent_ms, r.failed ? ", given up" : ", starting it again");
    if (!last) last = t;
    if (t - last < 10000000u) { r0.restarts = r.restarts; r0.failed = r.failed; return; }
    const double s = (t - last) / 1e6;
    const unsigned f = V.fields - fields0;
    pthread_mutex_lock(&C.mu);
    const int pk = g_peak[g_ant], pk_gain = g_peak_gain[g_ant];
    pthread_mutex_unlock(&C.mu);
    const double rate = RADIO_RATE * s;
    const unsigned one = __atomic_load_n(&g_pairs[0], __ATOMIC_RELAXED) - single0, two = __atomic_load_n(&g_pairs[1], __ATOMIC_RELAXED) - pair0;
    double ap[4], at = 0;
    pthread_mutex_lock(&C.mu);
    for (int a = 0; a < 4; a++) { ap[a] = g_antp[a]; at += ap[a]; g_antp[a] = 0; }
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
    single0 += one; pair0 += two;
    flight_log("t=%.0f %d MHz bw=%s fields/s=%.1f synced=%u%% noise=%.1f%% signal_db=%d gain=%d | lost: decoder %.2f%% ring %.2f%% "
               "pauses %u (%.0f ms) | gain changes %u, restarts %u | hook %.1f cycles/sample, usb %.1f | pairs %u%%%s",
               (t - start) / 1e6, mhz, (g_flags & IQP_F_BW(15)) == IQP_F_BW(5) ? "20" : "10", f / s, f ? (V.synced - synced0) * 100 / f : 0,
               g_steps - steps0 ? (g_jumps - jumps0) * 100.0 / (g_steps - steps0) : 0, signal_db(pk, pk_gain), pk_gain,
               (g_lost - lost0) * 100.0 / rate, (r.ring_lost - r0.ring_lost) * 100.0 / rate, r.pauses - r0.pauses, (r.paused - r0.paused) * 1000.0 / RADIO_RATE,
               r.gains - r0.gains, r.restarts - r0.restarts, r.packed - r0.packed ? (double)(r.pack_cycles - r0.pack_cycles) / (r.packed - r0.packed) : 0,
               r.packed - r0.packed ? (double)(r.usb_cycles - r0.usb_cycles) / (r.packed - r0.packed) : 0, one + two ? two * 100u / (one + two) : 0u, share);
    last = t; lost0 = g_lost; jumps0 = g_jumps; steps0 = g_steps; fields0 = V.fields; synced0 = V.synced; r0 = r;
}

/* Standalone raw baseband capture (no display or decoder): maximum I/O headroom for SD card or stdout. */
static int run_capture(int argc, char **argv) {
    int mhz = 0, secs = 0, antennas = RADIO_ALL, fixed_flags = 0, bw = -1, mode = -1;
    size_t ring_mb = 0;
    uint32_t flags = RADIO_FLAGS;
    const char *out = NULL;
    analog_settings_t set;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &set);

    optind = 1;
    for (int c; (c = getopt(argc, argv, "f:o:t:b:m:a:g:F:R:")) != -1;) {
        if (c == 'f') mhz = atoi(optarg);
        else if (c == 'o') out = optarg;
        else if (c == 't') secs = atoi(optarg);
        else if (c == 'b') bw = atoi(optarg);
        else if (c == 'm') mode = atoi(optarg);
        else if (c == 'a') antennas = atoi(optarg);
        else if (c == 'g') { g_gain = atoi(optarg); g_auto = 0; }
        else if (c == 'F') { flags = (uint32_t)strtoul(optarg, NULL, 0); fixed_flags = 1; }
        else if (c == 'R') ring_mb = (size_t)atoi(optarg);
        else mhz = 0, optind = argc;
    }
    if (!mhz || !out) {
        fprintf(stderr, "usage: analog_view capture -f MHz -o <file|-> [-t seconds] [-b 10|20] [-m 1|2|4] [-a mask] [-g gain] [-F flags] [-R ring_mb]\n");
        return 2;
    }
    const int wide = bw == 10 ? 0 : bw == 20 ? 1 : set.wide;
    const int combine = mode == 1 ? 0 : mode == 2 ? 1 : mode == 4 ? 2 : set.combine;
    const int fast = g_auto && !fixed_flags;
    if (!fixed_flags)
        flags = (wide ? RADIO_FLAGS_20 : RADIO_FLAGS) | (combine == 2 ? IQP_F_FOUR : combine ? IQP_F_COMBINE : 0u) | (fast ? IQP_F_FAST_GAIN : 0u);

    capture_t *cap = capture_open(out, ring_mb ? ring_mb * 1024u * 1024u : 0);
    if (!cap) { perror(out); return 1; }
    if (radio_open() < 0) { capture_close(cap, NULL); return 1; }
    if (fast) g_gain = GAIN_FAST_START;
    radio_gain(g_gain);
    if (radio_tune(mhz) < 0) {
        fprintf(stderr, "capture: cannot tune to %d MHz\n", mhz);
        radio_close();
        capture_close(cap, NULL);
        return 1;
    }
    g_flags = flags;
    if (radio_start(antennas, flags) < 0) {
        radio_close();
        capture_close(cap, NULL);
        return 1;
    }

    const uint64_t start = now_us();
    uint64_t last = start;
    fprintf(stderr, "capture: %d MHz, %s MHz bw, %s -> %s%s\n", mhz, wide ? "20" : "10",
            combine == 2 ? "4-ant IQ8X4" : combine ? "2-ant PH8X2" : "1-ant PHASE8", out,
            secs ? "" : " (Ctrl-C to stop)");
    int rc = 0;
    while (!g_exit && (!secs || now_us() - start < (uint64_t)secs * 1000000u)) {
        radio_frame_t *r = radio_next(500);
        if (!r) {
            radio_stats_t st;
            radio_stats(&st);
            if (st.failed) { fprintf(stderr, "capture: the radio stream broke\n"); rc = 1; break; }
            continue;
        }
        if (g_auto) gain_follow(r);
        capture_push(cap, &r->u.h, r->u.bytes + sizeof r->u.h);
        radio_done();

        const uint64_t t = now_us();
        if (t - last >= 1000000u) {
            capture_stats_t cs;
            radio_stats_t rs;
            capture_stats(cap, &cs);
            radio_stats(&rs);
            const double dt = (t - start) / 1e6;
            fprintf(stderr, "capture: %.1fs | %.1f MB (%.1f MB/s) | frames %llu, dropped %llu, radio lost %llu, gain %d dB\n",
                    dt, cs.bytes / (1024.0 * 1024.0), dt > 0 ? cs.bytes / (1024.0 * 1024.0 * dt) : 0.0,
                    (unsigned long long)cs.frames, (unsigned long long)cs.dropped_frames,
                    (unsigned long long)rs.ring_lost, g_gain);
            last = t;
            if (cs.write_errors) { fprintf(stderr, "capture: write error\n"); rc = 1; break; }
        }
    }
    radio_close();
    capture_stats_t cs = { 0 };
    if (capture_close(cap, &cs) < 0) rc = 1;
    const double dt = (now_us() - start) / 1e6;
    fprintf(stderr, "capture: done in %.2fs | %.1f MB (%.1f MB/s) | %llu frames, %llu dropped\n",
            dt, cs.bytes / (1024.0 * 1024.0), dt > 0 ? cs.bytes / (1024.0 * 1024.0 * dt) : 0.0,
            (unsigned long long)cs.frames, (unsigned long long)cs.dropped_frames);
    return rc;
}

int main(int argc, char **argv) {
    int mhz = 0, secs = 0, antennas = RADIO_ALL;
    uint32_t flags = RADIO_FLAGS;
    int fixed_flags = 0;
    analog_settings_t set;
    settings_read(TG_PATH_CONFIG "/" SETTINGS_FILE, &set);
    const char *file = NULL, *cap_file = NULL;
    struct sigaction sa = { .sa_handler = on_signal };
    sigaction(SIGINT, &sa, NULL); sigaction(SIGTERM, &sa, NULL); sigaction(SIGHUP, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);
    if (argc == 3 && !strcmp(argv[1], "serve")) return service(TG_PATH_ANALOG_DIR, "/proc/self/exe", argv[2], &g_exit);
    if (argc == 3 && !strcmp(argv[1], "load")) return radio_load(argv[2], &g_exit) < 0 ? (radio_stock(1), 1) : 0;
    if (argc == 2 && !strcmp(argv[1], "stock")) return gfsk_back(), radio_stock(1) < 0;
    if (argc >= 2 && !strcmp(argv[1], "capture")) return run_capture(argc - 1, argv + 1);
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
    for (int c; (c = getopt(argc, argv, "f:t:r:c:F:g:a:s:n:w")) != -1;) {
        if (c == 'f') mhz = atoi(optarg);
        else if (c == 't') secs = atoi(optarg);
        else if (c == 'r') file = optarg;
        else if (c == 'c') cap_file = optarg;
        else if (c == 'F') { flags = (uint32_t)strtoul(optarg, NULL, 0); fixed_flags = 1; }
        else if (c == 'g') { g_gain = atoi(optarg); g_auto = 0; }
        else if (c == 'a') antennas = atoi(optarg);
        else if (c == 's') g_status = optarg;
        else if (c == 'n') g_name = optarg;
        else if (c == 'w') g_chase = 0;         /* whole fields only */
        else mhz = 0, optind = argc;
    }
    if (!mhz == !file) {
        fprintf(stderr, "usage: %s -f MHz [-a antenna: 1, 2, 4, 8; 15 = the best] [-c capture.iqp] | -r recording   [-t seconds] [-g gain] [-F stream flags]\n"
                        "       %s capture -f MHz -o <file|-> [-t seconds] [-b 10|20] [-m 1|2|4] [-g gain]\n"
                        "       %s load <hook> | stock        restart the radio with the hook or without\n"
                        "       %s scan <results> [common]\n"
                        "       %s serve <hook>               what the menu starts (service.c)\n", argv[0], argv[0], argv[0], argv[0], argv[0]);
        return 2;
    }

    int rc = 1, scaling = 0, cleaning = 0, pacing = 0;
    pthread_t th, cl, pa;
    if (cap_file && !strcmp(cap_file, "-")) {
        fprintf(stderr, "analog_view: -c - is not supported; use `analog_view capture -f MHz -o -` for stdout capture\n");
        return 2;
    }
    if (file && !(g_file = fopen(file, "rb"))) { perror(file); return 1; }
    if (cap_file && !file && !(g_capture = capture_open(cap_file, 0))) { perror(cap_file); return 1; }
    if (!file && radio_open() < 0) goto out;
    const int fast = !file && g_auto && !fixed_flags;
    if (fast) g_gain = GAIN_FAST_START;
    if (!file) radio_gain(g_gain);
    if (!file && radio_tune(mhz) < 0) { fprintf(stderr, "radio: cannot tune to %d MHz\n", mhz); goto out; }
    g_width = set.shape == PIC_SHAPE_169 ? PIC_WIDE : set.shape == PIC_SHAPE_2X ? PIC_2X_W : PIC_W;
    g_height = set.shape == PIC_SHAPE_2X ? PIC_2X_H : PIC_H;
    picture_init(g_width, g_height);
    fm_cvbs_init(&D, RADIO_RATE, 1);
    settings_apply(&set, &D.despike, &D.steady_black, &g_calm, &g_lowpass, &D.flywheel, &g_hold_lost);
    if (screen_open(g_width, g_height, still_wanted) < 0) goto out;
    show_black();
    int h, v;
    if (g_status) {
        beside_status(g_clock, sizeof g_clock, "radio-clock");
        beside_status(DVR.cmd_path, sizeof DVR.cmd_path, TG_DVR_CMD_FILE);
        unlink(DVR.cmd_path);
    }
    dvr_configure(set.dvr_secs, set.dvr_suggest);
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
    if (!file && g_status) flight_log("picture starts: %s, %d MHz, %s MHz wide, gain %d, %s", g_name, mhz, (flags & IQP_F_BW(15)) == IQP_F_BW(5) ? "20" : "10", g_gain, shape_name(set.shape));
    if (!file && g_status && (flags & (IQP_F_COMBINE | IQP_F_FOUR)))
        flight_log("antennas: %s combined%s", (flags & IQP_F_FOUR) ? "all four" : "the best two",
                   (flags & IQP_F_CP_OFFLOAD) ? " (CP offload)" : "");
    if (!file && radio_start(antennas, flags) < 0) goto out;
    if (!file) {
        /* A stream in which the radio writes every sample twice loses half of them to its ring (seen 2026-12-10). The hook held a
         * window from before the antennas' modes were evened out; it waits now (hook.c, WIN_PREPARED), and 18 of 18 fresh
         * starts were right (2026-12-12). Kept for a cause not known yet: the log tells when it was needed. */
        uint64_t from = now_us(), most = 2000000;       /* the first frame can take 0.6 s; then some requests' worth */
        while (now_us() - from < most) if (radio_next(20)) { radio_done(); if (most > 80000) { from = now_us(); most = 80000; } }
        radio_stats_t rs;
        radio_stats(&rs);
        if (rs.packed && rs.ring_lost * 4 > rs.packed) {
            flight_log("radio: %.0f%% lost at the start, the stream starts again", rs.ring_lost * 100.0 / (double)(rs.packed + rs.ring_lost));
            radio_stop();
            if (radio_start(antennas, flags) < 0) goto out;
        }
    }

    const uint64_t start = now_us();
    uint64_t last = start, st_last = start, dvr_last = start;
    field_begin();
    first_in_line(5);
    if (pthread_create(&cl, NULL, cleaner, NULL) != 0) goto out;
    cleaning = 1;
    rc = 0;
    while (!g_exit && (!secs || now_us() - start < (uint64_t)secs * 1000000u)) {
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        ts.tv_sec++;
        pthread_mutex_lock(&C.mu);
        while (C.wr == C.rd && !C.end) if (pthread_cond_timedwait(&C.cv, &C.mu, &ts) != 0) break;
        const int have = C.wr != C.rd, end = C.end;
        pthread_mutex_unlock(&C.mu);
        if (have) {
            decode(&C.b[C.rd % BLOCKS]);
            pthread_mutex_lock(&C.mu);
            C.rd++;
            pthread_cond_broadcast(&C.cv);
            pthread_mutex_unlock(&C.mu);
        } else if (end) { fprintf(stderr, "the stream broke\n"); rc = 1; break; }
        const uint64_t t = now_us();
        const uint64_t dvr_poll_us = __atomic_load_n(&DVR.replaying, __ATOMIC_RELAXED) ? 40000u : 150000u;
        if (g_status && DVR.cmd_path[0] && __atomic_load_n(&DVR.cap_secs, __ATOMIC_RELAXED) > 0 && t - dvr_last >= dvr_poll_us) {
            later_call(LATER_DVR_CMD, dvr_poll_cmd);
            dvr_last = t;
        }
        if (!g_status && t - last >= 2000000) { report((t - last) / 1e6); last = t; }
        const uint64_t obs_us = g_fields < 60 ? 250000u : 1000000u;
        if (g_status && t - last >= obs_us) {
            status(mhz, 1); clock_keep(); last = st_last = t;
            /* the filters change at once; another bandwidth, antennas, shape or offload start again, which the service does */
            const int wide = set.wide, combine = set.combine, shape = set.shape, cp_off = set.cp_offload;
            if (__atomic_load_n(&g_set_read, __ATOMIC_ACQUIRE)) {
                set = g_set_next;
                __atomic_store_n(&g_set_read, 0, __ATOMIC_RELEASE);
                settings_apply(&set, &D.despike, &D.steady_black, &g_calm, &g_lowpass, &D.flywheel, &g_hold_lost);
                dvr_configure(set.dvr_secs, set.dvr_suggest);
            }
            later_call(LATER_READ, settings_fetch);
            if (!file && !fixed_flags && set.wide != wide) { flight_log("bandwidth set to %s MHz: the picture starts again", set.wide ? "20" : "10"); rc = VIEW_RESTART; break; }
            if (!file && set.shape != shape) { flight_log("picture shape set to %s: the picture starts again", shape_name(set.shape)); rc = VIEW_RESTART; break; }
            if (!file && !fixed_flags && set.combine != combine) { flight_log("antennas: %s, the picture starts again", set.combine == 2 ? "all four combined" : set.combine ? "two combined" : "the best one"); rc = VIEW_RESTART; break; }
            if (!file && !fixed_flags && set.combine == 2 && set.cp_offload != cp_off) { flight_log("CP offload %s: the picture starts again", set.cp_offload ? "on" : "off"); rc = VIEW_RESTART; break; }
        } else if (g_status && __atomic_load_n(&DVR.replaying, __ATOMIC_RELAXED) && t - st_last >= 150000u) {
            status(mhz, 0); st_last = t;
        }
        if (g_status) flight_report(mhz, t, start);
    }
out:
    if (cleaning) {
        pthread_mutex_lock(&C.mu); C.end = 1; pthread_cond_broadcast(&C.cv); pthread_mutex_unlock(&C.mu);
        pthread_join(cl, NULL);
    }
    if (scaling) {
        pthread_mutex_lock(&P.mu); P.quit = 1; pthread_cond_broadcast(&P.cv); pthread_mutex_unlock(&P.mu);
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
    dvr_configure(0, 0);
    if (g_capture) {
        capture_stats_t cs = { 0 };
        const int cap_err = capture_close(g_capture, &cs) < 0;
        g_capture = NULL;
        if (cap_err && rc == 0) rc = 1;
        fprintf(stderr, "capture: %.1f MB, %llu frames, %llu dropped%s\n",
                cs.bytes / (1024.0 * 1024.0), (unsigned long long)cs.frames, (unsigned long long)cs.dropped_frames,
                cap_err ? " (write error)" : "");
    }
    fflush(NULL);
    _exit(rc);                  /* not through the destructors of DJI's libraries */
}
