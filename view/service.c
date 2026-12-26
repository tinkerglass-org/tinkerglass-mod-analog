// SPDX-License-Identifier: AGPL-3.0-or-later
#include "service.h"
#include <errno.h>
#include <fcntl.h>
#include <signal.h>
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/prctl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include "../capture.h"
#include "../files_lock.h"
#include "../gen/tg_analog_contract.h"
#include "gfsk.h"
#include "load.h"
#include "mrs.h"
#include "radio.h"
#include "radio_owner.h"
#include "scan.h"
#include "settings.h"
#include "trim.h"
#include "tg_contract.h"

#ifndef SERVICE_MS                      /* the host test runs on a faster clock */
#define SERVICE_MS(x) (x)
#endif
#ifndef SERVICE_UP_MS
#define SERVICE_UP_MS() mono_ms()
#endif
#ifndef SERVICE_SETTINGS
#define SERVICE_SETTINGS TG_PATH_CONFIG "/" SETTINGS_FILE
#endif
#define POLL_MS     SERVICE_MS(100)
#define QUIT_MS     SERVICE_MS(900)     /* for a child to stop by itself; tgd gives us 3 s in all */
#define PANEL_MS    SERVICE_MS(700)     /* for the child that puts the panel's mode back (panel_back) */
#define STALE_MS    SERVICE_MS(6000)    /* the picture writes its status every 3 s at least */
#define STEADY_MS   SERVICE_MS(30000)   /* ran this long: earlier failures don't count */
#define MAX_FAILS   4

typedef enum { W_NOTHING, W_DIGITAL, W_VIEW, W_SCAN } what_t;
typedef struct { what_t what; int mhz, common, live, mrc_start_fallback, mrc_ceva, mrc_wide; uint64_t req_id; char name[8]; } want_t;

static struct { char cmd[300], status[300], scan[300], conf[300], radio[300], flying[300], lock[300], list[300]; } F;

static int64_t mono_ms(void) {
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (int64_t)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void say(const char *f, ...) {
    va_list a;
    va_start(a, f);
    fprintf(stderr, "service: ");
    vfprintf(stderr, f, a);
    fputc('\n', stderr);
    va_end(a);
}

static int put(const char *path, const char *text) {
    return files_replace(path, text, strlen(text));
}

static ssize_t get(const char *path, char *b, size_t n) {
    int fd = open(path, O_RDONLY | O_CLOEXEC);
    ssize_t k = fd >= 0 ? read(fd, b, n - 1) : -1;
    if (fd >= 0) close(fd);
    b[k > 0 ? k : 0] = 0;
    return k;
}

static void state(const char *s) {
    char t[64];
    snprintf(t, sizeof t, "state=%s\nlink=0\n", s);
    put(F.status, t);
}

/* ---- commands ---- */
static want_t parse(const char *line) {
    want_t w = { .what = W_NOTHING };
    char band;
    int ch, mhz;
    if (!strncmp(line, "set-mode digital", 16)) w.what = W_DIGITAL;
    else if (!strncmp(line, "search live ", 12)) {
        char scope[16];
        unsigned long long id = 0;
        const int n = sscanf(line + 12, "%15s %llx", scope, &id);
        if (n >= 1 && (!strcmp(scope, "common") || !strcmp(scope, "all"))) {
            w.what = W_SCAN;
            w.live = 1;
            w.common = !strcmp(scope, "common");
            w.req_id = n >= 2 ? (uint64_t)id : 0;
        }
    }
    else if (!strncmp(line, "search ", 7)) { w.what = W_SCAN; w.common = !strncmp(line + 7, "common", 6); }
    else if (sscanf(line, "set-mode analog band %c ch %d freq %d", &band, &ch, &mhz) == 3 && mhz >= 5470 && mhz <= 5969 && ch >= 1 && ch <= 8) {
        w.what = W_VIEW;
        w.mhz = mhz;
        snprintf(w.name, sizeof w.name, "%c%d", band, ch);
    }
    return w;
}

/* The last command counts */
static int take(want_t *w) {
    static char b[65536];
    struct stat st;
    int got = 0;
    if (stat(F.cmd, &st) != 0) return 0;
    const int lock = files_lock(F.cmd);
    if (lock < 0) return 0;                     /* in the next round */
    if (st.st_size >= (off_t)sizeof b) say("a long command file, only its beginning is read");
    get(F.cmd, b, sizeof b);
    unlink(F.cmd);
    close(lock);
    for (char *save = NULL, *l = strtok_r(b, "\r\n", &save); l; l = strtok_r(NULL, "\r\n", &save)) {
        want_t n = parse(l);
        if (n.what == W_NOTHING) say("not understood: %.60s", l);
        else { *w = n; got = 1; }
    }
    return got;
}

/* ---- the child ---- */
/* What we and our children print goes to one file, opened by the UI; DJI's display library adds a line a second. All
 * share the file's offset. */
static void log_cap(int fd, off_t max) {
    struct stat s;
    if (fstat(fd, &s) == 0 && S_ISREG(s.st_mode) && s.st_size > max && ftruncate(fd, 0) == 0) lseek(fd, 0, SEEK_SET);
}

static pid_t spawn(const char *self, const want_t *w) {
    char mhz[16], req[24], width[4], exe[300];
    const ssize_t k = readlink(self, exe, sizeof exe - 1);      /* by its real name, for ps */
    if (k > 0) { exe[k] = 0; self = exe; }
    snprintf(mhz, sizeof mhz, "%d", w->mhz);
    snprintf(req, sizeof req, "%llx", (unsigned long long)w->req_id);
    snprintf(width, sizeof width, "%d", w->mrc_wide ? 20 : 10);
    const char *view[] = { self, "-f", mhz, "-s", F.status, "-n", w->name,
                           w->mrc_start_fallback ? "-e" : w->mrc_ceva ? "-E" : NULL,
                           w->mrc_ceva ? width : NULL, NULL };
    const char *scan[] = { self, "scan", w->live ? F.status : F.scan, w->common ? "common" : "all",
                           w->live ? "live" : NULL, w->live && w->req_id ? req : NULL, NULL };
    const pid_t us = getpid(), p = fork();
    if (p == 0) {
        if (prctl(PR_SET_PDEATHSIG, SIGTERM)) _exit(127);       /* a killed service takes the picture with it */
        if (getppid() != us) _exit(127);        /* it was killed before that */
        execv(self, (char *const *)(w->what == W_VIEW ? view : scan));
        _exit(127);
    }
    return p;
}

/* The panel's clock to its own rate, for a picture that could not do it. Where that fails it stays within the range
 * it is moved in until the next picture starts or the goggles do: no reason to keep the radio, so it is only said. */
static void clock_back(void) {
    if (trim_back() == -2) say("the panel's clock could not be put back: it stays as the picture left it");
}

/* A picture that was killed left the panel's clock as it had it and, in PAL on the Goggles N3, in DJI's 50 Hz mode. A child puts
 * the mode back: DJI's display library belongs in no process that has to go on. */
static const char *g_self;
static void panel_back(void) {
    if (TG_PANEL_FIXED) {
        const pid_t p = fork();
        if (p == 0) { execl(g_self, g_self, "panel", (char *)NULL); _exit(127); }
        int st = -1;
        for (int64_t end = mono_ms() + PANEL_MS; p > 0 && waitpid(p, &st, WNOHANG) != p; usleep(10000))
            if (mono_ms() > end) { kill(p, SIGKILL); waitpid(p, &st, 0); break; }
        if (st) say("the panel's mode may not be what it was (%d)", st);
    }
    clock_back();
}

enum worker { NO_WORKER, UNCONFIRMED, ARMED, LAUNCHED };

static int reselect(int st) { return WIFEXITED(st) && WEXITSTATUS(st) == VIEW_RESELECT; }

/* A picture that ends like this has put the panel back itself */
static int ended_well(int st) {
    return WIFEXITED(st) && (WEXITSTATUS(st) == 0 || WEXITSTATUS(st) == VIEW_RESTART || reselect(st));
}

/* A requested clean exit can keep the hook across a retune. Report any
 * abnormal exit, including a child already dead when its replacement came. */
static int finish(pid_t p, enum worker *worker) {
    if (p <= 0) return 0;
    kill(p, SIGTERM);
    for (int64_t end = mono_ms() + QUIT_MS; mono_ms() < end; usleep(10000)) {
        int st;
        if (waitpid(p, &st, WNOHANG) != p) continue;
        if (reselect(st) && *worker == LAUNCHED) *worker = ARMED;
        if (ended_well(st)) return 0;
        panel_back();                          /* it died on its way out */
        return -1;
    }
    say("pid %d does not stop; killing it", (int)p);
    kill(p, SIGKILL);
    while (waitpid(p, NULL, 0) < 0 && errno == EINTR) { }
    panel_back();
    return -1;
}

static int64_t status_age(int64_t since) {      /* ms since the child wrote it, or since it started */
    struct stat st;
    struct timespec now;
    if (stat(F.status, &st) != 0) return mono_ms() - since;
    clock_gettime(CLOCK_REALTIME, &now);
    const int64_t a = (int64_t)(now.tv_sec - st.st_mtim.tv_sec) * 1000 + (now.tv_nsec - st.st_mtim.tv_nsec) / 1000000;
    const int64_t b = mono_ms() - since;
    return a < 0 || a > b ? b : a;              /* the goggles' clock jumps when they learn the time */
}

/* Gave up: the next start of the goggles should not try again by itself */
static void forget_mode(void) {
    const int lock = files_lock(F.conf);
    if (lock < 0) return;
    if (files_missing(F.cmd)) files_mode_locked(F.conf, 0, 0);
    close(lock);
}

static int list_open(void) {
    const int fd = open(F.list, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    const int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

/* Keep the ownership marker until stock has taken the radio back. A failed
 * load or a dead service leaves ownership uncertain. Defer to entry.c when
 * an aircraft could be using it. Return 1 for deferred, -1 for failure. */
static int back_to_stock(int uncertain, const volatile int *stop) {
    if (uncertain && !files_missing(F.flying)) {
        say("the radio is put back once the aircraft is disarmed");
        return 1;
    }
    if (radio_stock(!*stop) != 0) return -1;
    if (unlink(F.radio) < 0 && errno != ENOENT) {
        say("%s: %s", F.radio, strerror(errno));
        return -1;
    }
    return 0;
}

/* Only the original owner can prove STOP. A dead owner, an uncertain
 * trigger or a missing acknowledgement requires a power cycle before
 * any reuse, even after the stock agent has returned. Still restore O4.
 * Return 1 for flight deferral, 2 for an orderly shutdown awaiting proof. */
static int mrs_restore(enum worker worker, const volatile int *stop) {
    if (!files_missing(F.flying)) return 1;
    const enum radio_owner owner = radio_owner_read(F.radio);
    int safe = owner == OWNER_RADIO && worker == NO_WORKER;
    if (owner == OWNER_DSP && worker != UNCONFIRMED &&
        (worker == NO_WORKER || mrs_shutdown(worker == ARMED))) {
        if (worker != NO_WORKER) say("CEVA STOP acknowledged (%s)", worker == ARMED ? "startup" : "stream");
        safe = radio_owner_write(F.radio, OWNER_RADIO) == 0;
    }
    if (!files_missing(F.flying)) return 1;
    const int quick = *stop;
    const int result = quick ? radio_stock(0) : radio_stock_checked(stop);
    if (result < 0 || !safe) {
        /* A recoverable marker makes the UI restart us on every exit.
         * Do not keep resetting the radio after a failed stock check. */
        say(!safe ? "CEVA STOP unconfirmed: power cycle before another analog session" :
                    "stock recovery failed: power cycle before another analog session");
        if (!quick && !*stop && radio_owner_write(F.radio, OWNER_BLOCKED) < 0)
            say("could not record the block: keeping the existing marker");
        return -1;
    }
    if (quick || result > 0 || *stop) return 2;
    if (!files_missing(F.flying)) return 1;
    if (radio_owner_read(F.radio) != OWNER_RADIO || unlink(F.radio) < 0) return -1;
    say("stock radio verified");
    return 0;
}

int service(const char *dir, const char *self, const char *hook, volatile int *stop) {
    want_t want = { .what = W_NOTHING }, now = want;
    pid_t child = 0;
    int viewer = 0;                      /* actual child, even when a command replaces now */
    int fails = 0, rc = 0, paused = 0, taken, unfit = 0;         /* unfit: the last load failed */
    int hushed = 0;                     /* DJI's 2.4 GHz module was asked to be quiet, once */
    int live_had_list = 0, live_lost = 0;
    int ceva_failed = 0, ceva_recover = 0, pending = 0;
    enum worker worker = NO_WORKER;
    /* spent: since its load the radio streamed 20 MHz, or gave a search nothing. A 10 MHz stream then gets no samples
     * until the radio is loaded again. */
    int spent;
    int64_t since = 0;
    struct { char *p; const char *n; } names[] = { { F.cmd, "analog.cmd" }, { F.status, "analog.status" },
        { F.scan, "scan-results.txt" }, { F.conf, "analog.conf" }, { F.radio, SERVICE_RADIO }, { F.flying, FILES_FLYING }, { F.lock, SERVICE_LOCK }, { F.list, SERVICE_LIST } };
    g_self = self;
    for (unsigned i = 0; i < sizeof names / sizeof *names; i++) snprintf(names[i].p, sizeof F.cmd, "%s/%s", dir, names[i].n);

    const int lock = open(F.lock, O_RDWR | O_CREAT | O_CLOEXEC, 0644);
    int held = -1;                      /* who only looks whether a service runs holds it for a moment too */
    for (int i = 0; lock >= 0 && i < 20 && (held = flock(lock, LOCK_EX | LOCK_NB)) < 0; i++) usleep(10000);
    if (held < 0) {
        if (lock >= 0) close(lock);
        return 0;
    }
    const enum radio_owner owner = radio_owner_read(F.radio);
    if (owner == OWNER_UNKNOWN || owner == OWNER_BLOCKED ||
        (owner == OWNER_DSP && TG_CP_LAYOUT != 2) ||
        (owner == OWNER_PREVIOUS && unlink(F.radio) < 0)) {
        say("radio ownership is unresolved: refusing to start");
        take(&want);
        state(owner == OWNER_BLOCKED ? "blocked" : "recovery");
        close(lock);
        return 1;
    }
    taken = owner == OWNER_RADIO || owner == OWNER_DSP;
    int recover = TG_CP_LAYOUT == 2 && taken;
    ceva_recover = recover;
    if (owner == OWNER_DSP) worker = UNCONFIRMED;
    spent = taken;                      /* how a killed service's child streamed is not known */

    while (!*stop) {
        log_cap(STDERR_FILENO, TG_LIMIT_LOG_BYTES);
        if (take(&want)) { fails = 0; ceva_failed = 0; say("asked for %s", want.what == W_VIEW ? want.name : want.what == W_SCAN ? (want.live ? "live spectrum" : "a search") : "digital"); now.what = W_NOTHING; }
        if (recover) {
            /* A dead service or failed N3 viewer leaves the hook unsafe
             * to reuse, including while paused or with a new command queued.
             * Keep the lock and the retry count until stock is back. */
            state("starting");
            gfsk_back();
            capture_full(0);
            clock_back();
            const int restored = ceva_recover ? mrs_restore(worker, stop) : back_to_stock(1, stop);
            capture_full(0);
            if (restored != 0) {
                if (restored == 1 && (want.what == W_VIEW || want.what == W_SCAN)) forget_mode();
                pending = restored == 2;
                rc = restored < 0;
                goto done;              /* never retry a failed restore in this service */
            }
            worker = NO_WORKER;
            recover = taken = spent = hushed = paused = ceva_recover = 0;
            continue;                   /* check stop, newer commands and flight before re-entry */
        }
        if (want.what == W_DIGITAL || want.what == W_NOTHING) break;

        const int pause = want.what == W_VIEW && list_open();
        if (child && (pause || now.what == W_NOTHING)) {
            const int bad = finish(child, &worker) < 0;
            child = 0;
            now.what = W_NOTHING;
            if (ceva_recover) { recover = 1; continue; }
            if (TG_CP_LAYOUT == 2 && viewer && bad) { recover = 1; continue; }
            if (*stop) break;
        }
        if (pause) {
            if (!paused) state("paused");
            paused = 1;
            usleep(POLL_MS * 1000);
            continue;
        }
        paused = 0;
        if (now.what == W_NOTHING) {
            state("starting");
            const int stock = !taken;
            /* the last gate, whoever asked; after a failed load too, which may have left DJI's service running */
            if ((stock || unfit) && !files_missing(F.flying)) {
                say("an O4 aircraft is armed: the radio stays with it");
                forget_mode();
                break;
            }
            if (radio_owner_write(F.radio, OWNER_RADIO) < 0) { say("%s: %s", F.radio, strerror(errno)); rc = 1; break; }
            taken = 1;
            analog_settings_t set;
            settings_read(SERVICE_SETTINGS, &set);
            if (!set.ceva_mrc) ceva_failed = 0;
            const int wide = want.what == W_VIEW && set.wide;   /* a search is always 10 MHz (radio.h) */
            const int ceva = want.what == W_VIEW && settings_ceva(&set) && !ceva_failed;
            /* A new CEVA job needs a fresh radio and must never reuse pages
             * left by a previous viewer or scan. */
            if (ceva && !stock) { recover = 1; continue; }
            if (stock || unfit || fails >= 2 || !radio_hooked() || (spent && !wide)) {
                say(spent && !wide ? "loading the radio again for 10 MHz" : "loading the radio");
                if ((unfit = radio_load(hook, stop) < 0)) {
                    if (*stop) break;
                    if (++fails >= MAX_FAILS) { rc = 1; break; }
                    continue;
                }
                spent = 0;
            }
            /* Loading can take several seconds. Revalidate either direction,
             * including transitions into or out of an explicit CP fallback. */
            analog_settings_t after;
            if (want.what == W_VIEW && TG_CP_LAYOUT == 2) {
                settings_read(SERVICE_SETTINGS, &after);
                if (after.wide != set.wide || settings_ceva(&after) != settings_ceva(&set) ||
                    after.ceva_mrc != set.ceva_mrc || *stop || !files_missing(F.cmd) || list_open()) {
                    recover = 1; continue;
                }
            }
            if (ceva) {
                ceva_recover = 1; /* includes partial preparation */
                if (*stop || !files_missing(F.cmd) || list_open() || !files_missing(F.flying)) {
                    recover = 1; continue;
                }
                if (radio_owner_write(F.radio, OWNER_DSP) < 0) { rc = 1; break; }
                const int result = mrs_prepare(wide, stop);
                worker = result == MRS_READY ? ARMED : result == MRS_INACTIVE ? NO_WORKER : UNCONFIRMED;
                if (result != MRS_READY) {
                    say("CEVA startup failed: restoring stock");
                    ceva_failed = 1;
                    recover = 1;
                    continue;
                }
                settings_read(SERVICE_SETTINGS, &after);
                if (*stop || !files_missing(F.flying) || !settings_ceva(&after) || after.wide != set.wide ||
                    !files_missing(F.cmd) || list_open()) {
                    recover = 1; continue;
                }
            }
            want.mrc_start_fallback = want.what == W_VIEW && ceva_failed && settings_ceva(&set);
            want.mrc_ceva = ceva;
            want.mrc_wide = wide;
            if (want.what == W_SCAN) state("searching");
            if ((child = spawn(self, &want)) < 0) { child = 0; rc = 1; break; }
            if (ceva) worker = LAUNCHED;
            viewer = want.what == W_VIEW;
            spent |= wide;
            now = want;
            live_had_list = want.what == W_SCAN && want.live && list_open();
            live_lost = 0;
            since = mono_ms();
        }
        if (!hushed && SERVICE_UP_MS() >= TG_GFSK_UP_MS) {
            hushed = 1;
            say(gfsk_quiet() == 0 ? "the 2.4 GHz module is quiet" : "the 2.4 GHz module stays on");
        }
        int st;
        if (child && waitpid(child, &st, WNOHANG) == child) {
            child = 0;
            if (ceva_recover) {
                if (reselect(st)) worker = ARMED;
                else if (!WIFEXITED(st) || WEXITSTATUS(st) != VIEW_RESTART) ceva_failed = 1;
                recover = 1;
            }
            if (now.what == W_VIEW && !ended_well(st)) panel_back();    /* it died */
            if (now.what == W_SCAN && WIFEXITED(st) && WEXITSTATUS(st) == 0) state("searched");     /* and wait for the choice */
            else if (now.what == W_SCAN && now.live && WIFEXITED(st) && WEXITSTATUS(st) == SCAN_NO_IPC) {
                /* Spectrum snapshot IPC failure is not a radio fault; keep saved analog mode intact. */
                say("live spectrum output unavailable");
                put(F.status, "state=searched\nlive_error=1\nlink=0\n");
            } else if (now.what == W_VIEW && (reselect(st) || (WIFEXITED(st) && WEXITSTATUS(st) == VIEW_RESTART))) {
                say("a setting changed: the picture starts again");
                now.what = W_NOTHING;
            } else {
                if (TG_CP_LAYOUT == 2 && viewer) recover = 1;
                if (mono_ms() - since > STEADY_MS) fails = 0;
                fails++;
                if (now.what == W_SCAN && WIFEXITED(st) && WEXITSTATUS(st) == SCAN_DEAF) spent = 1;
                if (WIFSIGNALED(st)) say("the %s died of signal %d (%d)", now.what == W_VIEW ? "picture" : "search", WTERMSIG(st), fails);
                else say("the %s ended with %d (%d)", now.what == W_VIEW ? "picture" : "search", WEXITSTATUS(st), fails);
                if (fails >= MAX_FAILS) { rc = 1; break; }
                now.what = W_NOTHING;
            }
        } else if (child && now.what == W_SCAN && now.live && (now.req_id != 0 || live_had_list)) {
            if (!list_open()) {
                if (++live_lost >= 2) {
                    say("live spectrum requester gone: stopping sweep");
                    finish(child, &worker);
                    child = 0;
                    state("searched");
                }
            } else {
                live_lost = 0;
            }
        } else if (child && now.what == W_VIEW && status_age(since) > STALE_MS) {
            say("the picture hangs");
            kill(child, SIGKILL);       /* seen as died in the next round */
        }
        usleep(POLL_MS * 1000);
    }
    if (taken) gfsk_back();             /* first: it takes no time, and tgd may not leave us any */
    if (capture_full(0) == CAPTURE_CHANGED) say("DJI's screen capture is as it was");      /* the UI ended while recording */
    if (finish(child, &worker) < 0 && TG_CP_LAYOUT == 2 && viewer) recover = 1;
    if (taken) clock_back();            /* digital gets the panel's clock as it was, whatever became of the picture */
    if (taken) {
        say(rc ? "giving up, back to digital" : "back to digital");
        const int restored = ceva_recover ? mrs_restore(worker, stop) : back_to_stock(unfit || recover, stop);
        pending = restored == 2;
        if (restored < 0) rc = 1;
    }
    capture_full(0);                    /* again: until here the UI could start another, and the first may have failed */
done:
    if (rc && !(ceva_recover && *stop)) forget_mode();
    state(rc && radio_owner_read(F.radio) == OWNER_BLOCKED ? "blocked" :
          rc ? "failed" : pending ? "recovery" : "digital");
    close(lock);
    return rc;
}
