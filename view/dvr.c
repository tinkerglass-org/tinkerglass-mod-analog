// SPDX-License-Identifier: AGPL-3.0-or-later
/* dvr — N3 hardware H.264 DVR in the analog view process.
 *
 * Ported from analog-n3 sdr/s2_sdr_daemon.c (n3/openn3-port 0451979, TamairNV,
 * GPL-3.0-or-later; combined under AGPLv3 section 13): /system/bin/e3t_venc_test -b
 * takes 640x480 NV12 frames at 60 fps (8 Mbit/s H.264, as analog-n3) from a FIFO and writes
 * Annex-B to a file; on stop, dvr_mp4.h muxes that into an .mp4. The view scaler
 * hands us its finished NV12 field frame (the same bytes the panel shows); we
 * vertically scale and centre it into 640x480 (bars Y=16, UV=128). Work happens on our
 * own thread so the live picture is never held up: if the ring is full a frame is
 * dropped from the recording, not from the view. Clips go to
 * /data/tinkerglass/data/analog/dvr/Analog_NNNN.mp4 (dji_services cannot write
 * /sdcard).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "dvr.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/fs.h>
#include <pthread.h>
#include <poll.h>
#include <signal.h>
#include <sched.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#include "dvr_mp4.h"
#include "tg_contract.h"
#include "tg_analog_contract.h"

#define DVR_LOCAL    TG_PATH_ANALOG_DIR "/dvr"
#define DVR_CMD      TG_PATH_ANALOG_DIR "/record.cmd"
#define VENC_BIN     "/system/bin/e3t_venc_test"
#define SLOTS_HDR_REMOVE 0
#define SLOTS        3
#define MAX_FRAMES   36000u

static pthread_mutex_t mu = PTHREAD_MUTEX_INITIALIZER;
static pthread_cond_t  cv = PTHREAD_COND_INITIALIZER;
static struct { uint8_t *nv12; uint64_t t_us; } g_slot[SLOTS];
static uint32_t g_wr, g_running, g_done;
static _Atomic int g_want, g_active, g_quit;
static int g_err, g_started;
static pthread_t g_worker;
static uint64_t g_start_us;
static int g_ffd = -1;
static pid_t g_pid = -1;
static uint32_t g_nframes;
static char g_out[256];
/* Working files: FIFO/config/log must stay on a local filesystem (FIFO cannot live on exFAT); the
 * H.264 spool and finished MP4 clips go to the SD card when the service's SELinux context can write
 * there (15 GB free vs ~30 MB on /data), falling back to the data dir otherwise. */
static char g_dir[160], g_fifo[256], g_h264[256], g_cfg[256], g_log[256];

static int dir_probe(const char *d)
{
    char t[240];
    const int n = snprintf(t, sizeof t, "%s/.tg_probe.XXXXXX", d);
    if (n < 0 || (size_t)n >= sizeof t) return 0;
    const int fd = mkstemp(t);
    if (fd < 0) return 0;
    close(fd);
    unlink(t);
    return 1;
}

static void pick_dir(void)
{
    if (g_dir[0]) return;
    static const char *const cands[] = {
        "/mnt/media_rw/sdcard0/DCIM/AnalogN3",
        "/mnt/media_rw/sdcard0/DCIM",
        "/mnt/media_rw/sdcard0",
        "/mnt/media_rw/emulated/DCIM/AnalogN3",
        "/mnt/media_rw/emulated",
        DVR_LOCAL
    };
    mkdir(DVR_LOCAL, 0775);
    for (unsigned i = 0; i < sizeof cands / sizeof *cands; i++) {
        if (strcmp(cands[i], DVR_LOCAL) != 0) mkdir(cands[i], 0775);
        if (dir_probe(cands[i])) { snprintf(g_dir, sizeof g_dir, "%s", cands[i]); break; }
    }
    if (!g_dir[0]) snprintf(g_dir, sizeof g_dir, "%s", DVR_LOCAL);
    snprintf(g_fifo, sizeof g_fifo, "%s/hw_fifo.nv12", DVR_LOCAL);
    /* The encoder's live H.264 spool stays on local ext4: the SD card is mounted dirsync, and syncing
     * every encoder write there throttled 1080p recording from 60 to ~42 fps. Only the finished MP4
     * goes to the SD card (and the spool is unlinked after muxing). */
    snprintf(g_cfg, sizeof g_cfg, "%s/hw_venc.json", DVR_LOCAL);
    snprintf(g_log, sizeof g_log, "%s/hw_venc.log", DVR_LOCAL);
}

/* Timing and drop counters for the status line (relaxed atomics: diagnostics only) */
static uint32_t g_st_sub, g_st_drop, g_st_eagain, g_st_part, g_st_wrerr, g_pipe_sz;
static uint64_t g_st_wr_us, g_st_wr_max, g_st_wait_us, g_st_wait_max;

static dvr_u16 g_dt_ms[MAX_FRAMES];
static dvr_u8  g_nal[1024u * 1024u];
static dvr_idx_entry_t g_idx[MAX_FRAMES];

static uint64_t now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static void cond_wait_ms(unsigned ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += (long)(ms % 1000u) * 1000000L;
    ts.tv_sec += (time_t)(ms / 1000u) + ts.tv_nsec / 1000000000L;
    ts.tv_nsec %= 1000000000L;
    pthread_cond_timedwait(&cv, &mu, &ts);
}

int dvr_active(void) { return g_active; }

void dvr_status(int *recording, unsigned *secs, unsigned *frames, char *file, size_t cap, int *err)
{
    pthread_mutex_lock(&mu);
    if (recording) *recording = g_active;
    if (secs) { const uint64_t t = now_us(); *secs = (g_active && g_start_us && t > g_start_us) ? (unsigned)((t - g_start_us) / 1000000u) : 0; }
    if (frames) *frames = g_nframes;
    if (file && cap) snprintf(file, cap, "%s", g_out);
    if (err) *err = g_err;
    pthread_mutex_unlock(&mu);
}

static uint32_t g_fill_idx;
static int g_fill_busy;

uint8_t *dvr_frame_begin(void)
{
    if (!g_active) return NULL;
    __atomic_fetch_add(&g_st_sub, 1u, __ATOMIC_RELAXED);
    pthread_mutex_lock(&mu);
    if (!g_active || !g_want || g_fill_busy || g_wr - g_done >= SLOTS) {
        __atomic_fetch_add(&g_st_drop, 1u, __ATOMIC_RELAXED);
        pthread_mutex_unlock(&mu);
        return NULL;
    }
    g_fill_idx = g_wr % SLOTS;
    g_fill_busy = 1;
    pthread_mutex_unlock(&mu);
    return g_slot[g_fill_idx].nv12;
}

void dvr_frame_abort(void)
{
    pthread_mutex_lock(&mu);
    g_fill_busy = 0;
    pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&mu);
}

void dvr_frame_commit(uint64_t t_us)
{
    pthread_mutex_lock(&mu);
    if (g_fill_busy) {
        const uint32_t idx = g_fill_idx;
        g_fill_busy = 0;
        pthread_cond_broadcast(&cv);
        if (g_active && g_want) {
            g_slot[idx].t_us = t_us;
            g_wr++;
            pthread_cond_broadcast(&cv);
        }
    }
    pthread_mutex_unlock(&mu);
}

static int media_start(int *err, char *errmsg, size_t n)
{
    pick_dir();
    mkdir(DVR_LOCAL, 0775);
    unlink(g_fifo);
    /* A failed or interrupted mux must survive the next recording. */
    snprintf(g_h264, sizeof g_h264, "%s/recovery-XXXXXX.h264", DVR_LOCAL);
    const int spool = mkstemps(g_h264, 5);
    if (spool < 0) { *err = 1; snprintf(errmsg, n, "spool"); return -1; }
    close(spool);
    if (mkfifo(g_fifo, 0666) != 0) { *err = 1; snprintf(errmsg, n, "mkfifo"); return -1; }
    char cfg[1024];
    const int cn = snprintf(cfg, sizeof cfg,
            "{\"venc\":{\"instance_active_num\":1,\"instances\":[{\"total_enc\":100000,"
            "\"input_width\":1920,\"input_height\":1080,\"input_pix_fmt\":\"NV12\","
            "\"frame_rate\":60,\"idr_interval\":60,\"bitrate\":8000000,\"codec_type\":\"h264\","
            "\"enc_mode\":\"storage\",\"config_num\":1,\"hw_core_num\":1,\"sync\":0,"
            "\"fps_ctrl\":0,\"preload_num\":0,"
            "\"in_file\":\"%s\",\"out_file\":\"%s\"}]}}\n", g_fifo, g_h264);
    if (cn <= 0 || cn >= (int)sizeof cfg) { unlink(g_fifo); *err = 1; snprintf(errmsg, n, "cfg"); return -1; }
    const int cfd = open(g_cfg, O_WRONLY | O_CREAT | O_TRUNC, 0664);
    if (cfd < 0 || write(cfd, cfg, (size_t)cn) != cn) { if (cfd >= 0) close(cfd); unlink(g_fifo); *err = 1; snprintf(errmsg, n, "cfg write"); return -1; }
    close(cfd);
    const pid_t pid = fork();
    if (pid < 0) { unlink(g_fifo); *err = 1; snprintf(errmsg, n, "fork"); return -1; }
    if (pid == 0) {
        { struct sched_param sp = { 0 }; sched_setscheduler(0, SCHED_OTHER, &sp); }   /* never inherit RT */
        setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -20);   /* high CFS weight, still preemptible */
        const int lf = open(g_log, O_WRONLY | O_CREAT | O_TRUNC, 0664);
        if (lf >= 0) { dup2(lf, 1); dup2(lf, 2); if (lf > 2) close(lf); }
        execl(VENC_BIN, "e3t_venc_test", "-b", g_cfg, (char *)NULL);
        _exit(127);
    }
    int ffd = -1;
    for (int i = 0; i < 150; i++) {
        const int fd = open(g_fifo, O_WRONLY | O_NONBLOCK);
        if (fd >= 0) { ffd = fd; break; }
        int st = 0;
        if (waitpid(pid, &st, WNOHANG) == pid) { unlink(g_fifo); *err = 1; snprintf(errmsg, n, "hw_venc exited"); return -1; }
        usleep(10000);
    }
    if (ffd < 0) {
        kill(pid, SIGKILL);
        waitpid(pid, NULL, 0);
        unlink(g_fifo);
        *err = 1;
        snprintf(errmsg, n, "hw_venc start timeout");
        return -1;
    }
    /* Keep the FIFO descriptor non-blocking and wait with poll(POLLOUT): a sleeping EAGAIN retry (1 ms per
     * chunk) capped a 1080p frame at ~100 ms, and a blocking write cannot be interrupted by stop/shutdown.
     * A 1 MiB pipe (granted when the kernel allows it) cuts the 48 x 64 KiB wakeups per 1080p frame. */
    signal(SIGPIPE, SIG_IGN);
    const int psz = fcntl(ffd, F_SETPIPE_SZ, 4 * 1024 * 1024);
    g_pipe_sz = (uint32_t)(psz > 0 ? psz : fcntl(ffd, F_GETPIPE_SZ));
    g_ffd = ffd;
    g_pid = pid;
    return 0;
}

static int media_write(const uint8_t *nv12)
{
    uint32_t off = 0;
    while (off < DVR_HW_NV12_BYTES) {
        const ssize_t r = write(g_ffd, nv12 + off, DVR_HW_NV12_BYTES - off);
        if (r > 0) { off += (uint32_t)r; __atomic_fetch_add(&g_st_part, 1u, __ATOMIC_RELAXED); continue; }
        if (r < 0 && errno == EINTR) continue;       /* retry at once, no partial frame left behind */
        if (r < 0 && errno == EAGAIN) {
            __atomic_fetch_add(&g_st_eagain, 1u, __ATOMIC_RELAXED);
            struct pollfd p = { g_ffd, POLLOUT, 0 };
            const int pr = poll(&p, 1, 100);
            if (pr < 0 && errno != EINTR) { __atomic_fetch_add(&g_st_wrerr, 1u, __ATOMIC_RELAXED); return -1; }
            if (pr == 0 && (g_quit || !g_want)) return 1; /* cancelled */
            if (pr > 0 && (p.revents & (POLLERR | POLLHUP | POLLNVAL))) { __atomic_fetch_add(&g_st_wrerr, 1u, __ATOMIC_RELAXED); return -1; }
            continue;
        }
        __atomic_fetch_add(&g_st_wrerr, 1u, __ATOMIC_RELAXED);
        return -1;
    }
    return 0;
}

static int mp4_read_cb(void *ctx, dvr_u8 *buf, dvr_u32 len)
{
    ssize_t r;
    do r = read(*(int *)ctx, buf, len); while (r < 0 && errno == EINTR);
    return (int)r;
}

static int mp4_write_cb(void *ctx, const dvr_u8 *buf, dvr_u32 len)
{
    const int fd = *(int *)ctx;
    dvr_u32 off = 0;
    while (off < len) {
        const ssize_t r = write(fd, buf + off, len - off);
        if (r <= 0) return -1;
        off += (dvr_u32)r;
    }
    return (int)len;
}

static int mp4_seek_cb(void *ctx, dvr_u32 off, int from_end)
{
    return lseek(*(int *)ctx, (off_t)off, from_end ? SEEK_END : SEEK_SET) < 0 ? -1 : 0;
}

/* Publish only complete clips. Another writer may claim the same number. */
static int publish_clip(const char *part, char *path, size_t n)
{
    for (unsigned num = 1; num <= 9999u; num++) {
        const int len = snprintf(path, n, "%s/Analog_%04u.mp4", g_dir, num);
        if (len < 0 || (size_t)len >= n) break;
        if (syscall(SYS_renameat2, AT_FDCWD, part, AT_FDCWD, path, RENAME_NOREPLACE) == 0) return 1;
        if (errno != EEXIST) break;
    }
    return 0;
}

static void media_stop(int *err, char *errmsg, size_t en, char *path, size_t cap)
{
    if (g_ffd >= 0) { close(g_ffd); g_ffd = -1; }
    if (g_pid > 0) {
        usleep(220000);   /* let the hardware VENC flush its last buffered frames */
        kill(g_pid, SIGTERM);
        int st = 0, reaped = 0;
        for (int i = 0; i < 60; i++) {
            if (waitpid(g_pid, &st, WNOHANG) == g_pid) { reaped = 1; break; }
            usleep(10000);
        }
        if (!reaped) { kill(g_pid, SIGKILL); waitpid(g_pid, &st, 0); }
        g_pid = -1;
    }
    unlink(g_fifo);
    const uint32_t nf = g_nframes;
    const uint64_t t = now_us();
    const uint64_t dt_us = t > g_start_us ? t - g_start_us : 1000000u;
    uint32_t fps = (nf > 4u && dt_us > 250000u) ? (uint32_t)(((uint64_t)nf * 1000000u + (dt_us >> 1)) / dt_us) : 60u;
    if (fps < 15u) fps = 15u;
    if (fps > 60u) fps = 60u;
    if (nf == 0u) { *err = 1; snprintf(errmsg, en, "no frames"); return; }
    const int ifd = open(g_h264, O_RDONLY);
    if (ifd < 0) { *err = 1; snprintf(errmsg, en, "no h264 output"); return; }
    char part[256];
    snprintf(part, sizeof part, "%s/.Analog_XXXXXX.part", g_dir);
    const int ofd = mkstemps(part, 5);
    if (ofd < 0) { close(ifd); *err = 1; snprintf(errmsg, en, "cannot create mp4"); return; }
    int in_fd = ifd, out_fd = ofd;
    const dvr_mp4_io_t io_in = { mp4_read_cb, NULL, NULL, &in_fd };
    const dvr_mp4_io_t io_out = { NULL, mp4_write_cb, mp4_seek_cb, &out_fd };
    const dvr_u32 muxed = dvr_mux_h264_to_mp4_vfr(&io_in, &io_out, DVR_HW_W, DVR_HW_H, fps,
                                                  g_dt_ms, nf, g_nal, (dvr_u32)sizeof g_nal, g_idx, MAX_FRAMES);
    const int synced = muxed && fsync(ofd) == 0;
    const int closed = close(ofd) == 0;
    close(ifd);
    if (synced && closed && publish_clip(part, path, cap)) {
        unlink(g_h264);
    } else {
        unlink(part);
        *err = 1;
        snprintf(errmsg, en, "mp4 mux failed");
    }
}

static void *worker_run(void *arg)
{
    (void)arg;
    pick_dir();
    setpriority(PRIO_PROCESS, (id_t)syscall(SYS_gettid), -20);   /* per-thread CFS weight; child resets/boosts too */
    uint64_t prev_t_us = 0;
    for (;;) {
        pthread_mutex_lock(&mu);
        while (!g_quit && (g_want == g_active || g_fill_busy)) pthread_cond_wait(&cv, &mu);
        if (g_quit && !g_active) { pthread_mutex_unlock(&mu); break; }
        if (g_want && !g_active) {
            int err = 0; char em[120] = "";
            g_err = 0; g_nframes = 0; g_out[0] = 0; g_wr = g_running = g_done = 0; prev_t_us = 0;
            g_st_sub = g_st_drop = g_st_eagain = g_st_part = g_st_wrerr = 0u;
            g_st_wr_us = g_st_wr_max = g_st_wait_us = g_st_wait_max = 0u;
            pthread_mutex_unlock(&mu);
            if (media_start(&err, em, sizeof em) != 0) {
                pthread_mutex_lock(&mu);
                g_err = err; g_want = 0; g_active = 0;
                pthread_mutex_unlock(&mu);
                continue;
            }
            pthread_mutex_lock(&mu);
            g_active = 1; g_start_us = now_us();
            pthread_mutex_unlock(&mu);
        }
        /* recording loop */
        for (;;) {
            pthread_mutex_lock(&mu);
            const uint64_t w0 = now_us();
            while (!g_quit && g_want && g_running == g_wr) cond_wait_ms(50);
            const uint64_t w1 = now_us();
            if (g_running == g_wr) {
                const uint64_t wd = w1 - w0;
                __atomic_fetch_add(&g_st_wait_us, wd, __ATOMIC_RELAXED);
                uint64_t om = __atomic_load_n(&g_st_wait_max, __ATOMIC_RELAXED);
                while (wd > om && !__atomic_compare_exchange_n(&g_st_wait_max, &om, wd, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
            }
            if (g_quit || !g_want) { pthread_mutex_unlock(&mu); break; }
            const uint32_t idx = g_running % SLOTS;
            const uint64_t t_us = g_slot[idx].t_us;
            g_running++;
            pthread_mutex_unlock(&mu);
            const uint64_t t0 = now_us();
            const int wr = media_write(g_slot[idx].nv12);
            const uint64_t t1 = now_us(), td = t1 - t0;
            __atomic_fetch_add(&g_st_wr_us, td, __ATOMIC_RELAXED);
            uint64_t om = __atomic_load_n(&g_st_wr_max, __ATOMIC_RELAXED);
            while (td > om && !__atomic_compare_exchange_n(&g_st_wr_max, &om, td, 0, __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
            if (wr > 0) break;
            if (wr < 0) {
                pthread_mutex_lock(&mu); g_want = 0; g_err = 1; pthread_mutex_unlock(&mu);
                break;
            }
            pthread_mutex_lock(&mu);
            if (g_nframes < MAX_FRAMES) {
                if (g_nframes > 0u && t_us > prev_t_us) {
                    uint64_t dt = (t_us - prev_t_us + 500u) / 1000u;
                    if (dt < 8u) dt = 8u;
                    if (dt > 500u) dt = 500u;
                    g_dt_ms[g_nframes - 1u] = (dvr_u16)dt;
                }
                g_dt_ms[g_nframes] = g_nframes > 0u ? g_dt_ms[g_nframes - 1u] : 17u;
            }
            prev_t_us = t_us;
            g_nframes++;
            g_done++;
            pthread_mutex_unlock(&mu);
            if (g_nframes >= MAX_FRAMES) { pthread_mutex_lock(&mu); g_want = 0; pthread_mutex_unlock(&mu); break; }
        }
        pthread_mutex_lock(&mu);
        g_running = g_done = g_wr;
        pthread_mutex_unlock(&mu);
        int err = 0; char em[120] = "";
        char path[sizeof g_out] = "";
        media_stop(&err, em, sizeof em, path, sizeof path);

        pthread_mutex_lock(&mu);
        if (err) g_err = err;
        snprintf(g_out, sizeof g_out, "%s", err ? g_h264 : path);
        g_active = 0;
        pthread_mutex_unlock(&mu);
        if (g_quit) break;
    }
    return NULL;
}

static int ensure_thread_locked(void)
{
    if (g_quit) return 0;
    if (g_started) return 1;
    for (int i = 0; i < SLOTS; i++) {
        if (!g_slot[i].nv12) {
            g_slot[i].nv12 = malloc(DVR_HW_NV12_BYTES);
            if (!g_slot[i].nv12) goto fail;
            memset(g_slot[i].nv12, 16, (size_t)DVR_HW_W * DVR_HW_H);
            memset(g_slot[i].nv12 + (size_t)DVR_HW_W * DVR_HW_H, 128, (size_t)DVR_HW_W * DVR_HW_H / 2u);
        }
    }
    pthread_attr_t at;
    if (pthread_attr_init(&at) != 0) goto fail;
    pthread_attr_setinheritsched(&at, PTHREAD_EXPLICIT_SCHED);
    pthread_attr_setschedpolicy(&at, SCHED_FIFO);
    struct sched_param sp = { .sched_priority = 5 };
    pthread_attr_setschedparam(&at, &sp);
    int rc = pthread_create(&g_worker, &at, worker_run, NULL);
    if (rc == EPERM) {
        pthread_attr_setschedpolicy(&at, SCHED_OTHER);
        sp.sched_priority = 0;
        pthread_attr_setschedparam(&at, &sp);
        rc = pthread_create(&g_worker, &at, worker_run, NULL);
    }
    pthread_attr_destroy(&at);
    if (rc) goto fail;
    g_started = 1;
    return 1;
fail:
    g_err = 1;
    g_want = 0;
    return 0;
}

void dvr_toggle(void)
{
    pthread_mutex_lock(&mu);
    if (ensure_thread_locked()) g_want = !g_want;
    pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&mu);
}

void dvr_poll_command(void)
{
    const int fd = open(DVR_CMD, O_RDWR);
    if (fd < 0) return;
    if (flock(fd, LOCK_EX | LOCK_NB) != 0) { close(fd); return; }
    char buf[512];
    const ssize_t n = read(fd, buf, sizeof buf - 1);
    unlink(DVR_CMD);
    flock(fd, LOCK_UN);
    close(fd);
    if (n <= 0) return;
    buf[n] = 0;
    for (char *save = NULL, *l = strtok_r(buf, "\r\n", &save); l; l = strtok_r(NULL, "\r\n", &save)) {
        if (!strcmp(l, "record-toggle") || !strcmp(l, "toggle")) dvr_toggle();
        else if (!strcmp(l, "record on") || !strcmp(l, "record off")) {
            const int on = !strcmp(l, "record on");
            pthread_mutex_lock(&mu);
            if (!on || ensure_thread_locked()) g_want = on;
            pthread_cond_broadcast(&cv);
            pthread_mutex_unlock(&mu);
        }
    }
}

void dvr_shutdown(void)
{
    pthread_mutex_lock(&mu);
    const int join = g_started;
    g_started = 0;
    g_quit = 1;
    g_want = 0;
    pthread_cond_broadcast(&cv);
    pthread_mutex_unlock(&mu);
    if (join) pthread_join(g_worker, NULL);
}

void dvr_debug(char *out, size_t n)
{
    const uint32_t sub = __atomic_load_n(&g_st_sub, __ATOMIC_RELAXED), drop = __atomic_load_n(&g_st_drop, __ATOMIC_RELAXED);
    const uint32_t done = __atomic_load_n(&g_done, __ATOMIC_RELAXED);
    const uint64_t wu = __atomic_load_n(&g_st_wr_us, __ATOMIC_RELAXED), wm = __atomic_load_n(&g_st_wr_max, __ATOMIC_RELAXED);
    const uint64_t wait = __atomic_load_n(&g_st_wait_us, __ATOMIC_RELAXED), waitm = __atomic_load_n(&g_st_wait_max, __ATOMIC_RELAXED);
    snprintf(out, n, "sub=%u drop=%u done=%u write_avg=%llu write_max=%llu wait_avg=%llu wait_max=%llu part=%u eagain=%u wrerr=%u pipe=%u",
             sub, drop, done,
             (unsigned long long)(done ? wu / done : 0), (unsigned long long)wm,
             (unsigned long long)(done ? wait / done : 0), (unsigned long long)waitm,
             __atomic_load_n(&g_st_part, __ATOMIC_RELAXED), __atomic_load_n(&g_st_eagain, __ATOMIC_RELAXED),
             __atomic_load_n(&g_st_wrerr, __ATOMIC_RELAXED), g_pipe_sz);
}
