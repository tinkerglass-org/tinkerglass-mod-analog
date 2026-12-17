// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * quickkey — the joystick pushed up over the analog picture opens the quick bar (quickbar.c), as it opens
 * the camera settings bar over an O4 picture.
 *
 * The key is the lease's (screen.c claims it in run/display/gui_hide), so core.display keeps it from the UI,
 * but only while the UI shows nothing that takes the buttons: in DJI's menus and panels it stays theirs. This
 * thread reads the same device and asks the menu to start the bar, under the same conditions: the lease is
 * ours, the UI is not busy and no popup is open (the bar itself has one while it is up).
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "quickkey.h"
#include "screen.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/file.h>
#include <time.h>
#include <unistd.h>

#include "tg_contract.h"
#include "tg_request.h"

#define QUICK_ENTRY "analog.1"          /* mod.json's second menu entry (hidden): the quick bar */
#define AGAIN_MS 800                    /* one press, one bar: the menu takes ~100 ms to start it */
#define BACK_CONFIRM_MS 2000            /* on air, require a second Back within 2 s to avoid accidental flight exits */

static pthread_t g_thread;
static volatile int g_run, g_started;
static int g_back_exit = 1;             /* atomic: settings' back_to_exit */
static int g_has_video;                 /* atomic: 1 while locked video is on air */

void quickkey_set_back_exit(int enabled) { __atomic_store_n(&g_back_exit, enabled ? 1 : 0, __ATOMIC_RELAXED); }
void quickkey_set_video(int has_video) { __atomic_store_n(&g_has_video, has_video ? 1 : 0, __ATOMIC_RELAXED); }

int quickkey_back_should_exit(int enabled, int has_video, long long now_ms, long long *armed_ms)
{
    if (!enabled) { if (armed_ms) *armed_ms = 0; return 0; }
    if (!has_video) { if (armed_ms) *armed_ms = 0; return 1; }
    if (armed_ms && *armed_ms && now_ms - *armed_ms <= BACK_CONFIRM_MS) {
        *armed_ms = 0;
        return 1;
    }
    if (armed_ms) *armed_ms = now_ms;
    return 0;
}

static long long mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (long long)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static void run_path(char *out, size_t n, const char *name)
{
    const char *root = getenv("TG_RUN_ROOT");
    snprintf(out, n, "%s/%s", root && *root ? root : TG_PATH_RUN, name);
}

/* Somebody else has the buttons: a stock menu or panel, or a popup (the bar itself included) */
static int buttons_taken(void)
{
    char p[256];
    run_path(p, sizeof p, TG_FILE_UI_BUSY);
    if (access(p, F_OK) == 0) return 1;
    run_path(p, sizeof p, TG_FILE_POPUP_LOCK);
    int fd = open(p, O_RDWR | O_CLOEXEC);
    if (fd < 0) return 0;
    int held = flock(fd, LOCK_SH | LOCK_NB) != 0;
    close(fd);
    return held;
}

static void open_bar(void)
{
    char prefix[256], path[TG_REQUEST_PATH];
    run_path(prefix, sizeof prefix, TG_FILE_LAUNCH);
    static const char line[] = QUICK_ENTRY "\n";
    if (tg_request_put(prefix, "analog_view", line, sizeof line - 1, path, sizeof path) == 0)
        fprintf(stderr, "quickkey: the quick bar\n");
    else
        fprintf(stderr, "quickkey: no launch request (%s)\n", strerror(errno));
}

static void leave_analog(void)
{
    char path[256];
    snprintf(path, sizeof path, "%s/analog-leave", TG_PATH_ANALOG_DIR);
    int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
    if (fd >= 0) {
        close(fd);
        fprintf(stderr, "quickkey: back pressed -> leaving analog\n");
    } else {
        fprintf(stderr, "quickkey: cannot write %s (%s)\n", path, strerror(errno));
    }
}

static void *watch(void *arg)
{
    (void)arg;
    char up_dev[64], back_dev[64];
    snprintf(up_dev, sizeof up_dev, "/dev/input/%s", TG_KEY_UP_DEV);
    snprintf(back_dev, sizeof back_dev, "/dev/input/%s", TG_KEY_BACK_DEV);
    int up_fd = open(up_dev, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    int back_fd = !strcmp(up_dev, back_dev) ? up_fd : open(back_dev, O_RDONLY | O_NONBLOCK | O_CLOEXEC);
    if (back_fd < 0 && up_fd >= 0)
        fprintf(stderr, "quickkey: %s: %s\n", back_dev, strerror(errno));
    screen_set_back_available(back_fd >= 0);
    if (up_fd < 0 && back_fd < 0) {
        fprintf(stderr, "quickkey: %s: %s\n", up_dev, strerror(errno));
        return NULL;
    }
    struct pollfd pfds[2];
    int nfds = 0;
    if (up_fd >= 0) pfds[nfds++] = (struct pollfd){ up_fd, POLLIN, 0 };
    if (back_fd >= 0 && back_fd != up_fd) pfds[nfds++] = (struct pollfd){ back_fd, POLLIN, 0 };

    long long last_up = 0, last_back = 0, back_armed = 0;
    while (g_run) {
        if (poll(pfds, (nfds_t)nfds, 200) <= 0) continue;
        for (int f = 0; f < nfds; f++) {
            if (!(pfds[f].revents & POLLIN)) continue;
            struct input_event ev[16];
            ssize_t n = read(pfds[f].fd, ev, sizeof ev);
            for (ssize_t i = 0; i < n / (ssize_t)sizeof ev[0]; i++) {
                if (ev[i].type != EV_KEY || ev[i].value != 1) continue;
                const long long now = mono_ms();
                if (ev[i].code == TG_KEY_UP_CODE) {
                    if (now - last_up < AGAIN_MS || buttons_taken()) continue;
                    last_up = now;
                    open_bar();
                } else if (ev[i].code == TG_KEY_BACK_CODE) {
                    if (now - last_back < 150 || buttons_taken()) continue;
                    last_back = now;
                    const int enabled = __atomic_load_n(&g_back_exit, __ATOMIC_RELAXED);
                    const int has_video = __atomic_load_n(&g_has_video, __ATOMIC_RELAXED);
                    if (quickkey_back_should_exit(enabled, has_video, now, &back_armed))
                        leave_analog();
                }
            }
        }
    }
    screen_set_back_available(0);
    if (back_fd >= 0 && back_fd != up_fd) close(back_fd);
    if (up_fd >= 0) close(up_fd);
    return NULL;
}

void quickkey_start(void)
{
    if (g_started) return;
    g_run = 1;
    g_started = pthread_create(&g_thread, NULL, watch, NULL) == 0;
    if (!g_started) screen_set_back_available(0);
}

void quickkey_stop(void)
{
    if (!g_started) return;
    g_run = 0;
    pthread_join(g_thread, NULL);
    g_started = 0;
}
