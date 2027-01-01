/*
 * beeper — the goggles' buzzer for the analog programs.
 *
 * The programs run outside the UI; their patterns come as datagrams (beep.h). A thread of its own plays them through
 * DJI's BuzzerManager::playBack, as the Sounds mod plays its clicks: nothing is opened or written that the stock UI does
 * not write, and DJI's mute flag and its mutex apply. The power-off warning goes past that mutex (power_watch.c), so
 * one of this mod's own is held around each note. Where the Sounds mod is on with "Apply to all sounds", its volume and
 * its Off apply too.
 *
 * Only the newest pattern counts: one that comes while another sounds replaces those waiting, so nothing is late.
 *
 * SPDX-License-Identifier: AGPL-3.0-or-later
 */
#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include <poll.h>
#include <pthread.h>

#include "beep.h"
#include "beeper.h"
#include "dgram.h"
#include "power_watch.h"
#include "tg_sym.h"

static const tg_host *H;
static void *(*g_instance)(void);                       /* BuzzerManager::getInstance() */
static int (*g_play_back)(void *, int, int, int);       /* BuzzerManager::playBack(hz, duty, ms): waits for the note */

static void play(const beep_msg *m)
{
    void *mgr = g_instance();
    if (!mgr) return;
    for (uint32_t i = 0; i < m->n; i++) {
        const beep_note *b = &m->note[i];
        if (!b->duty) { usleep((useconds_t)b->ms * 1000); continue; }
        pthread_mutex_lock(&g_buzzer_mu);
        g_play_back(mgr, b->hz, b->duty, b->ms);
        pthread_mutex_unlock(&g_buzzer_mu);
    }
}

static void *worker(void *arg)
{
    const int fd = (int)(intptr_t)arg;
    for (;;) {
        struct pollfd p = { fd, POLLIN, 0 };
        beep_msg m = { 0 };
        if (poll(&p, 1, -1) < 0) { if (errno == EINTR) continue; break; }
        if (p.revents & (POLLERR | POLLNVAL)) break;
        if (dgram_newest(fd, &m, sizeof m) && beep_ok(&m, sizeof m)) play(&m);
    }
    TG_LOG(H, TG_WARN, "beeps: the socket failed");
    close(fd);
    return NULL;
}

void beeper_start(const tg_host *host)
{
    H = host;
    *(void **)&g_instance = tg_sym("_ZN13BuzzerManager11getInstanceEv");
    *(void **)&g_play_back = tg_sym("_ZN13BuzzerManager8playBackEiii");
    if (!g_instance || !g_play_back) { TG_LOG(H, TG_WARN, "no beeps: DJI's buzzer player was not found"); return; }
    const int fd = dgram_listen(BEEP_SOCKET);
    if (fd < 0) { TG_LOG(H, TG_WARN, "no beeps: %s", strerror(errno)); return; }
    pthread_t th;
    pthread_attr_t a;
    pthread_attr_init(&a);
    pthread_attr_setdetachstate(&a, PTHREAD_CREATE_DETACHED);
    const int r = pthread_create(&th, &a, worker, (void *)(intptr_t)fd);
    pthread_attr_destroy(&a);
    if (r != 0) { close(fd); dgram_unlink(BEEP_SOCKET); TG_LOG(H, TG_WARN, "no beeps: no thread"); return; }
    TG_LOG(H, TG_INFO, "beeps ready");
}
