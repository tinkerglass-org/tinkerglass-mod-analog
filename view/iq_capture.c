// SPDX-License-Identifier: AGPL-3.0-or-later
#include "iq_capture.h"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define CAPTURE_WRITE_CHUNK (512u * 1024u)
#define CAPTURE_RING_MIN    (256u * 1024u)
#ifndef CAPTURE_DRAIN_TIMEOUT_MS
#define CAPTURE_DRAIN_TIMEOUT_MS 1000
#endif

struct capture {
    int fd;
    int close_fd;
    int orig_flags;
    int restore_flags;
    uint8_t *buf;
    size_t cap;
    size_t wr;                  /* monotonic byte offset written by producer */
    size_t rd;                  /* monotonic byte offset consumed by writer */
    int quit;
    int failed;
    uint32_t pending_lost;      /* samples from dropped frames, folded into the next written header */
    capture_stats_t st;
    pthread_mutex_t mu;
    pthread_cond_t cv;
    pthread_t th;
};

static int64_t cap_mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000 + ts.tv_nsec / 1000000;
}

static int write_all(capture_t *c, const uint8_t *p, size_t n)
{
    int64_t deadline_ms = 0;
    while (n > 0) {
        const ssize_t w = write(c->fd, p, n);
        if (w > 0) {
            p += (size_t)w;
            n -= (size_t)w;
            continue;
        }
        if (w == 0) return -1;
        if (errno == EINTR) continue;
        if (errno == EAGAIN || errno == EWOULDBLOCK) {
            if (__atomic_load_n(&c->quit, __ATOMIC_ACQUIRE)) {
                const int64_t now = cap_mono_ms();
                if (!deadline_ms) deadline_ms = now + CAPTURE_DRAIN_TIMEOUT_MS;
                else if (now >= deadline_ms) return -1;
            }
            struct pollfd pfd = { .fd = c->fd, .events = POLLOUT, .revents = 0 };
            const int pr = poll(&pfd, 1, 50);
            if (pr < 0 && errno != EINTR) return -1;
            if (pr > 0 && (pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) return -1;
            continue;
        }
        return -1;
    }
    return 0;
}

static void *writer_thread(void *arg)
{
    capture_t *c = arg;
    for (;;) {
        pthread_mutex_lock(&c->mu);
        while (c->wr == c->rd && !c->quit) pthread_cond_wait(&c->cv, &c->mu);
        const size_t avail = c->wr - c->rd;
        if (avail == 0 && c->quit) {
            pthread_mutex_unlock(&c->mu);
            break;
        }
        const size_t off = c->rd % c->cap;
        size_t chunk = avail < c->cap - off ? avail : c->cap - off;
        if (chunk > CAPTURE_WRITE_CHUNK) chunk = CAPTURE_WRITE_CHUNK;
        const int failed = c->failed;
        pthread_mutex_unlock(&c->mu);

        int err = 0;
        if (!failed && chunk > 0) err = write_all(c, c->buf + off, chunk) < 0;

        pthread_mutex_lock(&c->mu);
        c->rd += chunk;
        if (err) {
            c->failed = 1;
            c->st.write_errors++;
        } else if (!failed) {
            c->st.bytes += chunk;
        }
        pthread_mutex_unlock(&c->mu);
    }
    return NULL;
}

static void ring_write_bytes(capture_t *c, size_t pos, const void *src, size_t n)
{
    const size_t off = pos % c->cap;
    const size_t first = n < c->cap - off ? n : c->cap - off;
    memcpy(c->buf + off, src, first);
    if (n > first) memcpy(c->buf, (const uint8_t *)src + first, n - first);
}

capture_t *capture_open(const char *path, size_t ring_bytes)
{
    if (!path || !path[0]) return NULL;
    if (ring_bytes == 0) ring_bytes = CAPTURE_RING_DEFAULT;
    if (ring_bytes < CAPTURE_RING_MIN) ring_bytes = CAPTURE_RING_MIN;

    int fd = -1, close_fd = 0;
    if (!strcmp(path, "-")) {
        fd = STDOUT_FILENO;
    } else {
        fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
        if (fd < 0) return NULL;
        close_fd = 1;
    }

    capture_t *c = calloc(1, sizeof *c);
    if (!c) {
        if (close_fd) close(fd);
        return NULL;
    }
    c->buf = malloc(ring_bytes);
    if (!c->buf) {
        if (close_fd) close(fd);
        free(c);
        return NULL;
    }
    c->fd = fd;
    c->close_fd = close_fd;
    c->cap = ring_bytes;
    const int fl = fcntl(fd, F_GETFL, 0);
    if (fl >= 0 && !(fl & O_NONBLOCK) && fcntl(fd, F_SETFL, fl | O_NONBLOCK) == 0) {
        c->orig_flags = fl;
        c->restore_flags = !close_fd;
    }
    pthread_mutex_init(&c->mu, NULL);
    pthread_cond_init(&c->cv, NULL);
    if (pthread_create(&c->th, NULL, writer_thread, c) != 0) {
        if (c->restore_flags) fcntl(fd, F_SETFL, c->orig_flags);
        pthread_cond_destroy(&c->cv);
        pthread_mutex_destroy(&c->mu);
        free(c->buf);
        if (close_fd) close(fd);
        free(c);
        return NULL;
    }
    return c;
}

int capture_push(capture_t *c, const struct iqp_frame_hdr *hdr, const uint8_t *payload)
{
    if (!c || !hdr) return -1;
    const uint32_t plen = iqp_payload_bytes(hdr->fmt, hdr->n);
    const size_t total = sizeof(*hdr) + (size_t)plen;
    if (total > c->cap) return -1;

    pthread_mutex_lock(&c->mu);
    const size_t used = c->wr - c->rd;
    if (c->failed || c->cap - used < total) {
        c->st.dropped_frames++;
        c->st.dropped_samples += (uint64_t)hdr->n + hdr->lost;
        const uint64_t acc = (uint64_t)c->pending_lost + hdr->n + hdr->lost;
        c->pending_lost = acc > UINT32_MAX ? UINT32_MAX : (uint32_t)acc;
        pthread_mutex_unlock(&c->mu);
        return -1;
    }

    struct iqp_frame_hdr out = *hdr;
    if (c->pending_lost) {
        const uint64_t acc = (uint64_t)out.lost + c->pending_lost;
        out.lost = acc > UINT32_MAX ? UINT32_MAX : (uint32_t)acc;
        c->pending_lost = 0;
    }

    const size_t pos = c->wr;
    ring_write_bytes(c, pos, &out, sizeof out);
    if (plen > 0 && payload) ring_write_bytes(c, pos + sizeof out, payload, plen);
    c->wr = pos + total;
    c->st.frames++;
    pthread_cond_signal(&c->cv);
    pthread_mutex_unlock(&c->mu);
    return 0;
}

void capture_stats(capture_t *c, capture_stats_t *out)
{
    if (!c || !out) return;
    pthread_mutex_lock(&c->mu);
    *out = c->st;
    pthread_mutex_unlock(&c->mu);
}

int capture_close(capture_t *c, capture_stats_t *final_stats)
{
    if (!c) return 0;
    pthread_mutex_lock(&c->mu);
    __atomic_store_n(&c->quit, 1, __ATOMIC_RELEASE);
    pthread_cond_broadcast(&c->cv);
    pthread_mutex_unlock(&c->mu);

    pthread_join(c->th, NULL);
    if (final_stats) *final_stats = c->st;
    const int failed = c->failed;
    if (c->restore_flags && c->fd >= 0) fcntl(c->fd, F_SETFL, c->orig_flags);
    if (c->close_fd && c->fd >= 0) close(c->fd);
    pthread_cond_destroy(&c->cv);
    pthread_mutex_destroy(&c->mu);
    free(c->buf);
    free(c);
    return failed ? -1 : 0;
}

int capture_read_frame(FILE *fp, radio_frame_t *r, int loop)
{
    if (!fp || !r) return -1;
    if (fread(&r->u.h, sizeof r->u.h, 1, fp) != 1) {
        if (!loop) return -1;
        rewind(fp);
        if (fread(&r->u.h, sizeof r->u.h, 1, fp) != 1) return -1;
    }
    if (r->u.h.magic != IQP_MAGIC) return -1;
    const uint32_t plen = iqp_payload_bytes(r->u.h.fmt, r->u.h.n);
    if (plen + sizeof r->u.h > sizeof r->u.bytes) return -1;
    if (plen > 0 && fread(r->u.bytes + sizeof r->u.h, 1, plen, fp) != plen) return -1;
    r->led = r->u.h.shift >= IQP_GAIN_LEAST;
    r->gain = r->led ? (int)r->u.h.shift - IQP_GAIN_ZERO : 0;
    r->gain_epoch = 0;
    return 0;
}
