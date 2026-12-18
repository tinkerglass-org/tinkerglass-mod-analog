// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/queue_notify.h"
#include <limits.h>
#include <stdio.h>
#include <stdlib.h>

#define CAP 8u
#define COUNT 50000u
static struct {
    pthread_mutex_t mu;
    pthread_cond_t ready, space, waiting;
    unsigned wr, rd, peak, slot[CAP], consumed;
    int done, blocked, bad;
} q = { .mu = PTHREAD_MUTEX_INITIALIZER, .ready = PTHREAD_COND_INITIALIZER,
        .space = PTHREAD_COND_INITIALIZER, .waiting = PTHREAD_COND_INITIALIZER };

static void *producer(void *arg) {
    (void)arg;
    for (unsigned i = 1; i <= COUNT; i++) {
        pthread_mutex_lock(&q.mu);
        if (q.wr - q.rd >= CAP) abort();
        q.slot[q.wr % CAP] = i;
        queue_publish(&q.wr, q.rd, &q.peak, &q.ready);
        while (q.wr - q.rd >= CAP) {
            q.blocked = 1;
            pthread_cond_signal(&q.waiting);
            pthread_cond_wait(&q.space, &q.mu);
        }
        pthread_mutex_unlock(&q.mu);
    }
    pthread_mutex_lock(&q.mu);
    q.done = 1;
    pthread_cond_signal(&q.ready);
    pthread_mutex_unlock(&q.mu);
    return NULL;
}

static void *consumer(void *arg) {
    (void)arg;
    for (;;) {
        pthread_mutex_lock(&q.mu);
        while (q.wr == q.rd && !q.done) {
            q.blocked = 1;
            pthread_cond_signal(&q.waiting);
            pthread_cond_wait(&q.ready, &q.mu);
        }
        if (q.wr == q.rd && q.done) {
            pthread_mutex_unlock(&q.mu);
            return NULL;
        }
        if (q.slot[q.rd % CAP] != ++q.consumed) q.bad = 1;
        queue_consume(q.wr, &q.rd, CAP, &q.space);
        pthread_mutex_unlock(&q.mu);
    }
}

static int run(int producer_first) {
    pthread_t a, b;
    /* Cross unsigned counter wrap with the first few elements. */
    q.wr = q.rd = UINT_MAX - 3; q.peak = q.consumed = 0;
    q.done = q.blocked = q.bad = 0;
    if (pthread_create(&a, NULL, producer_first ? producer : consumer, NULL)) return 1;
    pthread_mutex_lock(&q.mu);
    while (!q.blocked) pthread_cond_wait(&q.waiting, &q.mu);
    pthread_mutex_unlock(&q.mu);
    if (pthread_create(&b, NULL, producer_first ? consumer : producer, NULL)) abort();
    pthread_join(a, NULL);
    pthread_join(b, NULL);
    return q.bad || q.consumed != COUNT || q.wr != q.rd || q.peak > CAP ||
           (producer_first && q.peak != CAP);
}

int main(void) {
    if (run(1) || run(0)) return 1;
    puts("queue notify: ok");
    return 0;
}
