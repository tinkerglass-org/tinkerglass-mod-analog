// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef TG_ANALOG_QUEUE_NOTIFY_H
#define TG_ANALOG_QUEUE_NOTIFY_H
#include <pthread.h>

/* Single producer and consumer. The queue mutex must be held; the producer
 * has filled the slot and the consumer has finished reading it. Separate
 * wait conditions let each side sleep until its own predicate can change. */
static inline void queue_publish(unsigned *wr, unsigned rd, unsigned *peak, pthread_cond_t *ready) {
    const int empty = *wr == rd;
    const unsigned depth = ++*wr - rd;
    if (depth > *peak) *peak = depth;
    if (empty) pthread_cond_signal(ready);
}

static inline void queue_consume(unsigned wr, unsigned *rd, unsigned capacity, pthread_cond_t *space) {
    const int full = wr - *rd >= capacity;
    ++*rd;
    if (full) pthread_cond_signal(space);
}
#endif
