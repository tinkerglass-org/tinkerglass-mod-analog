// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * capture — non-blocking raw baseband stream capture (IQP1 frames: header + payload).
 *
 * The radio delivers 15 to 123 MB/s depending on the antenna mode, and SD cards can stall for
 * tens of milliseconds. A background writer thread drains a byte ring in large sequential writes
 * so the real-time radio and decoder threads never wait on storage. If the ring fills, frames are
 * dropped and their sample count is folded into the next written frame's `lost` field so replay
 * timing stays accurate.
 */
#ifndef ANALOG_IQ_CAPTURE_H
#define ANALOG_IQ_CAPTURE_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "iq_pack.h"
#include "radio.h"

#define CAPTURE_RING_DEFAULT (8u * 1024u * 1024u)

typedef struct capture capture_t;

typedef struct {
    uint64_t frames;
    uint64_t bytes;
    uint64_t dropped_frames;
    uint64_t dropped_samples;
    uint32_t write_errors;
} capture_stats_t;

/* Opens `path` (or stdout when `path` is "-") and starts the writer thread.
 * `ring_bytes` == 0 uses CAPTURE_RING_DEFAULT. Returns NULL on failure. */
capture_t *capture_open(const char *path, size_t ring_bytes);

/* Enqueues one raw IQP frame without blocking. Returns 0 if queued, -1 if dropped. */
int capture_push(capture_t *c, const struct iqp_frame_hdr *hdr, const uint8_t *payload);

/* Snapshot of counters (thread-safe). */
void capture_stats(capture_t *c, capture_stats_t *out);

/* Flushes queued bytes, stops the writer thread, closes the file (unless stdout), and frees `c`.
 * If `final_stats` is non-NULL, writes the final counters after draining.
 * Returns 0 if no write errors occurred, -1 otherwise. */
int capture_close(capture_t *c, capture_stats_t *final_stats);

/* Reads one IQP1 frame (any format: PHASE8, IQ44, PH8X2, IQ8X4) into `r`.
 * If `loop` is non-zero, rewinds on EOF and tries once more. Returns 0 on success, -1 on EOF/error. */
int capture_read_frame(FILE *fp, radio_frame_t *r, int loop);

#endif
