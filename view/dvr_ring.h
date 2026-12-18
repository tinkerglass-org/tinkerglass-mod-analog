// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * dvr_ring — rolling in-RAM DVR recovery buffer for crash / signal-loss replay.
 *
 * Stores decoded fields in 4:2:0 (full 640px luma + half-height chroma, ~270 KB/frame) at a fixed
 * rate (15 fps). At 5/10/15 s that is ~20/40/60 MB of RAM, zero SD card wear, and works across all
 * antenna and bandwidth modes. On signal loss, recording continues briefly (hold_after_loss_us) to
 * keep the moment of impact, then freezes so snow never overwrites the footage.
 */
#ifndef ANALOG_DVR_RING_H
#define ANALOG_DVR_RING_H

#include <stddef.h>
#include <stdint.h>
#include "picture.h"

typedef struct {
    uint16_t h;
    uint8_t lower;
    uint64_t t_us;
    uint8_t y[FIELD_H][FIELD_W];
    uint8_t c[2][FIELD_H / 2][FIELD_W / 2];
} dvr_frame_t;

typedef struct dvr_ring dvr_ring_t;

/* Allocates a rolling ring for `seconds` at `fps` frames/s. Returns NULL if seconds <= 0 or OOM. */
dvr_ring_t *dvr_ring_create(int seconds, int fps, uint64_t hold_after_loss_us);
void dvr_ring_destroy(dvr_ring_t *r);

/* Records a decoded field if due (rate-limited to fps) and not frozen/locked.
 * `has_video`: 1 while a valid picture is present, 0 on signal loss.
 * Returns 1 if a frame was stored, 0 otherwise. */
int dvr_ring_push(dvr_ring_t *r, const field_t *f, int has_video, uint64_t t_us);

/* Returns 1 once per signal dropout when enough prior video was seen and signal has been gone for
 * at least `suggest_after_us`. Resets automatically when valid video returns. */
int dvr_ring_should_suggest(dvr_ring_t *r, uint64_t t_us, uint64_t min_video_us, uint64_t suggest_after_us);

/* Clears the suggested latch (e.g. when launching the prompt was deferred because buttons were taken). */
void dvr_ring_clear_suggested(dvr_ring_t *r);

/* Locks/unlocks the ring against overwrites while replay is active. */
void dvr_ring_set_locked(dvr_ring_t *r, int locked);

/* Capacity in seconds, stored frame count, and whole seconds currently available. */
int dvr_ring_capacity_secs(const dvr_ring_t *r);
size_t dvr_ring_count(const dvr_ring_t *r);
int dvr_ring_available_secs(const dvr_ring_t *r);
int dvr_ring_is_frozen(const dvr_ring_t *r);

/* Computes the logical index range [start, start + count) covering the last `want_secs` seconds.
 * Logical index 0 is the oldest stored frame, count - 1 is the newest. Returns 0 if empty. */
int dvr_ring_window(const dvr_ring_t *r, int want_secs, size_t *start_out, size_t *count_out);

/* Reconstructs logical frame `logical_idx` into `out` for display through picture_across/down. */
int dvr_ring_unpack(const dvr_ring_t *r, size_t logical_idx, field_t *out);

#endif
