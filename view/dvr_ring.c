// SPDX-License-Identifier: AGPL-3.0-or-later
#include "dvr_ring.h"

#include <stdlib.h>
#include <string.h>

struct dvr_ring {
    dvr_frame_t *frames;
    size_t cap;
    size_t wr;
    size_t count;
    int seconds;
    int fps;
    uint64_t step_us;
    uint64_t hold_after_loss_us;
    uint64_t next_push_us;
    uint64_t last_t_us;
    uint64_t good_us;
    uint64_t loss_start_us;
    int frozen;
    int locked;
    int suggested;
};

dvr_ring_t *dvr_ring_create(int seconds, int fps, uint64_t hold_after_loss_us)
{
    if (seconds <= 0 || fps <= 0) return NULL;
    const size_t cap = (size_t)seconds * (size_t)fps;
    dvr_ring_t *r = calloc(1, sizeof *r);
    if (!r) return NULL;
    /* malloc (not calloc) so physical pages are faulted in gradually as frames arrive rather than stalling */
    r->frames = malloc(cap * sizeof *r->frames);
    if (!r->frames) {
        free(r);
        return NULL;
    }
    r->cap = cap;
    r->seconds = seconds;
    r->fps = fps;
    r->step_us = 1000000u / (uint64_t)fps;
    r->hold_after_loss_us = hold_after_loss_us;
    return r;
}

void dvr_ring_destroy(dvr_ring_t *r)
{
    if (!r) return;
    free(r->frames);
    free(r);
}

int dvr_ring_push(dvr_ring_t *r, const field_t *f, int has_video, uint64_t t_us)
{
    if (!r || !f) return 0;

    const uint64_t dt = r->last_t_us && t_us > r->last_t_us ? t_us - r->last_t_us : 0;
    r->last_t_us = t_us;

    if (has_video) {
        r->loss_start_us = 0;
        r->frozen = 0;
        r->suggested = 0;
        if (dt < 500000u) r->good_us += dt;
    } else {
        if (!r->loss_start_us) r->loss_start_us = t_us;
        if (r->count > 0 && t_us >= r->loss_start_us + r->hold_after_loss_us) r->frozen = 1;
    }

    if (r->locked || r->frozen) return 0;
    if (r->next_push_us && t_us < r->next_push_us) return 0;

    const int h = f->h == 288 ? 288 : 240;
    dvr_frame_t *dst = &r->frames[r->wr % r->cap];
    dst->h = (uint16_t)h;
    dst->lower = (uint8_t)(f->lower ? 1 : 0);
    dst->t_us = t_us;
    memcpy(dst->y, f->y, (size_t)h * FIELD_W);
    for (int p = 0; p < 2; p++) {
        for (int row = 0; row < h / 2; row++) {
            const uint8_t *a = f->c[p][row * 2];
            const uint8_t *b = f->c[p][row * 2 + 1];
            uint8_t *out = dst->c[p][row];
            for (int x = 0; x < FIELD_W / 2; x++) out[x] = (uint8_t)(((unsigned)a[x] + (unsigned)b[x] + 1u) >> 1);
        }
    }

    r->wr++;
    if (r->count < r->cap) r->count++;
    if (!r->next_push_us) r->next_push_us = t_us + r->step_us;
    else {
        r->next_push_us += r->step_us;
        if (r->next_push_us + r->step_us <= t_us) r->next_push_us = t_us + r->step_us;
    }
    return 1;
}

int dvr_ring_should_suggest(dvr_ring_t *r, uint64_t t_us, uint64_t min_video_us, uint64_t suggest_after_us)
{
    if (!r || r->suggested || r->locked) return 0;
    if (r->good_us < min_video_us) return 0;
    if (!r->loss_start_us || t_us < r->loss_start_us + suggest_after_us) return 0;
    if (r->count < (size_t)r->fps) return 0;
    r->suggested = 1;
    return 1;
}

void dvr_ring_clear_suggested(dvr_ring_t *r)
{
    if (r) r->suggested = 0;
}

void dvr_ring_set_locked(dvr_ring_t *r, int locked)
{
    if (r) r->locked = locked ? 1 : 0;
}

int dvr_ring_capacity_secs(const dvr_ring_t *r) { return r ? r->seconds : 0; }
size_t dvr_ring_count(const dvr_ring_t *r) { return r ? r->count : 0; }
int dvr_ring_available_secs(const dvr_ring_t *r) { return r && r->fps > 0 ? (int)(r->count / (size_t)r->fps) : 0; }
int dvr_ring_is_frozen(const dvr_ring_t *r) { return r ? r->frozen : 0; }

int dvr_ring_window(const dvr_ring_t *r, int want_secs, size_t *start_out, size_t *count_out)
{
    if (!r || r->count == 0 || want_secs <= 0) return 0;
    size_t want = (size_t)want_secs * (size_t)r->fps;
    if (want > r->count) want = r->count;
    if (start_out) *start_out = r->count - want;
    if (count_out) *count_out = want;
    return 1;
}

int dvr_ring_unpack(const dvr_ring_t *r, size_t logical_idx, field_t *out)
{
    if (!r || !out || logical_idx >= r->count) return -1;
    const size_t oldest = r->count == r->cap ? r->wr % r->cap : 0;
    const dvr_frame_t *src = &r->frames[(oldest + logical_idx) % r->cap];
    const int h = src->h == 288 ? 288 : 240;
    out->h = h;
    out->lower = src->lower;
    out->t_us = src->t_us;
    memset(out->noise, 0, sizeof out->noise);
    memcpy(out->y, src->y, (size_t)h * FIELD_W);
    for (int p = 0; p < 2; p++) {
        for (int row = 0; row < h / 2; row++) {
            memcpy(out->c[p][row * 2], src->c[p][row], FIELD_W / 2);
            memcpy(out->c[p][row * 2 + 1], src->c[p][row], FIELD_W / 2);
        }
    }
    return 0;
}
