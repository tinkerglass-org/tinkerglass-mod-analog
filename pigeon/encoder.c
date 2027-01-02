// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef TG_RECEIVER_LAYOUT
#include "../gen/tg_analog_contract.h"
#endif
#if TG_RECEIVER_LAYOUT == 2
#include "rows.h"
#include "../view/pigeon_stream.h"
#include <string.h>

static int emit(pr_encoder *e, const uint8_t *p) {
    if (e->sink(e->context, p, PR_RECORD)) {
        e->failed = 1;
        return -1;
    }
    ++e->emitted;
    return 0;
}

/* Only emit adjacent active lines from the same locked field. Never send
 * free-running rows when no camera is present. Average chroma vertically. */
static void line(void *ctx, unsigned y) {
    pr_encoder *e = ctx;
    fm_cvbs_demod_t *d = &e->demod;
    const unsigned h = d->out_h;
    const uint32_t f = d->frames_completed;
    /* Standard voting can take a few fields after vertical acquisition.
     * The flywheel can coast for 2000 lines. Stop forwarding pairs after
     * one smoothing interval of low sync confidence, without resetting
     * the timing estimate needed for recovery. */
    if (e->failed || !d->hsync_locked || !d->v_locked || y >= h ||
        (d->v_len > 285) != (h == 288)) {
        e->first_h = e->recovery_h = 0;
        return;
    }
    /* A fade can end just as active video starts. The smoothing interval
     * then hides the first few pairs and the receiver loses the whole
     * field. Hold only these current samples until sync proves recovery.
     * No extra buffering on a healthy picture or across a gap. */
    if (!y) {
        e->recovery_h = d->h_low >= 16 ? h : 0;
        e->recovery_field = f;
        e->recovery_hits = d->hsync_on_time;
        e->recovery_next = 0;
    }
    if (e->recovery_h) {
        if (f != e->recovery_field || h != e->recovery_h || y != e->recovery_next) {
            e->recovery_h = e->first_h = 0;
            return;
        }
        ++e->recovery_next;
        if (y == PR_RECOVERY_LINES) {
            e->recovery_h = 0;
            if (d->h_low || d->missed_hsync || d->hsync_on_time - e->recovery_hits < 8) return;
            for (unsigned i = 0; i < PR_RECOVERY_LINES / 2; ++i)
                if (emit(e, e->recovery[i])) return;
        }
    } else if (d->h_low >= 16) {
        e->first_h = 0;
        return;
    }
    const int odd = y & 1;
    if (odd && (f != e->first_field || y != e->first_y + 1 || h != e->first_h)) return;
    uint8_t *p = e->recovery_h ? e->recovery[y/2] : e->packet;
    uint8_t *luma = p + PR_HEADER + odd * PR_WIDTH;
    uint8_t *uv = p + PR_HEADER + 2 * PR_WIDTH;
    for (unsigned x = 0; x < PR_WIDTH; ++x) luma[x] = d->out_y[0][e->src[x]];
    for (unsigned i = 0; i < PR_WIDTH; i += 2) {
        const unsigned j = e->src[i] >> 1;
        const unsigned u = d->out_c[0][0][j], v = d->out_c[1][0][j];
        uv[i] = odd ? (uv[i] + u + 1) >> 1 : u;
        uv[i + 1] = odd ? (uv[i + 1] + v + 1) >> 1 : v;
    }
    if (!odd) {
        e->first_field = f;
        e->first_y = y;
        e->first_h = h;
        return;
    }
    e->first_h = 0;
    pr_pack(p, f, y-1, h);
    if (!e->recovery_h) emit(e, p);
}

void pr_init(pr_encoder *e, int invert, pr_sink out, void *ctx) {
    memset(e, 0, sizeof *e);
    fm_cvbs_init(&e->demod, PIGEON_RATE, 1);
    /* Match the FM viewer. A single phase error usually makes two
     * opposite steps. Filtering them together preserves the sync tip. */
    e->demod.despike = CVBS_CLICK_IMPULSES;
    e->demod.invert_fm = !!invert;
    e->demod.row_context = e;
    e->demod.row_sink = line;
    e->sink = out;
    e->context = ctx;
    for (unsigned i = 0; i < PR_WIDTH; ++i)
        e->src[i] = (2*i+1)*CVBS_OUT_W/(2*PR_WIDTH);
}

static void skip_steps(pr_encoder *e, unsigned n) {
    e->first_h = e->recovery_h = 0;
    fm_cvbs_skip(&e->demod, n);
    /* Repeated DMA halves arrive one small chunk at a time. No sync
     * events run during skips, so account for their combined duration.
     * Keep line timing, but after about 2000 lines require new V-sync. */
    const unsigned limit = PIGEON_RATE / 8;
    if (n >= limit - e->skipped_run) {
        e->skipped_run = limit;
        e->demod.v_locked = e->demod.v_have = e->demod.v_cand = 0;
        e->demod.vsync_cooldown = 0;
    } else e->skipped_run += n;
    /* The impulse filter can leave a group of phases pending. skip
     * discarded them, so start the next difference at the accumulator. */
    e->demod.ph_prev = e->phase;
}

int pr_flush(pr_encoder *e) {
    const unsigned n = e->pending;
    if (e->failed) return -1;
    if (!n) return 0;
    e->pending = 0;
    if (pigeon_repeated(&e->hist, e->steps, n)) {
        e->stale += n;
        skip_steps(e, n);
    } else {
        e->skipped_run = 0;
        e->phase = pigeon_phase(e->phase, e->steps, e->ph, n);
        fm_cvbs_process_phase8(&e->demod, e->ph, n);
    }
    return e->failed ? -1 : 0;
}

void pr_gap(pr_encoder *e, unsigned n) {
    if (!n || pr_flush(e)) return;
    e->hist.at = e->hist.ready = 0;
    skip_steps(e, n);
}

int pr_feed(pr_encoder *e, const int8_t *in, unsigned count) {
    while (count && !e->failed) {
        unsigned n = PR_CHUNK - e->pending;
        if (n > count) n = count;
        memcpy(e->steps + e->pending, in, n);
        e->pending += n; in += n; count -= n;
        if (e->pending == PR_CHUNK && pr_flush(e)) return -1;
    }
    return e->failed ? -1 : 0;
}

#endif
