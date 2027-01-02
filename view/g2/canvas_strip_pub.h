/*
 * canvas_strip_pub.h — rolling-strip / partial-field canvas publisher.
 *
 * Freestanding helper shared by the raw-IQ G2 daemon and host tests.  It
 * consumes the fm_cvbs_demod publication hook, converts completed source rows
 * into 640x360 canvas bands as soon as each band's vertical-resampling
 * stencil is ready, publishes them in place into the backward-compatible
 * odji_canvas_shm_ext_t, and keeps the legacy full-frame seqlock odd for the
 * duration of the field so old readers still see only complete fields.
 *
 * Bands that contain missing rows keep those canvas rows uncovered (the
 * consumer preserves its previous field there) and are republished as repair
 * bands after interpolate_missing() at field end.  No libc is used.
 */
#ifndef ODJI_CANVAS_STRIP_PUB_H
#define ODJI_CANVAS_STRIP_PUB_H

#include "canvas_shm.h"
#include "fm_cvbs_demod.h"

#define STRIP_PUB_MAX_BANDS   8u
#define STRIP_PUB_MIN_BANDS   4u
#define STRIP_PUB_COV_WORDS   4u
#define STRIP_PUB_COV_BITS    (STRIP_PUB_COV_WORDS * 32u)

typedef odji_u32 (*strip_pub_now_fn)(void *ctx);

typedef struct {
    volatile odji_canvas_shm_ext_t *shm;
    strip_pub_now_fn now_us;
    void *now_ctx;

    odji_u32 band_count;
    odji_u32 min_rows;
    odji_u32 epoch;
    odji_u32 mode;
    odji_u32 freq_mhz;
    odji_u32 ant_sel;
    odji_i32 signal_db;
    odji_u32 hsync_score;

    odji_u32 field_serial;
    odji_u32 strip_event_seq;
    odji_u32 current_field_id;
    odji_u32 base_seq;
    odji_u32 legacy_open;
    odji_u32 legacy_dirty;
    odji_u32 allow_roll;
    odji_u32 field_active;
    odji_u32 field_published_any;

    int src_h;
    int std;
    int parity;
    int par_vshift;
    int pq_mode;
    int first_active;

    int processed_max;
    odji_u32 next_band;
    odji_u32 band_published[STRIP_PUB_MAX_BANDS];
    odji_u32 band_rev[STRIP_PUB_MAX_BANDS];
    odji_u32 band_cov[STRIP_PUB_MAX_BANDS][STRIP_PUB_COV_WORDS];

    odji_u32 bands_published;
    odji_u32 bands_repair;
    odji_u32 bands_empty;
    odji_u32 frames_final;
} strip_pub_t;

static inline odji_u32 strip_pub_now(const strip_pub_t *p)
{
    return p->now_us ? p->now_us(p->now_ctx) : 0u;
}

static inline void strip_pub_band_rows(const strip_pub_t *p, odji_u32 idx,
                                       odji_u32 *row0, odji_u32 *row1)
{
    odji_u32 r0 = (idx * ODJI_CANVAS_H) / p->band_count;
    odji_u32 r1 = ((idx + 1u) * ODJI_CANVAS_H) / p->band_count;
    if (row0) *row0 = r0;
    if (row1) *row1 = r1;
}

static inline int strip_pub_cov_equal(const odji_u32 *a, const odji_u32 *b)
{
    for (odji_u32 i = 0; i < STRIP_PUB_COV_WORDS; i++)
        if (a[i] != b[i]) return 0;
    return 1;
}

static inline int strip_pub_cov_any(const odji_u32 *a)
{
    for (odji_u32 i = 0; i < STRIP_PUB_COV_WORDS; i++)
        if (a[i]) return 1;
    return 0;
}

/* A row is readable once the worker (or scalar path) finished it.  This lets
 * rolling bands publish without drain_batches() stalls in the demod thread. */
static inline int strip_pub_row_pending(const fm_cvbs_demod_t *d, int r)
{
    if (r < 0 || r >= CVBS_OUT_H_MAX) return 0;
    if (!d->row_written[r] || !d->row_queued[r]) return 0;
    return __atomic_load_n(&d->row_done_id[r], __ATOMIC_ACQUIRE) !=
           d->frames_completed;
}

static inline int strip_pub_row_ready(const fm_cvbs_demod_t *d, int r)
{
    if (r < 0 || r >= CVBS_OUT_H_MAX) return 0;
    if (d->row_interp[r]) return 1;
    if (!d->row_written[r]) return 0;
    return !strip_pub_row_pending(d, r);
}

static inline int strip_pub_band_ready(const strip_pub_t *p,
                                       const fm_cvbs_demod_t *d,
                                       odji_u32 row0, odji_u32 row1)
{
    for (odji_u32 y = row0; y < row1; y++) {
        int lo = 0, hi = -1;
        fm_cvbs_blit_src_row_span(p->src_h, p->pq_mode, p->par_vshift,
                                  (int)y, &lo, &hi);
        for (int r = lo; r <= hi; r++)
            if (strip_pub_row_pending(d, r)) return 0;
    }
    return 1;
}

static inline void strip_pub_cov_build(const strip_pub_t *p,
                                       const fm_cvbs_demod_t *d,
                                       odji_u32 row0, odji_u32 row1,
                                       odji_u32 cov[STRIP_PUB_COV_WORDS])
{
    for (odji_u32 i = 0; i < STRIP_PUB_COV_WORDS; i++) cov[i] = 0u;
    for (odji_u32 y = row0; y < row1; y++) {
        odji_u32 bit = y - row0;
        if (bit >= STRIP_PUB_COV_BITS) break;
        int lo = 0, hi = -1;
        fm_cvbs_blit_src_row_span(p->src_h, p->pq_mode, p->par_vshift,
                                  (int)y, &lo, &hi);
        int fresh = (lo <= hi);
        for (int r = lo; fresh && r <= hi; r++) {
            if (!strip_pub_row_ready(d, r)) fresh = 0;
        }
        if (fresh) cov[bit >> 5] |= (1u << (bit & 31u));
    }
}

static inline void strip_pub_legacy_begin(strip_pub_t *p, const fm_cvbs_demod_t *d)
{
    if (p->legacy_open) return;
    p->base_seq = odji_canvas_shm_begin_publish(
        &p->shm->base, p->mode, p->freq_mhz, p->signal_db, p->ant_sel,
        p->hsync_score, p->current_field_id, p->epoch);
    __atomic_store_n(&p->shm->base.hdr.reserved[4],
                     ODJI_CANVAS_STRIP_FEATURE, __ATOMIC_RELAXED);
    __atomic_store_n(&p->shm->base.hdr.reserved[5], p->strip_event_seq,
                     __ATOMIC_RELEASE);
    __atomic_store_n(&p->shm->base.hdr.reserved[6], p->current_field_id,
                     __ATOMIC_RELEASE);
    if (d) p->shm->base.hdr.hsync_score = d->color_locked ? 100u : 80u;
    p->legacy_open = 1u;
}

/* Publish one band.  Returns 1 if a descriptor/event was published, 0 when
 * there was nothing fresh to publish (and !force and !blit_all). */
static inline int strip_pub_band(strip_pub_t *p, fm_cvbs_demod_t *d,
                                 odji_u32 idx, odji_u32 revision,
                                 odji_u32 flags, int blit_all, int force)
{
    if (!p->shm || idx >= p->band_count) return 0;
    odji_u32 row0 = 0, row1 = 0;
    strip_pub_band_rows(p, idx, &row0, &row1);
    if (row1 <= row0) return 0;

    odji_u32 cov[STRIP_PUB_COV_WORDS];
    strip_pub_cov_build(p, d, row0, row1, cov);
    int any = strip_pub_cov_any(cov);
    if (!any && !blit_all && !force) {
        p->bands_empty++;
        return 0;
    }

    strip_pub_legacy_begin(p, d);

    odji_u32 *pixels = (odji_u32 *)(uintptr_t)&p->shm->base.pixels[0];
    uint32_t *fb = (uint32_t *)(uintptr_t)d->fb;
    volatile odji_canvas_strip_band_t *b = &p->shm->strips.bands[idx];
    odji_u32 bseq = odji_canvas_strip_begin(b);

    b->epoch = p->epoch;
    b->field_id = p->current_field_id;
    b->revision = revision;
    b->row0 = row0;
    b->row1 = row1;
    b->flags = flags;
    if (p->std == (int)CVBS_STD_PAL) b->flags |= ODJI_STRIP_FLAG_PAL;
    if (p->parity) b->flags |= ODJI_STRIP_FLAG_PARITY;
    b->geometry = odji_canvas_geometry_pack(p->src_h, p->std, p->parity,
                                             p->par_vshift, p->pq_mode);
    b->ready_us = strip_pub_now(p);
    b->src_rows = (p->processed_max >= 0) ? (odji_u32)p->processed_max : 0u;
    for (odji_u32 i = 0; i < STRIP_PUB_COV_WORDS; i++) b->coverage[i] = cov[i];
    b->reserved[0] = 0u;
    b->reserved[1] = 0u;

    if (blit_all) {
        fm_cvbs_blit_fb_640x360_rows(fb, p->src_h, p->pq_mode, p->par_vshift,
                                     pixels, ODJI_CANVAS_W,
                                     (int)row0, (int)row1);
    } else {
        odji_u32 y = row0;
        while (y < row1) {
            while (y < row1) {
                odji_u32 bit = y - row0;
                if (bit < STRIP_PUB_COV_BITS &&
                    (cov[bit >> 5] & (1u << (bit & 31u)))) break;
                y++;
            }
            odji_u32 run0 = y;
            while (y < row1) {
                odji_u32 bit = y - row0;
                if (bit >= STRIP_PUB_COV_BITS ||
                    !(cov[bit >> 5] & (1u << (bit & 31u)))) break;
                y++;
            }
            if (y > run0)
                fm_cvbs_blit_fb_640x360_rows(fb, p->src_h, p->pq_mode,
                                             p->par_vshift, pixels,
                                             ODJI_CANVAS_W, (int)run0, (int)y);
        }
    }

    odji_canvas_strip_finish(b, bseq);
    p->band_published[idx] = 1u;
    p->band_rev[idx] = revision;
    for (odji_u32 i = 0; i < STRIP_PUB_COV_WORDS; i++)
        p->band_cov[idx][i] = cov[i];
    p->strip_event_seq++;
    odji_canvas_strip_event(&p->shm->base, p->strip_event_seq);
    __atomic_store_n(&p->shm->base.hdr.reserved[6], p->current_field_id,
                     __ATOMIC_RELEASE);
    p->field_published_any = 1u;
    p->bands_published++;
    if (flags & ODJI_STRIP_FLAG_REPAIR) p->bands_repair++;
    return 1;
}

static inline void strip_pub_init(strip_pub_t *p,
                                  volatile odji_canvas_shm_ext_t *shm,
                                  odji_u32 band_count, odji_u32 min_rows,
                                  odji_u32 epoch, strip_pub_now_fn now_fn,
                                  void *now_ctx)
{
    *p = (strip_pub_t){0};
    if (band_count < STRIP_PUB_MIN_BANDS) band_count = STRIP_PUB_MIN_BANDS;
    if (band_count > STRIP_PUB_MAX_BANDS) band_count = STRIP_PUB_MAX_BANDS;
    p->shm = shm;
    p->band_count = band_count;
    p->min_rows = min_rows;
    p->epoch = epoch ? epoch : 1u;
    p->mode = 1u;
    p->signal_db = 0;
    p->hsync_score = 80u;
    p->allow_roll = 0u;
    p->processed_max = -1;
    p->now_us = now_fn;
    p->now_ctx = now_ctx;
    if (!shm) return;

    p->shm->strips.hdr.magic = ODJI_CANVAS_STRIP_MAGIC;
    p->shm->strips.hdr.version = ODJI_CANVAS_STRIP_VERSION;
    p->shm->strips.hdr.band_count = band_count;
    p->shm->strips.hdr.epoch = p->epoch;
    for (odji_u32 i = 0; i < 12u; i++) p->shm->strips.hdr.reserved[i] = 0u;
    for (odji_u32 i = 0; i < ODJI_CANVAS_STRIP_MAX_BANDS; i++) {
        volatile odji_canvas_strip_band_t *b = &p->shm->strips.bands[i];
        odji_u32 bseq = odji_canvas_strip_begin(b);
        b->epoch = 0u;
        b->field_id = 0u;
        b->revision = 0u;
        b->row0 = 0u;
        b->row1 = 0u;
        b->flags = 0u;
        b->geometry = 0u;
        b->ready_us = 0u;
        b->src_rows = 0u;
        for (odji_u32 k = 0; k < 4u; k++) b->coverage[k] = 0u;
        b->reserved[0] = 0u;
        b->reserved[1] = 0u;
        odji_canvas_strip_finish(b, bseq);
    }
    __atomic_store_n(&p->shm->base.hdr.reserved[4], 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&p->shm->base.hdr.reserved[5], 0u, __ATOMIC_RELAXED);
    __atomic_store_n(&p->shm->base.hdr.reserved[6], 0u, __ATOMIC_RELAXED);
    /* Hold the legacy seqlock odd from startup until the first complete good
     * field: old full-frame readers keep their previous frame instead of
     * reading stale pixels from an earlier daemon run, and strip readers wait
     * for the first complete field to seed their shadow canvas. */
    p->legacy_dirty = 0u;
    strip_pub_legacy_begin(p, 0);
    __atomic_store_n(&p->shm->base.hdr.reserved[4],
                     ODJI_CANVAS_STRIP_FEATURE, __ATOMIC_RELEASE);
}

static inline void strip_pub_set_meta(strip_pub_t *p, odji_u32 mode,
                                      odji_u32 freq_mhz, odji_i32 signal_db,
                                      odji_u32 ant_sel, odji_u32 hsync_score,
                                      odji_u32 epoch)
{
    p->mode = mode;
    p->freq_mhz = freq_mhz;
    p->signal_db = signal_db;
    p->ant_sel = ant_sel;
    p->hsync_score = hsync_score;
    if (epoch) p->epoch = epoch;
}

static inline void strip_pub_abort(strip_pub_t *p)
{
    /* Only an abort after provisional pixels were written can make the legacy
     * canvas a mix of fields; an idle startup hold (seq odd, no pixels) is not
     * dirty and must not delay the first rolling field. */
    if (p->legacy_open && p->field_published_any) p->legacy_dirty = 1u;
    p->field_active = 0u;
    p->allow_roll = 0u;
    p->field_published_any = 0u;
}

static inline void strip_pub_field_start(strip_pub_t *p, fm_cvbs_demod_t *d)
{
    if (p->field_active) strip_pub_abort(p);
    p->field_serial++;
    p->current_field_id = p->field_serial;
    p->src_h = (d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX) ? d->out_h : 240;
    p->std = (int)d->detected_std;
    p->parity = d->field_parity;
    p->par_vshift = d->par_vshift;
    p->pq_mode = (int)d->pq_mode;
    p->first_active = d->first_active;
    p->processed_max = -1;
    p->next_band = 0u;
    for (odji_u32 i = 0; i < STRIP_PUB_MAX_BANDS; i++) {
        p->band_published[i] = 0u;
        p->band_rev[i] = 0u;
        for (odji_u32 k = 0; k < STRIP_PUB_COV_WORDS; k++)
            p->band_cov[i][k] = 0u;
    }
    p->allow_roll = (!p->legacy_dirty && d->hsync_locked &&
                     d->rows_last_field >= p->min_rows) ? 1u : 0u;
    p->field_active = 1u;
    p->field_published_any = 0u;
}

static inline void strip_pub_row_at(strip_pub_t *p, fm_cvbs_demod_t *d, int y)
{
    if (!p->field_active) return;
    if (y < 0 || y >= p->src_h) return;
    if (y > p->processed_max) p->processed_max = y;
    /* Rows of a field whose placement became ambiguous are not rolled out. */
    if (!p->allow_roll || !d->hsync_locked || d->gap_events_cur > 1u) return;
    while (p->next_band < p->band_count) {
        odji_u32 row0 = 0, row1 = 0;
        strip_pub_band_rows(p, p->next_band, &row0, &row1);
        int req = fm_cvbs_blit_src_max_row(p->src_h, p->pq_mode, p->par_vshift,
                                           (int)row0, (int)row1);
        if (req < 0 || req > p->processed_max) break;
        if (!strip_pub_band_ready(p, d, row0, row1)) break;
        strip_pub_band(p, d, p->next_band, 0u, ODJI_STRIP_FLAG_PARTIAL, 0, 0);
        p->next_band++;
    }
}

/* Demod-thread wrapper used by tests and non-worker paths. */
static inline void strip_pub_row(strip_pub_t *p, fm_cvbs_demod_t *d)
{
    strip_pub_row_at(p, d, d->cur_line - p->first_active);
}

static inline void strip_pub_field_final(strip_pub_t *p, fm_cvbs_demod_t *d)
{
    int good = (d->hsync_locked && d->rows_last_field >= p->min_rows &&
                d->gap_events_last <= 1u);
    if (!good) {
        if (p->legacy_open && p->field_published_any) p->legacy_dirty = 1u;
        p->field_active = 0u;
        p->allow_roll = 0u;
        p->field_published_any = 0u;
        return;
    }
    if (!p->field_active) {
        p->field_serial++;
        p->current_field_id = p->field_serial;
        p->src_h = (d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX) ? d->out_h : 240;
        p->std = (int)d->detected_std;
        p->parity = d->field_parity;
        p->par_vshift = d->par_vshift;
        p->pq_mode = (int)d->pq_mode;
        p->first_active = d->first_active;
        p->next_band = p->band_count;
        for (odji_u32 i = 0; i < STRIP_PUB_MAX_BANDS; i++) {
            p->band_published[i] = 0u;
            p->band_rev[i] = 0u;
            for (odji_u32 k = 0; k < STRIP_PUB_COV_WORDS; k++)
                p->band_cov[i][k] = 0u;
        }
        p->field_active = 1u;
        p->field_published_any = 0u;
    } else {
        p->src_h = (d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX) ? d->out_h : p->src_h;
    }
    p->processed_max = p->src_h - 1;

    int recovery = p->legacy_dirty ? 1 : 0;
    for (odji_u32 idx = 0; idx < p->band_count; idx++) {
        odji_u32 row0 = 0, row1 = 0;
        strip_pub_band_rows(p, idx, &row0, &row1);
        odji_u32 cov[STRIP_PUB_COV_WORDS];
        strip_pub_cov_build(p, d, row0, row1, cov);
        if (!p->band_published[idx]) {
            if (strip_pub_cov_any(cov) || recovery) {
                strip_pub_band(p, d, idx, 0u, ODJI_STRIP_FLAG_FINAL,
                               recovery, recovery);
            }
        } else if (!strip_pub_cov_equal(cov, p->band_cov[idx])) {
            strip_pub_band(p, d, idx, p->band_rev[idx] + 1u,
                           ODJI_STRIP_FLAG_FINAL | ODJI_STRIP_FLAG_REPAIR,
                           0, 1);
        }
    }

    if (p->legacy_open) {
        odji_u32 ready = strip_pub_now(p);
        p->shm->base.hdr.mode = p->mode;
        p->shm->base.hdr.freq_mhz = p->freq_mhz;
        p->shm->base.hdr.signal_db = p->signal_db;
        p->shm->base.hdr.ant_sel = p->ant_sel;
        p->shm->base.hdr.hsync_score = d->color_locked ? 100u : 80u;
        p->shm->base.hdr.reserved[1] = p->current_field_id;
        __atomic_store_n(&p->shm->base.hdr.reserved[4],
                         ODJI_CANVAS_STRIP_FEATURE, __ATOMIC_RELAXED);
        __atomic_store_n(&p->shm->base.hdr.reserved[5], p->strip_event_seq,
                         __ATOMIC_RELEASE);
        __atomic_store_n(&p->shm->base.hdr.reserved[6], p->current_field_id,
                         __ATOMIC_RELEASE);
        odji_canvas_shm_finish_publish(&p->shm->base, p->base_seq, ready);
        p->legacy_open = 0u;
        p->legacy_dirty = 0u;
    }
    p->field_active = 0u;
    p->allow_roll = 0u;
    p->field_published_any = 0u;
    p->frames_final++;
}

#endif /* ODJI_CANVAS_STRIP_PUB_H */
