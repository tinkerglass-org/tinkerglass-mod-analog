/*
 * canvas_shm.h — shared seqlock canvas for the SDR daemon and mod_sdr_view.
 *
 * Replaces the per-field 921 KB file round-trip (three pwrites on the daemon,
 * a 921 KB pread at 60 Hz in the mod) with one mmap'd fixed-size region:
 * after setup, a publish is plain memory stores and a read is plain memory
 * loads — zero syscalls per field on either side.
 *
 * Layout-compatible with the sdr-canvas.bin "OSDR" header; the seqlock
 * protocol (reserved[0] = 1, odd seq = writer active) is the one
 * sv_read_canvas_fd already speaks. The file path got its memory ordering
 * from the pwrite syscall boundaries; in shared memory the seqlock needs
 * explicit fences, so publish/read use __atomic_thread_fence(RELEASE/ACQUIRE)
 * around the payload (aarch64: dmb ish).
 *
 * Freestanding by design: no includes, no libc — the daemon builds with
 * -nostdinc/-nostdlib and the mod with bionic. Only compiler-provided
 * __atomic builtins are used.
 */
#ifndef ODJI_CANVAS_SHM_H
#define ODJI_CANVAS_SHM_H

typedef unsigned int  odji_u32;
typedef int           odji_i32;

#define ODJI_CANVAS_W 640u
#define ODJI_CANVAS_H 360u
#define ODJI_CANVAS_PIXELS (ODJI_CANVAS_W * ODJI_CANVAS_H)

typedef struct {
    odji_u32 magic;
    odji_u32 w;
    odji_u32 h;
    odji_u32 seq;
    odji_u32 mode;        /* 0=digital, 1=analog, 2=scanning */
    odji_u32 freq_mhz;
    odji_i32 signal_db;
    odji_u32 ant_sel;
    odji_u32 hsync_score;
    odji_u32 reserved[7];
} odji_canvas_hdr_t;

typedef struct {
    odji_canvas_hdr_t hdr;
    odji_u32 pixels[ODJI_CANVAS_PIXELS];
} odji_canvas_shm_t;

_Static_assert(sizeof(odji_canvas_hdr_t) == 64, "canvas header must stay 64 B");
_Static_assert(sizeof(odji_canvas_shm_t) == 64u + ODJI_CANVAS_PIXELS * 4u,
               "canvas shm size drifted");

#define ODJI_CANVAS_MAGIC 0x5244534fu /* "OSDR" */

/* Publish one frame. Fields are written while seq is odd (reader retries),
 * pixels between the odd and even stores, and the even store is the release
 * that makes the whole frame visible. */
static inline void odji_canvas_shm_publish_field(volatile odji_canvas_shm_t *c,
                                           odji_u32 mode, odji_u32 freq_mhz,
                                           odji_i32 signal_db, odji_u32 ant_sel,
                                           odji_u32 hsync_score,
                                           const odji_u32 *pixels, odji_u32 field_id,
                                           odji_u32 ready_us, odji_u32 epoch)
{
    odji_u32 seq = c->hdr.seq;
    seq = (seq | 1u) + 1u;          /* next even value, monotonically growing */

    __atomic_store_n(&c->hdr.seq, seq | 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);

    c->hdr.magic = ODJI_CANVAS_MAGIC;
    c->hdr.w = ODJI_CANVAS_W;
    c->hdr.h = ODJI_CANVAS_H;
    c->hdr.mode = mode;
    c->hdr.freq_mhz = freq_mhz;
    c->hdr.signal_db = signal_db;
    c->hdr.ant_sel = ant_sel;
    c->hdr.hsync_score = hsync_score;
    c->hdr.reserved[0] = 1u;
    c->hdr.reserved[1] = field_id;
    c->hdr.reserved[2] = ready_us; /* low 32 bits of monotonic us */
    c->hdr.reserved[3] = epoch;    /* zero = uninstrumented */
    for (odji_u32 i = 0; i < ODJI_CANVAS_PIXELS; i++) {
        c->pixels[i] = pixels[i];
    }
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&c->hdr.seq, seq, __ATOMIC_RELEASE);
}

/* Split publish for a producer that renders pixels directly into the shm
 * payload (e.g. the raw-IQ daemon blits straight into c->pixels).  Call
 * begin, fill c->pixels, then finish with the completion timestamp.  The
 * seqlock guarantees readers never observe a partially written frame. */
static inline odji_u32 odji_canvas_shm_begin_publish(volatile odji_canvas_shm_t *c,
                                           odji_u32 mode, odji_u32 freq_mhz,
                                           odji_i32 signal_db, odji_u32 ant_sel,
                                           odji_u32 hsync_score, odji_u32 field_id,
                                           odji_u32 epoch)
{
    odji_u32 seq = c->hdr.seq;
    seq = (seq | 1u) + 1u;
    __atomic_store_n(&c->hdr.seq, seq | 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    c->hdr.magic = ODJI_CANVAS_MAGIC;
    c->hdr.w = ODJI_CANVAS_W;
    c->hdr.h = ODJI_CANVAS_H;
    c->hdr.mode = mode;
    c->hdr.freq_mhz = freq_mhz;
    c->hdr.signal_db = signal_db;
    c->hdr.ant_sel = ant_sel;
    c->hdr.hsync_score = hsync_score;
    c->hdr.reserved[0] = 1u;
    c->hdr.reserved[1] = field_id;
    c->hdr.reserved[3] = epoch;
    return seq;
}

static inline void odji_canvas_shm_finish_publish(volatile odji_canvas_shm_t *c,
                                                  odji_u32 seq, odji_u32 ready_us)
{
    c->hdr.reserved[2] = ready_us;
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&c->hdr.seq, seq, __ATOMIC_RELEASE);
}

static inline void odji_canvas_shm_publish(volatile odji_canvas_shm_t *c,
        odji_u32 mode, odji_u32 freq, odji_i32 db, odji_u32 ant,
        odji_u32 hsync, const odji_u32 *pixels)
{
    odji_canvas_shm_publish_field(c, mode, freq, db, ant, hsync, pixels, 0, 0, 0);
}

/* Snap one complete frame.  Returns 0 on a consistent frame, -1 if it could
 * not within `attempts` tries (writer mid-publish).  dst is a plain (RAM)
 * struct: the mod/daemon render side keeps its own copy. */
static inline int odji_canvas_shm_read(volatile const odji_canvas_shm_t *c,
                                       odji_canvas_shm_t *dst, int attempts)
{
    for (int a = 0; a < attempts; a++) {
        odji_u32 s0 = __atomic_load_n(&c->hdr.seq, __ATOMIC_ACQUIRE);
        if ((s0 & 1u) != 0u) continue;               /* writer active */

        odji_canvas_hdr_t h0 = c->hdr;               /* fields + seq, one snap */
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        {
            odji_u32 *__restrict d = dst->pixels;
            const odji_u32 *__restrict sp =
                (const odji_u32 *)(const void *)&c->pixels[0];
            for (odji_u32 i = 0; i < ODJI_CANVAS_PIXELS; i++) d[i] = sp[i];
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        odji_u32 s1 = __atomic_load_n(&c->hdr.seq, __ATOMIC_ACQUIRE);
        if (s1 != s0 || (s1 & 1u) != 0u) continue;   /* torn or new frame */

        dst->hdr = h0;
        return 0;
    }
    return -1;
}


/* ---- Rolling-strip extension (backward compatible append) ----
 *
 * Old readers map only the first sizeof(odji_canvas_shm_t) bytes and keep using
 * hdr.seq exactly as before.  A new daemon advertises the append with
 * hdr.reserved[4] == ODJI_CANVAS_STRIP_FEATURE and publishes per-band
 * descriptors + pixels in place while hdr.seq stays odd for the whole field.
 * Strip-aware readers poll hdr.reserved[5] (strip event serial), read one band
 * descriptor with its own short per-band seqlock, copy only covered rows, and
 * commit them into a shadow canvas.  Legacy full-frame readers are only
 * unblocked at a completed valid field end, so they can never see a mixed
 * field.
 */
#define ODJI_CANVAS_STRIP_FEATURE   1u
#define ODJI_CANVAS_STRIP_MAGIC     0x50525453u /* "STRP" */
#define ODJI_CANVAS_STRIP_VERSION   1u
#define ODJI_CANVAS_STRIP_MAX_BANDS 16u
#define ODJI_CANVAS_STRIP_MAX_ROWS  128u       /* coverage mask width */

/* strip band flags */
#define ODJI_STRIP_FLAG_FINAL       0x0001u
#define ODJI_STRIP_FLAG_REPAIR      0x0002u
#define ODJI_STRIP_FLAG_BLANK       0x0004u
#define ODJI_STRIP_FLAG_PARTIAL     0x0008u
#define ODJI_STRIP_FLAG_PAL         0x0010u
#define ODJI_STRIP_FLAG_PARITY      0x0020u
#define ODJI_STRIP_FLAG_SCRAMBLED   0x0040u

typedef struct {
    odji_u32 magic;
    odji_u32 version;
    odji_u32 band_count;
    odji_u32 epoch;
    odji_u32 reserved[12];
} odji_canvas_strip_hdr_t;

typedef struct {
    odji_u32 seq;          /* per-band seqlock: odd writer active, even stable */
    odji_u32 epoch;
    odji_u32 field_id;     /* monotonic field serial */
    odji_u32 revision;     /* 0 = first publication of band, >0 = repair */
    odji_u32 row0;         /* canvas rows [row0, row1) */
    odji_u32 row1;
    odji_u32 flags;
    odji_u32 geometry;     /* packed src_h/std/parity/vshift/pq_mode */
    odji_u32 ready_us;     /* low 32 bits of CLOCK_MONOTONIC microseconds */
    odji_u32 src_rows;     /* highest source row processed at publish */
    odji_u32 coverage[4];  /* 128-bit fresh-row mask, bit 0 == row0 */
    odji_u32 reserved[2];
} odji_canvas_strip_band_t;

typedef struct {
    odji_canvas_strip_hdr_t hdr;
    odji_canvas_strip_band_t bands[ODJI_CANVAS_STRIP_MAX_BANDS];
} odji_canvas_strip_ext_t;

typedef struct {
    odji_canvas_shm_t base;
    odji_canvas_strip_ext_t strips;
} odji_canvas_shm_ext_t;

_Static_assert(sizeof(odji_canvas_strip_hdr_t) == 64, "strip header must be 64 B");
_Static_assert(sizeof(odji_canvas_strip_band_t) == 64, "strip band must be 64 B");
_Static_assert(sizeof(odji_canvas_strip_ext_t) == 64u + 16u * 64u, "strip ext layout");
_Static_assert(sizeof(odji_canvas_shm_ext_t) ==
               sizeof(odji_canvas_shm_t) + sizeof(odji_canvas_strip_ext_t),
               "extended canvas layout");
_Static_assert((sizeof(odji_canvas_shm_ext_t) & 63u) == 0u, "extended canvas alignment");

static inline odji_u32 odji_canvas_geometry_pack(int src_h, int std, int parity,
                                                 int par_vshift, int pq_mode)
{
    return ((odji_u32)(src_h & 0x1ff)) |
           ((odji_u32)(std & 0x3) << 9) |
           ((odji_u32)(parity & 0x1) << 11) |
           ((odji_u32)(par_vshift & 0x3) << 12) |
           ((odji_u32)(pq_mode & 0x3) << 14);
}

static inline void odji_canvas_geometry_unpack(odji_u32 g, int *src_h, int *std,
                                                int *parity, int *par_vshift,
                                                int *pq_mode)
{
    if (src_h) *src_h = (int)(g & 0x1ffu);
    if (std) *std = (int)((g >> 9) & 0x3u);
    if (parity) *parity = (int)((g >> 11) & 0x1u);
    if (par_vshift) *par_vshift = (int)((g >> 12) & 0x3u);
    if (pq_mode) *pq_mode = (int)((g >> 14) & 0x3u);
}

/* Per-band seqlock begin/finish.  The writer fills descriptor fields and
 * covered rows between the two calls; readers retry if seq changes. */
static inline odji_u32 odji_canvas_strip_begin(volatile odji_canvas_strip_band_t *b)
{
    odji_u32 seq = b->seq;
    seq = (seq | 1u) + 1u;
    __atomic_store_n(&b->seq, seq | 1u, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    return seq;
}

static inline void odji_canvas_strip_finish(volatile odji_canvas_strip_band_t *b,
                                            odji_u32 seq)
{
    __atomic_thread_fence(__ATOMIC_RELEASE);
    __atomic_store_n(&b->seq, seq, __ATOMIC_RELEASE);
}

static inline void odji_canvas_strip_event(volatile odji_canvas_shm_t *base,
                                           odji_u32 event_seq)
{
    __atomic_store_n(&base->hdr.reserved[5], event_seq, __ATOMIC_RELEASE);
}

/* Read one band descriptor + its covered canvas rows into a caller-provided
 * buffer laid out as (row1-row0) x ODJI_CANVAS_W u32.  Returns 0 with a stable
 * snapshot, -1 if torn/invalid/odd.  Only covered rows are copied (uncovered
 * destination rows are untouched). */
static inline int odji_canvas_strip_read_band(
    volatile const odji_canvas_shm_ext_t *c, odji_u32 idx,
    odji_canvas_strip_band_t *desc, odji_u32 *dst_rows)
{
    if (!c || !desc || !dst_rows) return -1;
    if (idx >= ODJI_CANVAS_STRIP_MAX_BANDS) return -1;
    volatile const odji_canvas_strip_band_t *b = &c->strips.bands[idx];
    for (int attempt = 0; attempt < 3; attempt++) {
        odji_u32 s0 = __atomic_load_n(&b->seq, __ATOMIC_ACQUIRE);
        if (s0 & 1u) return -1;
        odji_canvas_strip_band_t d;
        d.seq = s0;
        d.epoch = b->epoch;
        d.field_id = b->field_id;
        d.revision = b->revision;
        d.row0 = b->row0;
        d.row1 = b->row1;
        d.flags = b->flags;
        d.geometry = b->geometry;
        d.ready_us = b->ready_us;
        d.src_rows = b->src_rows;
        for (int i = 0; i < 4; i++) d.coverage[i] = b->coverage[i];
        d.reserved[0] = b->reserved[0];
        d.reserved[1] = b->reserved[1];
        if (d.row0 >= d.row1 || d.row1 > ODJI_CANVAS_H ||
            d.row1 - d.row0 > ODJI_CANVAS_STRIP_MAX_ROWS)
            return -1;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        for (odji_u32 r = d.row0; r < d.row1; r++) {
            odji_u32 bit = r - d.row0;
            if (!(d.coverage[bit >> 5] & (1u << (bit & 31u)))) continue;
            volatile const odji_u32 *src = &c->base.pixels[r * ODJI_CANVAS_W];
            odji_u32 *dst = &dst_rows[(size_t)bit * ODJI_CANVAS_W];
            for (odji_u32 x = 0; x < ODJI_CANVAS_W; x++)
                dst[x] = src[x];
        }
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        odji_u32 s1 = __atomic_load_n(&b->seq, __ATOMIC_ACQUIRE);
        if (s1 != s0 || (s1 & 1u)) continue;
        *desc = d;
        desc->seq = s0;
        return 0;
    }
    return -1;
}

#endif /* ODJI_CANVAS_SHM_H */
