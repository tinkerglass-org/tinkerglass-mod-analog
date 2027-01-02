/*
 * pigeon_raw_path.h — Raw IQ8 USB ingest + host phase conversion + threaded
 * demod/publish path for the Pigeon G2 analog stream.
 *
 * The Pigeon AP0 only copies the 46,080-byte IQ8 halves from the RTA7 ring to
 * USB bulk10; the 64 KiB IQ8 -> FM-S8 phase LUT and the sync-tip extrapolation
 * run here on the E3T A53.  Three host threads split the work across the four
 * E3T cores:
 *   - main:       async bulk10 URB ring -> raw ring, blit + canvas publish, IPC
 *   - converter:  raw ring -> phase ring (LUT + sync-tip extrapolation)
 *   - demod:      phase ring -> fm_cvbs_push_phase_i8() + fb snapshot copy
 * The existing cvbs pixel worker remains the fourth thread.
 */

#ifndef PIGEON_RAW_PATH_H
#define PIGEON_RAW_PATH_H

#include "fm_s8_ap.h"
#include "canvas_strip_pub.h"

#define SYS_futex          98
#define SYS_exit_thread    93

#define RAW_HALF_BYTES     46080U   /* 23,040 complex IQ8 samples */
#define PHASE_HALF_BYTES   23040U
#define RAW_XFER_BYTES     (8U * RAW_HALF_BYTES) /* 368,640 B ~12 ms */
#define PHASE_XFER_BYTES   (2U * PHASE_HALF_BYTES)
#define RAW_USB_NBUFS      32U   /* 32 x 46,080 B = 48 ms in-flight @ 30.7 MB/s */
#define RAW_URB_SZ         RAW_HALF_BYTES /* one Pigeon raw half per URB */
#define RAW_RING_SIZE      (1U << 20U)
#define RAW_RING_MASK      (RAW_RING_SIZE - 1U)
#define PHASE_RING_SIZE    (2U << 20U) /* 2 MiB = 136 ms @ 15.36 MB/s */
#define PHASE_RING_MASK    (PHASE_RING_SIZE - 1U)

#define RAW_SYNC_AMP_NUM   3U
#define RAW_SYNC_AMP_DEN   10U
#define RAW_SYNC_REF_MIN   16U
#define RAW_SYNC_DIFF_Q8   146U     /* (u8)(-110) */
/* Disabled: the R1/G2 sync tip is inside the channel, and the synthetic sync
 * rewrite fires around the RXDFE DC notch (~28 IRE), blacking out active video. */
#define RAW_SYNC_REPAIR    0U

typedef u32 au32 __attribute__((may_alias));
typedef u8  au16_lo __attribute__((may_alias));

static u8  g_host_phase_lut[65536];
static u8  g_raw_urb_buf[RAW_USB_NBUFS][RAW_URB_SZ] __attribute__((aligned(4096)));
static u8  g_raw_ring[RAW_RING_SIZE] __attribute__((aligned(4096)));
static i8  g_phase_ring[PHASE_RING_SIZE] __attribute__((aligned(4096)));
static volatile u32 g_raw_head;
static volatile u32 g_raw_tail;
static volatile u32 g_phase_head;
static volatile u32 g_phase_tail;
static u32 g_conv_prev_phase;
static u8  g_raw_half_tmp[RAW_HALF_BYTES] __attribute__((aligned(64)));
static i8  g_conv_out[RAW_XFER_BYTES] __attribute__((aligned(64)));
static volatile u32 g_raw_stop_flag;
static volatile u32 g_freq_mhz_shared;
static const char *g_raw_odji_dir = ".";
/* Input form for the streaming daemon: 0 = raw IQ8 halves from Pigeon
 * (host converter thread), 1 = already-demodulated FM Phase-I8 bytes from
 * the Pigeon AP0 LUT path (no raw/conv stage, half the USB bytes). */
static u32 g_stream_phase_input;
static u32 g_stream_urb_sz = RAW_URB_SZ;
static u32 g_stream_urb_count = RAW_USB_NBUFS;

static void raw_set_thread_name(const char *name) {
    sc5(167, 15, (i64)name, 0, 0, 0); /* prctl(PR_SET_NAME) */
}

static inline i64 raw_futex_wait(volatile u32 *addr, u32 val) {
    return sc6(SYS_futex, (i64)addr, 128, (i64)val, 0, 0, 0);
}

static inline i64 raw_futex_wake(volatile u32 *addr, u32 n) {
    return sc6(SYS_futex, (i64)addr, 129, (i64)n, 0, 0, 0);
}

static void init_host_phase_lut(void) {
    for (i32 iq = -128; iq < 128; iq++) {
        u32 hi = ((u32)(iq & 0xFF)) << 8;
        u32 ay = (u32)(iq < 0 ? -iq : iq);
        for (i32 ii = -128; ii < 128; ii++) {
            u32 lo = (u32)(ii & 0xFF);
            u32 ax = (u32)(ii < 0 ? -ii : ii);
            u8 ph;
            if ((ax | ay) == 0U) {
                ph = 0U;
            } else {
                u32 a;
                if (ay <= ax) {
                    u32 r = ((ay << 8) + (ax >> 1)) / ax;
                    if (r > 255U) r = 255U;
                    a = odji_atan_q8[r];
                } else {
                    u32 r = ((ax << 8) + (ay >> 1)) / ay;
                    if (r > 255U) r = 255U;
                    a = 64U - odji_atan_q8[r];
                }
                if (ii < 0) a = 128U - a;
                if (iq < 0) a = (256U - a) & 0xFFU;
                ph = (u8)a;
            }
            g_host_phase_lut[hi | lo] = ph;
        }
    }
}

static inline u32 raw_iq8_abs(u32 b) {
    b &= 0xFFU;
    return (b & 0x80U) ? (256U - b) : b;
}

static inline u32 host_lut_or_sync(u32 iq16, u32 *prev, u32 *in_drop,
                                   u32 thr, u32 use_sync) {
    u32 p;
    if (use_sync) {
        u32 ai = raw_iq8_abs(iq16);
        u32 aq = raw_iq8_abs(iq16 >> 8);
        if (ai < thr && aq < thr) {
            *in_drop = 1U;
            p = (*prev + RAW_SYNC_DIFF_Q8) & 0xFFU;
        } else {
            p = g_host_phase_lut[iq16 & 0xFFFFU];
            if (*in_drop) {
                *prev = p;
                *in_drop = 0U;
                return RAW_SYNC_DIFF_Q8;
            }
        }
    } else {
        p = g_host_phase_lut[iq16 & 0xFFFFU];
        *in_drop = 0U;
    }
    u32 d = (p - *prev) & 0xFFU;
    *prev = p;
    return d;
}

static void convert_raw_half_host(const u8 *raw, i8 *out) {
    const au32 *iq32 = (const au32 *)raw;
    u32 ref = 0U;
    const u32 nwords = PHASE_HALF_BYTES >> 1; /* 11520 u32 words = 23040 IQ samples */
    for (u32 w = 0U; w < nwords; w += 8U) {
        u32 ww = iq32[w];
        u32 a;
        a = raw_iq8_abs(ww);       if (a > ref) ref = a;
        a = raw_iq8_abs(ww >> 8);  if (a > ref) ref = a;
        a = raw_iq8_abs(ww >> 16); if (a > ref) ref = a;
        a = raw_iq8_abs(ww >> 24); if (a > ref) ref = a;
    }
    const u32 use_sync = (RAW_SYNC_REPAIR && ref >= RAW_SYNC_REF_MIN) ? 1U : 0U;
    const u32 thr = (ref * RAW_SYNC_AMP_NUM) / RAW_SYNC_AMP_DEN;
    u32 prev = g_conv_prev_phase;
    u32 in_drop = 0U;
    au32 *dst32 = (au32 *)out;
    const u32 n4 = PHASE_HALF_BYTES >> 2;
    for (u32 i = 0U; i < n4; i++) {
        u32 w0 = iq32[i * 2U];
        u32 w1 = iq32[i * 2U + 1U];
        u32 d0 = host_lut_or_sync(w0 & 0xFFFFU, &prev, &in_drop, thr, use_sync);
        u32 d1 = host_lut_or_sync(w0 >> 16,    &prev, &in_drop, thr, use_sync);
        u32 d2 = host_lut_or_sync(w1 & 0xFFFFU, &prev, &in_drop, thr, use_sync);
        u32 d3 = host_lut_or_sync(w1 >> 16,    &prev, &in_drop, thr, use_sync);
        dst32[i] = d0 | (d1 << 8) | (d2 << 16) | (d3 << 24);
    }
    g_conv_prev_phase = prev;
}

typedef struct {
    u32 fields;
    u32 published;
    u32 lock_fields;
    u32 rows;
    u32 rows_interp;
    u32 rows_held;
    u32 color;
    u32 locked;
    u32 pq_level;
    u32 pq_mode;
    i32 pq_snr_db;
    i32 snr_db;
    u32 pq_clicks;
    u32 detected_std;
    u32 vsync_count;
    u32 free_wraps;
    u32 rejected_vsync;
    u32 lines_last;
    u32 vsync_gap;
    u32 gap_events;
    u32 gap_rows_held;
    /* Deletion-repair telemetry (fm_cvbs_demod.h) and field line counts. */
    u32 gap_stat[10];
    u32 gap_len_held;
    u32 gap_on;
    u32 gap_suspend;
    u32 gap_noroom;
    u32 gap_unavailable;
    i32 gap_room[2];
    u32 gap_deficit_hist[4];
    i32 gap_deficit_last;
    u32 line_avg_x100;
    u32 line_field_x100;
    u32 gap_dev_n[2];
    i32 gap_dev_sum[2];
    i32 gap_dev_min[2];
    i32 gap_dev_max[2];
    u32 gap_pos_hist[CVBS_GAP_POS_BINS];
    u32 lines_hist[8];
    u32 field_lines[2];
} demod_snap_t;

static demod_snap_t g_demod_snap;
static volatile u32 g_demod_snap_seq;
static u32 g_fields_seen;
static u32 g_lock_fields_seen;
static volatile u32 g_raw_pub_frames;
static u32 g_gap_repaired_fields;
static u32 g_gap_detected_fields;
static u32 g_gap_ambiguous_fields;
static u32 g_gap_unavailable_fields;
static u32 g_short_missed_fields;
/* Line count of every completed field, relative to the standard's 262/312:
 * [0] < -62, [1] -62..-13, [2] -12..-2, [3] -1, [4] 0, [5] +1, [6] +2,
 * [7] >= +3.  An interlaced source alternates between bins 4 and 5. */
static u32 g_lines_hist[8];
/* Largest phase-ring fill seen since the last status line, in bytes.  The
 * ring is the first buffer to fill when the demodulator falls behind, so a
 * value that stays near one USB batch means no hidden backlog downstream of
 * the sender. */
static volatile u32 g_phase_fill_max;
static volatile odji_canvas_shm_t *g_raw_shm;
static volatile odji_canvas_shm_ext_t *g_raw_shm_ext;
static strip_pub_t g_raw_pub;
static u32 g_raw_strip_bands;
static u32 g_raw_field_epoch;
static u8 g_conv_stack[65536] __attribute__((aligned(16)));
static u8 g_demod_stack[98304] __attribute__((aligned(16)));
static u32 g_raw_cmd_freq;
static u32 g_raw_cmd_tick;
static u32 g_raw_bench_sec;
static volatile u32 g_win_bytes;
static u8 g_status_stack[32768] __attribute__((aligned(16)));
static void write_status_file_raw(const char *dir, u32 freq_mhz, const demod_snap_t *snap,
                                  u32 fps, u32 kbps, u32 status_mono_ms, u32 epoch,
                                  u32 lock_duty_pct);

/* Keep the USB reaper, demod and pixel worker on separate E3T cores with
 * real-time priorities; the display app and observers stay elsewhere so a
 * single-core Pigeon spin sender cannot starve the demodulator. */
static void raw_set_rt(i32 prio) {
#if defined(__aarch64__)
    struct { i32 sched_priority; } sp;
    sp.sched_priority = prio;
    sc3(119, 0, 1, (i64)&sp); /* sched_setscheduler(0, SCHED_FIFO, &sp) */
#else
    (void)prio;
#endif
}

static void raw_pin_cpu(int cpu) {
#if defined(__aarch64__)
    u64 mask = 1ULL << (u32)cpu;
    sc3(122, 0, 8, (i64)&mask); /* sched_setaffinity(0, 8, &mask) */
#else
    (void)cpu;
#endif
}

static void raw_set_nice(i32 prio) {
#if defined(__aarch64__)
    sc3(140, 0, 0, prio); /* setpriority(PRIO_PROCESS, 0, prio) */
#else
    (void)prio;
#endif
}

static void demod_snap_write(void) {
    u32 s = __atomic_load_n(&g_demod_snap_seq, __ATOMIC_RELAXED);
    __atomic_store_n(&g_demod_snap_seq, s + 1U, __ATOMIC_RELAXED);
    __atomic_thread_fence(__ATOMIC_RELEASE);
    g_demod_snap.fields = g_demod.frames_completed;
    g_demod_snap.published = __atomic_load_n(&g_raw_pub_frames, __ATOMIC_RELAXED);
    g_demod_snap.gap_unavailable = g_gap_unavailable_fields;
    g_demod_snap.lock_fields = g_lock_fields_seen;
    g_demod_snap.rows = g_demod.rows_last_field;
    g_demod_snap.rows_interp = g_demod.rows_interp;
    g_demod_snap.rows_held = g_demod.rows_held;
    g_demod_snap.color = (u32)(g_demod.color_locked ? 1 : 0);
    g_demod_snap.locked = (u32)(g_demod.hsync_locked ? 1 : 0);
    g_demod_snap.pq_level = (u32)g_demod.pq_level;
    g_demod_snap.pq_mode = (u32)g_demod.pq_mode;
    g_demod_snap.pq_snr_db = g_demod.pq_snr_db;
    g_demod_snap.snr_db = g_demod.est_snr_db;
    g_demod_snap.pq_clicks = g_demod.pq_last_clicks;
    g_demod_snap.detected_std = (u32)g_demod.detected_std;
    g_demod_snap.vsync_count = g_demod.vsync_count;
    g_demod_snap.free_wraps = g_demod.free_wraps;
    g_demod_snap.rejected_vsync = g_demod.rejected_vsync;
    g_demod_snap.lines_last = (u32)g_demod.lines_last_field;
    g_demod_snap.vsync_gap = g_demod.vsync_gap_samples;
    g_demod_snap.gap_events = (u32)g_demod.gap_events_last;
    g_demod_snap.gap_rows_held = (u32)g_demod.rows_gap_held;
    g_demod_snap.gap_stat[0] = g_demod.gap_stat_cand;
    g_demod_snap.gap_stat[1] = g_demod.gap_stat_confirmed;
    g_demod_snap.gap_stat[2] = g_demod.gap_stat_cross;
    g_demod_snap.gap_stat[3] = g_demod.gap_stat_late;
    g_demod_snap.gap_stat[4] = g_demod.gap_stat_rephase;
    g_demod_snap.gap_stat[5] = g_demod.gap_stat_ambig;
    g_demod_snap.gap_stat[6] = g_demod.gap_stat_early;
    g_demod_snap.gap_stat[7] = g_demod.gap_stat_refuted;
    g_demod_snap.gap_stat[8] = g_demod.gap_stat_unverified;
    g_demod_snap.gap_stat[9] = g_demod.gap_stat_fuse;
    g_demod_snap.gap_len_held = g_demod.gap_stat_len;
    g_demod_snap.gap_on = (u32)(g_demod.gap_repair_on ? 1 : 0);
    g_demod_snap.gap_suspend = (u32)g_demod.gap_suspend;
    g_demod_snap.gap_noroom = (u32)g_demod.gap_noroom;
    g_demod_snap.gap_room[0] = (i32)fm_cvbs_gap_room(&g_demod, 0);
    g_demod_snap.gap_room[1] = (i32)fm_cvbs_gap_room(&g_demod, 1);
    for (u32 i = 0; i < 4U; i++)
        g_demod_snap.gap_deficit_hist[i] = g_demod.gap_deficit_hist[i];
    g_demod_snap.gap_deficit_last = g_demod.gap_deficit_last;
    g_demod_snap.line_avg_x100 = g_demod.line_avg_x100;
    g_demod_snap.line_field_x100 =
        (u32)(fm_cvbs_field_line_samples(&g_demod) * 100.0f + 0.5f);
    for (u32 i = 0; i < 2U; i++) {
        g_demod_snap.gap_dev_n[i] = g_demod.gap_dev_n[i];
        g_demod_snap.gap_dev_sum[i] = g_demod.gap_dev_sum[i];
        g_demod_snap.gap_dev_min[i] = g_demod.gap_dev_min[i];
        g_demod_snap.gap_dev_max[i] = g_demod.gap_dev_max[i];
    }
    for (u32 i = 0; i < CVBS_GAP_POS_BINS; i++)
        g_demod_snap.gap_pos_hist[i] = g_demod.gap_pos_hist[i];
    for (u32 i = 0; i < 8U; i++) g_demod_snap.lines_hist[i] = g_lines_hist[i];
    g_demod_snap.field_lines[0] = g_demod.field_lines_par[0];
    g_demod_snap.field_lines[1] = g_demod.field_lines_par[1];
    __atomic_store_n(&g_demod_snap_seq, s + 2U, __ATOMIC_RELEASE);
}

static void demod_snap_read(demod_snap_t *out) {
    for (;;) {
        u32 s1 = __atomic_load_n(&g_demod_snap_seq, __ATOMIC_ACQUIRE);
        if (s1 & 1U) continue;
        *out = g_demod_snap;
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        u32 s2 = __atomic_load_n(&g_demod_snap_seq, __ATOMIC_ACQUIRE);
        if (s1 == s2) return;
    }
}

/* Publish immediately from the demod thread at the exact field boundary:
 * blit directly into the shared-memory pixel payload under the odd seqlock
 * window, then stamp completion time and release the even seq.  This removes
 * the full-frame fb copy, the 2-slot field FIFO, the staging canvas copy, and
 * any USB-main-thread publish latency. */
static int raw_submit_urb(int ufd, u32 slot, u32 seq) {
    struct usbdevfs_urb *u = &g_urbs[slot];
    memset(u, 0, sizeof(*u));
    u->type = USBDEVFS_URB_TYPE_BULK;
    u->endpoint = PIGEON_BULK_EP_IN;
    u->buffer = g_raw_urb_buf[slot];
    u->buffer_length = (int)g_stream_urb_sz;
    u->usercontext = (void *)(u64)slot;
    g_urb_seq[slot] = seq;
    g_urb_actual[slot] = 0U;
    if (sc3(SYS_ioctl, ufd, (i64)USBDEVFS_SUBMITURB, (i64)u) < 0) return -1;
    g_urb_state[slot] = 1U;
    return 0;
}

static void raw_publish_direct(const fm_cvbs_demod_t *d) {
    volatile odji_canvas_shm_t *shm = g_raw_shm;
    if (!shm) return;
    int h = d->out_h > 0 ? d->out_h : 240;
    if (h > CVBS_OUT_H_MAX) h = CVBS_OUT_H_MAX;
    odji_u32 seq = odji_canvas_shm_begin_publish(
        shm, 1U, g_freq_mhz_shared, (odji_i32)d->est_snr_db, 0U,
        d->color_locked ? 100U : 80U, d->frames_completed, g_raw_field_epoch);
    uint32_t *dst = (uint32_t *)(uintptr_t)&shm->pixels[0];
    fm_cvbs_blit_fb_640x360(d->fb, h, (int)d->pq_mode, d->par_vshift,
                            dst, ODJI_CANVAS_W);
    odji_canvas_shm_finish_publish(shm, seq, mono_us());
    if (d->gap_events_last == 1u)
        __atomic_fetch_add(&g_gap_repaired_fields, 1U, __ATOMIC_RELAXED);
    __atomic_fetch_add(&g_raw_pub_frames, 1U, __ATOMIC_RELAXED);
}

static odji_u32 raw_strip_now(void *ctx) {
    (void)ctx;
    return mono_us();
}

/* Pixel-worker row hook: rolling bands are converted and blitted off the
 * demod thread, immediately after the worker wrote the source rows. */
static void raw_row_hook(void *ctx, fm_cvbs_demod_t *d, int y) {
    (void)ctx;
    strip_pub_row_at(&g_raw_pub, d, y);
}

/* Demod publication hook: converts completed rows/fields into rolling bands. */
static void raw_pub_hook(void *ctx, fm_cvbs_demod_t *d, int event) {
    (void)ctx;
    switch (event) {
    case FM_CVBS_PUB_FIELD_START:
        g_raw_pub.min_rows = g_min_rows;
        strip_pub_set_meta(&g_raw_pub, 1U, g_freq_mhz_shared,
                           (odji_i32)d->est_snr_db, 0U,
                           d->color_locked ? 100U : 80U, g_raw_field_epoch);
        strip_pub_field_start(&g_raw_pub, d);
        break;
    case FM_CVBS_PUB_ROW_DONE:
        /* Rows are published from raw_row_hook after the pixel worker wrote
         * them, so the demod thread stays free for sample processing. */
        break;
    case FM_CVBS_PUB_FIELD_FINAL:
        g_raw_pub.min_rows = g_min_rows;
        strip_pub_set_meta(&g_raw_pub, 1U, g_freq_mhz_shared,
                           (odji_i32)d->est_snr_db, 0U,
                           d->color_locked ? 100U : 80U, g_raw_field_epoch);
        if (d->gap_events_last == 1u && d->hsync_locked &&
            d->rows_last_field >= g_min_rows)
            __atomic_fetch_add(&g_gap_repaired_fields, 1U, __ATOMIC_RELAXED);
        strip_pub_field_final(&g_raw_pub, d);
        __atomic_store_n(&g_raw_pub_frames, g_raw_pub.frames_final,
                         __ATOMIC_RELAXED);
        break;
    case FM_CVBS_PUB_ABORT:
        strip_pub_abort(&g_raw_pub);
        break;
    default:
        break;
    }
}

static __attribute__((used, noreturn)) void raw_conv_entry(void) {
    raw_set_thread_name("raw_conv");
    init_host_phase_lut();
    u32 raw_tail = 0U;
    for (;;) {
        u32 raw_head = __atomic_load_n(&g_raw_head, __ATOMIC_ACQUIRE);
        u32 avail = raw_head - raw_tail;
        if (avail < RAW_HALF_BYTES) {
            raw_futex_wait(&g_raw_head, raw_head);
            continue;
        }
        u32 n_half = avail / RAW_HALF_BYTES;
        if (n_half > 2U) n_half = 2U; /* <=3 ms converter batch */
        u32 ph_head = __atomic_load_n(&g_phase_head, __ATOMIC_RELAXED);
        u32 ph_tail = __atomic_load_n(&g_phase_tail, __ATOMIC_ACQUIRE);
        u32 ph_used = ph_head - ph_tail;
        u32 room = (PHASE_RING_SIZE - ph_used) / PHASE_HALF_BYTES;
        if (room == 0U) {
            raw_futex_wait(&g_phase_tail, ph_tail);
            continue;
        }
        if (n_half > room) n_half = room;
        for (u32 k = 0U; k < n_half; k++) {
            u32 idx = raw_tail & RAW_RING_MASK;
            const u8 *src;
            if (idx + RAW_HALF_BYTES <= RAW_RING_SIZE) {
                src = &g_raw_ring[idx];
            } else {
                u32 first = RAW_RING_SIZE - idx;
                memcpy(g_raw_half_tmp, &g_raw_ring[idx], first);
                memcpy(g_raw_half_tmp + first, &g_raw_ring[0], RAW_HALF_BYTES - first);
                src = g_raw_half_tmp;
            }
            convert_raw_half_host(src, g_conv_out + k * PHASE_HALF_BYTES);
            raw_tail += RAW_HALF_BYTES;
        }
        u32 ph_bytes = n_half * PHASE_HALF_BYTES;
        u32 out_idx = ph_head & PHASE_RING_MASK;
        if (out_idx + ph_bytes <= PHASE_RING_SIZE) {
            memcpy(&g_phase_ring[out_idx], g_conv_out, ph_bytes);
        } else {
            u32 first = PHASE_RING_SIZE - out_idx;
            memcpy(&g_phase_ring[out_idx], g_conv_out, first);
            memcpy(&g_phase_ring[0], g_conv_out + first, ph_bytes - first);
        }
        __atomic_store_n(&g_phase_head, ph_head + ph_bytes, __ATOMIC_RELEASE);
        __atomic_store_n(&g_raw_tail, raw_tail, __ATOMIC_RELEASE);
        raw_futex_wake(&g_phase_head, 1U);
        raw_futex_wake(&g_raw_tail, 1U);
    }
}

static __attribute__((used, noreturn)) void raw_demod_entry(void) {
    raw_set_thread_name("raw_demod");
    raw_pin_cpu(2);
    raw_set_nice(-20);
    raw_set_rt(60);
    u32 tail = 0U;
    u32 seq = 1U;
    u32 last_fields = 0U;
    u32 idle_since = 0U;
    u32 gap_reset = 0U;
    for (;;) {
        u32 head = __atomic_load_n(&g_phase_head, __ATOMIC_ACQUIRE);
        u32 avail = head - tail;
        if (avail > __atomic_load_n(&g_phase_fill_max, __ATOMIC_RELAXED))
            __atomic_store_n(&g_phase_fill_max, avail, __ATOMIC_RELAXED);
        if (avail < 512U) {
            u32 now = mono_us();
            if (avail == 0U) {
                if (idle_since == 0U) {
                    idle_since = now | 1U;
                } else if (!gap_reset && (u32)(now - idle_since) > 4000U) {
                    fm_cvbs_flush_fb(&g_demod);
                    fm_cvbs_reset_line(&g_demod);
                    last_fields = g_demod.frames_completed;
                    seq += 2U;
                    gap_reset = 1U;
                    demod_snap_write();
                }
            } else {
                idle_since = 0U;
            }
            raw_futex_wait(&g_phase_head, head);
            continue;
        }
        idle_since = 0U;
        gap_reset = 0U;
        u32 n = avail;
        if (n > PHASE_XFER_BYTES) n = PHASE_XFER_BYTES;
        u32 idx = tail & PHASE_RING_MASK;
        u32 contig = PHASE_RING_SIZE - idx;
        if (n > contig) n = contig;
        uint32_t used = 0U;
        int fields_done = fm_cvbs_push_phase_i8_until_field(
            &g_demod, (const i8 *)&g_phase_ring[idx], n, seq++, &used);
        if (used == 0U) continue;
        tail += used;
        __atomic_store_n(&g_phase_tail, tail, __ATOMIC_RELEASE);
        raw_futex_wake(&g_phase_tail, 1U);

        if (fields_done > 0) {
            u32 dfields = (u32)fields_done;
            last_fields = g_demod.frames_completed;
            g_fields_seen += dfields;
            /* Catch transient repair outages between one-second status reads. */
            if (!g_demod.gap_repair_on || g_demod.gap_suspend || g_demod.gap_noroom)
                g_gap_unavailable_fields += dfields;
            if (g_demod.hsync_locked) g_lock_fields_seen += dfields;
            {
                int rel = g_demod.lines_last_field -
                          ((g_demod.detected_std == CVBS_STD_PAL) ? 312 : 262);
                u32 bin = rel < -62 ? 0U : rel < -12 ? 1U : rel < -1 ? 2U
                        : rel >= 3 ? 7U : (u32)(rel + 4);
                g_lines_hist[bin]++;
            }
            if (g_demod.gap_events_last == 1u)
                __atomic_fetch_add(&g_gap_detected_fields, 1U, __ATOMIC_RELAXED);
            else if (g_demod.gap_events_last > 1u)
                __atomic_fetch_add(&g_gap_ambiguous_fields, 1U, __ATOMIC_RELAXED);
            else if (g_demod.lines_last_field >= 200 &&
                     g_demod.lines_last_field < 250) {
                __atomic_fetch_add(&g_short_missed_fields, 1U, __ATOMIC_RELAXED);
            }
            if (!g_raw_strip_bands &&
                g_demod.hsync_locked && g_demod.rows_last_field >= g_min_rows) {
                u32 now_pub = mono_us();
                if (demod_should_publish(&g_demod, now_pub)) {
                    raw_publish_direct(&g_demod);
                    g_good_last_pub_us = now_pub;
                } else {
                    g_good_dropped++;
                }
            }
            demod_snap_write();
        } else if (g_demod.frames_completed != last_fields) {
            last_fields = g_demod.frames_completed;
            demod_snap_write();
        }
        if ((++g_raw_cmd_tick & 63U) == 0U) {
            int stop_req = 0;
            poll_cmd_file(g_raw_odji_dir, &g_demod, &g_raw_cmd_freq, &stop_req);
            g_freq_mhz_shared = g_raw_cmd_freq;
            if (stop_req) {
                g_raw_stop_flag = 1U;
                sc1(SYS_exit_thread, 0);
            }
        }
    }
}

static __attribute__((naked)) i64 raw_spawn_conv(i64 flags, void *top) {
    __asm__ volatile("mov x8, #220\n"
                     "svc 0\n"
                     "cbz x0, raw_conv_entry\n"
                     "ret\n");
}

static __attribute__((naked)) i64 raw_spawn_demod(i64 flags, void *top) {
    __asm__ volatile("mov x8, #220\n"
                     "svc 0\n"
                     "cbz x0, raw_demod_entry\n"
                     "ret\n");
}

static __attribute__((used, noreturn)) void raw_status_entry(void) {
    raw_set_thread_name("raw_status");
    struct timespec t_last = {0, 0}, t_start = {0, 0};
    sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&t_start);
    t_last = t_start;
    u32 last_pub_sec = 0U, last_fields = 0U, last_lock_fields = 0U;
    u32 total_bytes = 0U;
    /* Poll the stop flag a few times a second; only touch files on a second
     * boundary, off the USB reaper thread. */
    struct timespec ts = {0, 200000000};
    while (!g_raw_stop_flag) {
        sc2(SYS_nanosleep, (i64)&ts, 0);
        if (g_raw_stop_flag) break;
        struct timespec now_ts = {0, 0};
        sc2(SYS_clock_gettime, CLOCK_MONOTONIC, (i64)&now_ts);
        if (now_ts.tv_sec <= t_last.tv_sec) continue;
        i64 dt_ns = (now_ts.tv_sec - t_last.tv_sec) * 1000000000LL +
                    (now_ts.tv_nsec - t_last.tv_nsec);
        u64 dt_ms = (dt_ns > 1000000LL) ? (u64)(dt_ns / 1000000LL) : 1000ULL;
        u32 win = __atomic_exchange_n(&g_win_bytes, 0U, __ATOMIC_RELAXED);
        total_bytes += win;
        u32 raw_kbps = (u32)(((u64)win * 1000ULL) / dt_ms);
        u32 eq_kbps = g_stream_phase_input ? raw_kbps : (raw_kbps / 2U);
        demod_snap_t snap;
        demod_snap_read(&snap);
        u32 status_mono_ms = (u32)((u64)now_ts.tv_sec * 1000ULL +
                                   (u64)now_ts.tv_nsec / 1000000ULL);
        u32 fps = snap.published - last_pub_sec;
        last_pub_sec = snap.published;
        u32 dfields = snap.fields - last_fields;
        u32 dlock = snap.lock_fields - last_lock_fields;
        last_fields = snap.fields;
        last_lock_fields = snap.lock_fields;
        u32 lock_duty_pct = dfields ? (dlock * 100U) / dfields : 0U;
        t_last = now_ts;

        write_status_file_raw(g_raw_odji_dir, g_freq_mhz_shared, &snap, fps, eq_kbps,
                              status_mono_ms, g_raw_field_epoch, lock_duty_pct);
        log_str("[pigeon_sdr] raw fps="); log_u32(fps);
        log_str(" total="); log_u32(snap.published);
        log_str(" fields="); log_u32(snap.fields);
        log_str(" lock_duty="); log_u32(lock_duty_pct);
        log_str(" kBps="); log_u32(eq_kbps);
        log_str(" raw_kBps="); log_u32(raw_kbps);
        log_str(" lock="); log_u32(snap.locked);
        log_str(" color="); log_u32(snap.color);
        log_str(" vsync="); log_u32(snap.vsync_count);
        log_str(" fw="); log_u32(snap.free_wraps);
        log_str(" gap="); log_u32(snap.vsync_gap);
        log_str(" rows="); log_u32(snap.rows);
        log_str(" strips="); log_u32(g_raw_pub.bands_published);
        log_str(" srepair="); log_u32(g_raw_pub.bands_repair);
        log_str(" MB="); log_u32(total_bytes >> 20);
        log_str("\n");

        if (g_raw_bench_sec > 0U &&
            (u32)(now_ts.tv_sec - t_start.tv_sec) >= g_raw_bench_sec)
            g_raw_stop_flag = 1U;
    }
    sc1(SYS_exit_thread, 0);
    __builtin_unreachable();
}

static __attribute__((naked)) i64 raw_spawn_status(i64 flags, void *top) {
    __asm__ volatile("mov x8, #220\n"
                     "svc 0\n"
                     "cbz x0, raw_status_entry\n"
                     "ret\n");
}

static void write_status_file_raw(const char *dir, u32 freq_mhz, const demod_snap_t *snap,
                                  u32 fps, u32 kbps, u32 status_mono_ms, u32 epoch,
                                  u32 lock_duty_pct) {
    char path[256], tmp[256], buf[2048];
    path_join(path, sizeof(path), dir, "analog.status");
    path_join(tmp, sizeof(tmp), dir, "analog.status.tmp");
    const char *std_s = (snap->detected_std == CVBS_STD_NTSC) ? "ntsc"
                        : (snap->detected_std == CVBS_STD_PAL) ? "pal" : "auto";
    char *p = buf, *end = buf + sizeof(buf) - 1U;
    p = append_str(p, end, "mode=ANALOG\ndie=pigeon\nfreq_mhz=");
    p = append_u32(p, end, freq_mhz);
    p = append_str(p, end, "\nstd=");
    p = append_str(p, end, std_s);
    p = append_str(p, end, "\nfps=");
    p = append_u32(p, end, fps);
    p = append_str(p, end, "\nmbps=");
    p = append_u32(p, end, kbps / 1000U);
    p = append_str(p, end, ".");
    p = append_u32(p, end, (kbps % 1000U) / 100U);
    p = append_str(p, end, "\ncolor=");
    p = append_u32(p, end, snap->color);
    p = append_str(p, end, "\nrows=");
    p = append_u32(p, end, snap->rows);
    p = append_str(p, end, "\nsnr_db=");
    p = append_i32(p, end, snap->snr_db);
    p = append_str(p, end, "\nlocked=");
    p = append_u32(p, end, snap->locked);
    p = append_str(p, end, "\npq=");
    p = append_str(p, end, pq_mode_str((cvbs_pq_mode_t)snap->pq_mode));
    p = append_str(p, end, "\npq_level=");
    p = append_u32(p, end, snap->pq_level);
    p = append_str(p, end, "\npq_snr_db=");
    p = append_i32(p, end, snap->pq_snr_db);
    p = append_str(p, end, "\npq_clicks=");
    p = append_u32(p, end, snap->pq_clicks);
    p = append_str(p, end, "\nfields=");
    p = append_u32(p, end, snap->fields);
    p = append_str(p, end, "\npublished=");
    p = append_u32(p, end, snap->published);
    p = append_str(p, end, "\nstatus_mono_ms=");
    p = append_u32(p, end, status_mono_ms);
#if defined(ODJI_G2_FAST_BLIT) && ODJI_G2_FAST_BLIT
    p = append_str(p, end, "\nfast_blit=1");
#else
    p = append_str(p, end, "\nfast_blit=0");
#endif
    p = append_str(p, end, "\nrows_interp=");
    p = append_u32(p, end, snap->rows_interp);
    p = append_str(p, end, "\nrows_held=");
    p = append_u32(p, end, snap->rows_held);
    p = append_str(p, end, "\nepoch=");
    p = append_u32(p, end, epoch);
    p = append_str(p, end, "\nlock_duty_pct=");
    p = append_u32(p, end, lock_duty_pct);
    p = append_str(p, end, "\ngood_gate=");
    p = append_u32(p, end, g_good_gate);
    p = append_str(p, end, "\ngood_snr=");
    p = append_i32(p, end, g_good_min_pq_snr);
    p = append_str(p, end, "\ngood_dropped=");
    p = append_u32(p, end, g_good_dropped);
    p = append_str(p, end, "\nvsync=");
    p = append_u32(p, end, snap->vsync_count);
    p = append_str(p, end, "\nfree_wraps=");
    p = append_u32(p, end, snap->free_wraps);
    p = append_str(p, end, "\nrejected_vsync=");
    p = append_u32(p, end, snap->rejected_vsync);
    p = append_str(p, end, "\nlines_last=");
    p = append_u32(p, end, snap->lines_last);
    p = append_str(p, end, "\nvsync_gap=");
    p = append_u32(p, end, snap->vsync_gap);
    p = append_str(p, end, "\ngap_events=");
    p = append_u32(p, end, snap->gap_events);
    p = append_str(p, end, "\ngap_rows_held=");
    p = append_u32(p, end, snap->gap_rows_held);
    p = append_str(p, end, "\ngap_repaired=");
    p = append_u32(p, end, __atomic_load_n(&g_gap_repaired_fields, __ATOMIC_RELAXED));
    p = append_str(p, end, "\ngap_detected=");
    p = append_u32(p, end, __atomic_load_n(&g_gap_detected_fields, __ATOMIC_RELAXED));
    p = append_str(p, end, "\ngap_ambiguous=");
    p = append_u32(p, end, __atomic_load_n(&g_gap_ambiguous_fields, __ATOMIC_RELAXED));
    p = append_str(p, end, "\nshort_missed=");
    p = append_u32(p, end, __atomic_load_n(&g_short_missed_fields, __ATOMIC_RELAXED));
    /* switch state, and fields left of a self-imposed suspension */
    p = append_str(p, end, "\ngap_repair=");
    p = append_u32(p, end, snap->gap_on);
    p = append_str(p, end, "\ngap_suspend=");
    p = append_u32(p, end, snap->gap_suspend);
    /* 1: this camera's line length leaves a class window too little room
     * (gap_room_* below), so the repair stands down to the legacy path */
    p = append_str(p, end, "\ngap_noroom=");
    p = append_u32(p, end, snap->gap_noroom);
    p = append_str(p, end, "\ngap_unavailable=");
    p = append_u32(p, end, snap->gap_unavailable);
    /* cand,confirmed,cross,late,rephase,ambiguous,early,refuted,unverified,fuse */
    p = append_str(p, end, "\ngap_stat=");
    for (u32 i = 0; i < 10U; i++) {
        if (i) p = append_str(p, end, ",");
        p = append_u32(p, end, snap->gap_stat[i]);
    }
    /* fields not published because their line count was two or more lines
     * off the clean count of their parity (repair on) */
    p = append_str(p, end, "\ngap_len_held=");
    p = append_u32(p, end, snap->gap_len_held);
    /* short field intervals: ~1.5 ms, ~2.0 ms, ~3.0 ms, other */
    p = append_str(p, end, "\ngap_deficit=");
    for (u32 i = 0; i < 4U; i++) {
        if (i) p = append_str(p, end, ",");
        p = append_u32(p, end, snap->gap_deficit_hist[i]);
    }
    p = append_str(p, end, "\ngap_deficit_last=");
    p = append_i32(p, end, snap->gap_deficit_last);
    /* deficits within 100 samples of 23,040 / 30,720, as their deviation
     * from it: count,mean,min,max */
    for (u32 i = 0; i < 2U; i++) {
        const u32 n = snap->gap_dev_n[i];
        p = append_str(p, end, i ? "\ngap_dev_2ms=" : "\ngap_dev_1p5ms=");
        p = append_u32(p, end, n);
        p = append_str(p, end, ",");
        p = append_i32(p, end, n ? snap->gap_dev_sum[i] / (i32)n : 0);
        p = append_str(p, end, ",");
        p = append_i32(p, end, n ? snap->gap_dev_min[i] : 0);
        p = append_str(p, end, ",");
        p = append_i32(p, end, n ? snap->gap_dev_max[i] : 0);
    }
    /* mean line length x100: from H intervals (0 until 4096 lines were
     * averaged) and from the last clean field interval, which the rooms
     * use; then the room in samples around a nominal deletion before its H
     * edges leave the phase window: 2.0 ms +14 and 1.5 ms +36 at 976.10
     * samples per line.  With either below FM_GAP_ROOM_MIN the repair
     * stands down (gap_noroom=1). */
    p = append_str(p, end, "\nline_avg=");
    p = append_u32(p, end, snap->line_avg_x100);
    p = append_str(p, end, "\nline_field=");
    p = append_u32(p, end, snap->line_field_x100);
    p = append_str(p, end, "\ngap_room_2ms=");
    p = append_i32(p, end, snap->gap_room[1]);
    p = append_str(p, end, "\ngap_room_1p5ms=");
    p = append_i32(p, end, snap->gap_room[0]);
    /* where in a 1.5 ms capture half the first shifted edge fell */
    p = append_str(p, end, "\ngap_pos=");
    for (u32 i = 0; i < CVBS_GAP_POS_BINS; i++) {
        if (i) p = append_str(p, end, ",");
        p = append_u32(p, end, snap->gap_pos_hist[i]);
    }
    /* field line counts around 262/312: <-62,-62..-13,-12..-2,-1,0,+1,+2,>=+3 */
    p = append_str(p, end, "\nlines_hist=");
    for (u32 i = 0; i < 8U; i++) {
        if (i) p = append_str(p, end, ",");
        p = append_u32(p, end, snap->lines_hist[i]);
    }
    p = append_str(p, end, "\nfield_lines=");
    p = append_u32(p, end, snap->field_lines[0]);
    p = append_str(p, end, ",");
    p = append_u32(p, end, snap->field_lines[1]);
    {
        /* tenths of a millisecond of stream queued ahead of the demodulator */
        u32 fill = __atomic_exchange_n(&g_phase_fill_max, 0U, __ATOMIC_RELAXED);
        u32 fs = g_demod.sample_rate_hz ? g_demod.sample_rate_hz : 15360000U;
        u32 ms10 = (u32)(((u64)fill * 10000ULL) / fs);
        p = append_str(p, end, "\nring_ms_max=");
        p = append_u32(p, end, ms10 / 10U);
        p = append_str(p, end, ".");
        p = append_u32(p, end, ms10 % 10U);
    }
    p = append_str(p, end, "\n");
    *p = '\0';

    int fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)tmp, O_WRONLY | O_CREAT | O_TRUNC, 0666);
    if (fd >= 0) {
        sc3(SYS_write, fd, (i64)buf, (i64)(p - buf));
        sc1(SYS_close, fd);
        sc4(SYS_renameat, AT_FDCWD, (i64)tmp, AT_FDCWD, (i64)path);
    }
}

static int run_raw_daemon(const char *usb_path, const char *odji_dir,
                          u32 freq_mhz, u32 bench_sec, cvbs_std_t std,
                          cvbs_pq_mode_t pq_mode, u32 chroma_pct,
                          cvbs_deemph_t deemph_mode, cvbs_despiker_t despiker_mode,
                          int ntsc_setup, u32 strip_bands,
                          int phase_input, u32 sample_rate, int enable_color) {
    raw_pin_cpu(0);
    g_stream_phase_input = (u32)(phase_input ? 1 : 0);
    /* Phase-mode URB size must be a multiple of the 1024-byte SuperSpeed
     * max packet: 46,080 B = 45 packets = 2 phase halves at 15.36 MSPS.  A
     * 23,040-byte buffer ends mid-packet and makes the host controller
     * complete the URB with -EOVERFLOW (babble). */
    g_stream_urb_sz = g_stream_phase_input ? 46080U : RAW_URB_SZ;
    /* 32 deep in both paths: 96 ms of 15.36 MB/s phase stream fits in the
     * host URB ring and the 2 MiB phase ring, absorbing E3T scheduler/IO
     * hiccups without backpressuring Pigeon's USB writer. */
    g_stream_urb_count = g_stream_phase_input ? 32U : RAW_USB_NBUFS;
    g_raw_odji_dir = odji_dir;
    g_raw_cmd_freq = freq_mhz;
    g_freq_mhz_shared = freq_mhz;
    g_raw_bench_sec = bench_sec;
    g_win_bytes = 0U;
    g_raw_stop_flag = 0U;
    g_raw_head = g_raw_tail = g_phase_head = g_phase_tail = 0U;
    g_raw_pub_frames = 0U;
    g_gap_repaired_fields = 0U;
    g_gap_detected_fields = 0U;
    g_gap_ambiguous_fields = 0U;
    g_gap_unavailable_fields = 0U;
    g_short_missed_fields = 0U;
    g_raw_strip_bands = strip_bands;
    g_raw_shm = 0;
    g_raw_shm_ext = 0;
    g_demod_snap_seq = 0U;
    g_fields_seen = g_lock_fields_seen = 0U;
    g_conv_prev_phase = 0U;
    g_raw_cmd_tick = 0U;

#ifdef ODJI_CVBS_WORKER
    int worker_ok = cvbs_start_worker();
    log_str("[pigeon_sdr] raw neon_worker=");
    log_u32((u32)(worker_ok ? 1 : 0));
    log_str("\n");
#endif

    char shmp[256];
    path_join(shmp, sizeof(shmp), odji_dir, "sdr-canvas.shm");
    int shm_fd = (int)sc4(SYS_openat, AT_FDCWD, (i64)shmp, O_RDWR | O_CREAT, 0666);
    if (shm_fd < 0) { log_str("open sdr-canvas.shm failed\n"); return 2; }
    const i64 shm_size = g_raw_strip_bands
        ? (i64)sizeof(odji_canvas_shm_ext_t) : (i64)sizeof(odji_canvas_shm_t);
    sc2(SYS_ftruncate, shm_fd, shm_size);
    i64 shm_map = sc6(SYS_mmap, 0, shm_size,
                      PROT_RW, MAP_SHARED, shm_fd, 0);
    if (shm_map < 0 && shm_map > -4096) { log_str("mmap sdr-canvas.shm failed\n"); return 3; }
    volatile odji_canvas_shm_t *shm = (volatile odji_canvas_shm_t *)shm_map;
    g_raw_shm = shm;
    g_raw_field_epoch = mono_us() | 1U;

    fm_cvbs_init(&g_demod, sample_rate, enable_color);
    fm_cvbs_set_std(&g_demod, std);
    fm_cvbs_set_pq_mode(&g_demod, pq_mode);
    fm_cvbs_set_chroma_pct(&g_demod, chroma_pct);
    fm_cvbs_set_deemph(&g_demod, deemph_mode);
    fm_cvbs_set_despiker(&g_demod, despiker_mode);
    fm_cvbs_set_ntsc_setup(&g_demod, ntsc_setup);
    /* Reconstructed clipped-sync phase streams can make dark active pixels
     * look like 32.3 us VBI pulses; that falsely blanked 40-50 active rows per
     * field on G2.  Disable VBI blanking by default on this path. */
    fm_cvbs_set_vbi_blank(&g_demod, 0);
    /* The 2.0 ms / 1.5 ms sample deletions are a property of this capture
     * path; the repair is off in the shared demodulator by default.
     * analog.cmd "gaprepair off" returns to the pre-repair sync path. */
    fm_cvbs_set_gap_repair(&g_demod, 1);
    fm_cvbs_temporal_attach(&g_demod, g_temporal_prev, 0);
    log_str("[pigeon_sdr] temporal=off hold=off\n");
    if (g_raw_strip_bands) {
        volatile odji_canvas_shm_ext_t *ext =
            (volatile odji_canvas_shm_ext_t *)shm_map;
        g_raw_shm_ext = ext;
        strip_pub_init(&g_raw_pub, ext, g_raw_strip_bands, g_min_rows,
                       g_raw_field_epoch, raw_strip_now, 0);
        fm_cvbs_set_pub_hook(&g_demod, raw_pub_hook, 0);
        fm_cvbs_set_row_hook(&g_demod, raw_row_hook, 0);
        log_str("[pigeon_sdr] strips="); log_u32(g_raw_strip_bands);
        log_str(" bands/field, shm="); log_u32((u32)sizeof(odji_canvas_shm_ext_t));
        log_str("\n");
    } else {
        fm_cvbs_set_pub_hook(&g_demod, 0, 0);
        fm_cvbs_set_row_hook(&g_demod, 0, 0);
        log_str("[pigeon_sdr] strips=off (full-field mode)\n");
    }
    demod_snap_write();

    int ufd = (int)sc4(SYS_openat, AT_FDCWD, (i64)usb_path, O_RDWR, 0);
    if (ufd < 0) { log_str("open usb devnode failed\n"); return 4; }
    u32 iface = PIGEON_BULK_IFACE;
    if (sc3(SYS_ioctl, ufd, (i64)USBDEVFS_CLAIMINTERFACE, (i64)&iface) < 0) {
        log_str("claim interface 10 failed\n");
        sc1(SYS_close, ufd);
        return 5;
    }

    u32 submit_seq = 0U, head_seq = 0U;
    for (u32 s = 0U; s < g_stream_urb_count; s++) {
        g_urb_state[s] = 0U;
        if (raw_submit_urb(ufd, s, submit_seq++) < 0) {
            log_str("initial SUBMITURB failed\n");
            goto raw_out;
        }
    }

    if (!g_stream_phase_input) {
        if (raw_spawn_conv(0x50f00, g_conv_stack + sizeof(g_conv_stack)) <= 0) {
            log_str("spawn converter failed\n");
            goto raw_out;
        }
    }
    if (raw_spawn_demod(0x50f00, g_demod_stack + sizeof(g_demod_stack)) <= 0) {
        log_str("spawn demod failed\n");
        goto raw_out;
    }
    if (raw_spawn_status(0x50f00, g_status_stack + sizeof(g_status_stack)) <= 0) {
        log_str("spawn status failed\n");
        goto raw_out;
    }
    raw_set_rt(40);

    log_str(g_stream_phase_input ? "[pigeon_sdr] phase-I8 stream ("
                                 : "[pigeon_sdr] raw IQ8 path (");
    log_u32(g_stream_urb_count);
    log_str("x"); log_u32(g_stream_urb_sz);
    log_str(" B, ep 0x8b) live -> sdr-canvas.shm\n");

    while (!g_raw_stop_flag) {
        int did_work = 0;

        /* 1. Reap completed URBs; keep payload in its slot until FIFO order. */
        for (;;) {
            struct usbdevfs_urb *r = NULL;
            i64 rc = sc3(SYS_ioctl, ufd, (i64)USBDEVFS_REAPURBNDELAY, (i64)&r);
            if (rc == 0 && r) {
                did_work = 1;
                u32 slot = (u32)(u64)r->usercontext;
                if (slot < RAW_USB_NBUFS) {
                    if (r->status < 0) {
                        log_str("[pigeon_sdr] URB error\n");
                        g_raw_stop_flag = 1U;
                        break;
                    }
                    g_urb_actual[slot] = (r->actual_length > 0) ? (u32)r->actual_length : 0U;
                    g_urb_state[slot] = 2U;
                }
                continue;
            }
            if (rc < 0 && rc != -EAGAIN_ && rc != -EINTR_) {
                log_str("[pigeon_sdr] REAPURB fatal\n");
                g_raw_stop_flag = 1U;
            }
            break;
        }
        /* 2. Consume only the next FIFO sequence; out-of-order URBs wait in
         * their slots so sample bytes can never swap order. */
        for (;;) {
            u32 hslot = head_seq & (g_stream_urb_count - 1U);
            if (g_urb_state[hslot] != 2U || g_urb_seq[hslot] != head_seq) break;
            did_work = 1;
            u32 n = g_urb_actual[hslot];
            if (n > 0U) {
                const u8 *ubuf = &g_raw_urb_buf[hslot][0];
                if (g_stream_phase_input) {
                    if (n > PHASE_RING_SIZE) n = PHASE_RING_SIZE;
                    u32 head = __atomic_load_n(&g_phase_head, __ATOMIC_RELAXED);
                    u32 tail = __atomic_load_n(&g_phase_tail, __ATOMIC_ACQUIRE);
                    while ((head - tail) + n > PHASE_RING_SIZE) {
                        raw_futex_wait(&g_phase_tail, tail);
                        tail = __atomic_load_n(&g_phase_tail, __ATOMIC_ACQUIRE);
                    }
                    u32 idx = head & PHASE_RING_MASK;
                    if (idx + n <= PHASE_RING_SIZE) {
                        memcpy(&g_phase_ring[idx], ubuf, n);
                    } else {
                        u32 first = PHASE_RING_SIZE - idx;
                        memcpy(&g_phase_ring[idx], ubuf, first);
                        memcpy(&g_phase_ring[0], ubuf + first, n - first);
                    }
                    __atomic_store_n(&g_phase_head, head + n, __ATOMIC_RELEASE);
                    raw_futex_wake(&g_phase_head, 1U);
                } else {
                    if (n > RAW_RING_SIZE) n = RAW_RING_SIZE;
                    u32 head = __atomic_load_n(&g_raw_head, __ATOMIC_RELAXED);
                    u32 tail = __atomic_load_n(&g_raw_tail, __ATOMIC_ACQUIRE);
                    while ((head - tail) + n > RAW_RING_SIZE) {
                        raw_futex_wait(&g_raw_tail, tail);
                        tail = __atomic_load_n(&g_raw_tail, __ATOMIC_ACQUIRE);
                    }
                    u32 idx = head & RAW_RING_MASK;
                    if (idx + n <= RAW_RING_SIZE) {
                        memcpy(&g_raw_ring[idx], ubuf, n);
                    } else {
                        u32 first = RAW_RING_SIZE - idx;
                        memcpy(&g_raw_ring[idx], ubuf, first);
                        memcpy(&g_raw_ring[0], ubuf + first, n - first);
                    }
                    __atomic_store_n(&g_raw_head, head + n, __ATOMIC_RELEASE);
                    raw_futex_wake(&g_raw_head, 1U);
                }
                __atomic_fetch_add(&g_win_bytes, n, __ATOMIC_RELAXED);
            }
            g_urb_state[hslot] = 0U;
            if (raw_submit_urb(ufd, hslot, submit_seq++) < 0) {
                log_str("[pigeon_sdr] resubmit URB failed\n");
                g_raw_stop_flag = 1U;
                break;
            }
            head_seq++;
        }

        if (!did_work) {
            /* Sleep briefly instead of spinning: sched_yield on an idle core
             * still burned ~70 % of a CPU in syscalls.  Measured on this E3T
             * kernel, nanosleep(100 us) wakes in ~180 us on average, well
             * inside the 32-URB (96 ms) queue and USB 3 ms URB cadence. */
            struct timespec idle_ts = {0, 100000};
            sc2(SYS_nanosleep, (i64)&idle_ts, 0);
        }
    }

raw_out:
    for (u32 s = 0U; s < g_stream_urb_count; s++) {
        if (g_urb_state[s] == 1U) {
            sc3(SYS_ioctl, ufd, (i64)USBDEVFS_DISCARDURB, (i64)&g_urbs[s]);
        }
    }
    sc3(SYS_ioctl, ufd, (i64)USBDEVFS_RELEASEINTERFACE, (i64)&iface);
    sc1(SYS_close, ufd);
    sc2(SYS_munmap, shm_map, shm_size);
    sc1(SYS_close, shm_fd);
    return 0;
}

#endif /* PIGEON_RAW_PATH_H */
