/*
 * fm_cvbs_demod.h — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Designed for DJI Goggles N3 / G3 internal Sparrow2 SDR I/Q streams
 * (15.36 MSPS @ bw_code=4 or 7.68 MSPS @ bw_code=3, int16 or int8 I/Q)
 * running directly on the E3T ARM64 CPU with zero external dependencies.
 *
 * Pipeline:
 *   1. Amplitude-independent FM discriminator: fast_atan2(I[n-1]*Q[n] - Q[n-1]*I[n],
 *      I[n-1]*I[n] + Q[n-1]*Q[n]) — built-in hard limiter immune to multipath fading.
 *   2. Selectable FM phase-impulse despiker (neighbor-relative 1.3 rad or legacy
 *      absolute clicker) followed by selectable CCIR Rec. 405-1 1st-order shelf
 *      de-emphasis (NTSC/PAL/AUTO) and the baseband low-pass.
 *   3. Adaptive sync-tip (0 IRE) / peak-white (100 IRE) clamping — immune to
 *      +/-500 kHz LO frequency offset and VTX deviation spread (3-6 MHz).
 *   4. Flywheel H-sync PLL + integrated V-sync broad-pulse detector (auto NTSC/PAL).
 *   5. 640-pixel active line sampler + optional quadrature chroma demodulator
 *      with automatic color-killer under noisy long-range FPV SNR.
 */

#ifndef ODJI_FM_CVBS_DEMOD_H
#define ODJI_FM_CVBS_DEMOD_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef ODJI_CVBS_WORKER
int cvbs_start_worker(void);
#endif

#define CVBS_OUT_W      640
#define CVBS_OUT_H_MAX  288   /* 240 active lines NTSC, 288 active lines PAL (single field) */
#define CVBS_DESPIKE_THR 1.3f   /* neighbor-relative phase-impulse threshold, rad/sample */
#define CVBS_DESPIKE_THR_SHARP 2.4f   /* sharp path: preserve large legitimate chroma peaks */

/* Lines held while the field position is unknown (a capture window may start anywhere
 * inside a field).  One 16 ms N3 window is ~251 NTSC lines and ~250 PAL lines, so 128
 * was too small: any window whose first V-sync arrived late overflowed and discarded
 * the whole batch.  Size for a full PAL field plus margin. */
#define CVBS_STAGE_LINES 352
/* Short sample-deletion repair: provisional flywheel rows kept per event, and
 * the telemetry histogram of where a deletion lands inside a capture half. */
#define CVBS_GAP_SUSPECT_MAX 12
#define CVBS_GAP_POS_BINS    12
/* Least room, in samples, that each phase window must leave around a
 * nominal deletion at the measured line length for the repair to engage; see
 * fm_cvbs_gap_room().  A synthetic 28 dB source still repaired with 2
 * samples of room and stopped at 1. */
#define FM_GAP_ROOM_MIN      4
/* With the repair on, a field in which no deletion was placed is published
 * only if its line count is within this many lines of the clean count of its
 * parity. */
#define FM_GAP_LEN_TOL       1

typedef enum {
    CVBS_STD_AUTO = 0,
    CVBS_STD_NTSC = 1,   /* 525i / 59.94 Hz, 15734.26 Hz H-rate, 3.579545 MHz chroma */
    CVBS_STD_PAL  = 2    /* 625i / 50.00 Hz, 15625.00 Hz H-rate, 4.433619 MHz chroma */
} cvbs_std_t;

typedef enum {
    CVBS_PQ_SHARP  = 0,  /* legacy unfiltered notch + causal chroma (baseline) */
    CVBS_PQ_AUTO   = 1,  /* adaptive PQ: detail recovery, zero-phase chroma, flywheel, steady black, declick, adaptive denoise */
    CVBS_PQ_RESCUE = 2   /* max noise suppression + clean monochrome */
} cvbs_pq_mode_t;

/* CCIR Rec. 405-1 FM video de-emphasis mode.  AUTO follows the detected or
 * forced NTSC/PAL standard.  OFF bypasses the shelf (synthetic fixtures). */
typedef enum {
    CVBS_DEEMPH_OFF  = 0,
    CVBS_DEEMPH_NTSC = 1,
    CVBS_DEEMPH_PAL  = 2,
    CVBS_DEEMPH_AUTO = 3
} cvbs_deemph_t;

/* FM phase-impulse despiker: legacy absolute threshold clicker, neighbor-
 * relative 1.3 rad impulse replacement, or off. */
typedef enum {
    CVBS_DESPIKER_OFF      = 0,
    CVBS_DESPIKER_LEGACY   = 1,
    CVBS_DESPIKER_NEIGHBOR = 2,
    CVBS_DESPIKER_IMPULSE  = 3  /* phase-I8 adjacent opposite-step pair filter */
} cvbs_despiker_t;

/* Publication hook for latency-sensitive consumers (rolling strips).
 * The demodulator calls it synchronously on its sample-processing thread.
 * FM_CVBS_PUB_FIELD_START is emitted after a V-sync has installed the next
 * field's geometry/parity/vshift; FM_CVBS_PUB_ROW_DONE after decode of the
 * line whose row slot is d->cur_line - d->first_active (the NEON pixel worker
 * may still have that row queued -- call fm_cvbs_flush_fb() before reading fb);
 * FM_CVBS_PUB_FIELD_FINAL inside finish_rows() after interpolation and before
 * coverage is cleared; FM_CVBS_PUB_ABORT on capture gaps/resets or a free-run
 * wrap.  Hooks are inert when NULL, so existing callers are unchanged. */
typedef struct fm_cvbs_demod_t fm_cvbs_demod_t;
typedef enum {
    FM_CVBS_PUB_FIELD_START = 1,
    FM_CVBS_PUB_ROW_DONE    = 2,
    FM_CVBS_PUB_FIELD_FINAL = 3,
    FM_CVBS_PUB_ABORT       = 4
} fm_cvbs_pub_event_t;
typedef void (*fm_cvbs_pub_hook_t)(void *ctx, fm_cvbs_demod_t *d, int event);

struct fm_cvbs_demod_t {
    /* Configuration */
    uint32_t sample_rate_hz;   /* e.g. 15360000 or 7680000 */
    int      enable_color;     /* 1 = quadrature chroma + color killer, 0 = luma only */
    int      invert_fm;        /* 0 = standard FPV (sync = lower freq), 1 = inverted */
    cvbs_std_t force_std;      /* CVBS_STD_AUTO, NTSC, or PAL */

    /* Discriminator state */
    int32_t  prev_i;
    int32_t  prev_q;
    float    lpf_y;
    float    lpf_alpha;
    float    sync_lpf;         /* dedicated ~500 kHz sync-separator LPF (LM1881-style) */
    float    sync_lpf_alpha;
    float    sync_int;         /* leaky sync-pulse width integrator (noise/click immune) */

    /* Alternative discriminator (D32-R2 style, ported from C5VRX): phase
     * difference quantized to 32 sectors (pi/16 step) without atan2, plus
     * click suppression — a step larger than any video carrier can make in
     * one sample is held at the last good value instead of injected. */
    int      disc_mode;        /* 0 = fast_atan2f (default), 1 = D32-R2 */
    float    click_thr;        /* |df| above this is a click (mode 1) */
    float    disc_prev;        /* last accepted df (click hold) */
    int      disc_prev_ok;     /* 1 once disc_prev is valid */

    /* CCIR Rec. 405-1 FM video de-emphasis shelf and FM phase-impulse despiker */
    cvbs_deemph_t   deemph_mode;     /* requested mode (default AUTO) */
    int             deemph_active;   /* 1 = shelf enabled at this sample rate */
    int             deemph_bypass;   /* 1 = requested but unsupported sample rate */
    float           deemph_b0, deemph_b1, deemph_a1;
    float           deemph_x1, deemph_y1;
    cvbs_despiker_t despiker_mode;   /* default NEIGHBOR */
    float           desp_p0, desp_p1;
    int             desp_count;      /* 0..2 neighbor history samples */

    /* Adaptive baseband level tracking (in discriminator radians/sample) */
    float    sync_level;       /* tracks 0 IRE sync tip */
    float    white_level;      /* tracks 100 IRE peak white */
    float    level_init;
    float    sync_thr_locked;  /* smoothed 20 IRE sync/blanking midpoint when locked */

    /* Sync detector & flywheel PLL state */
    float    nom_line_samples; /* nominal samples per line (976.21 NTSC / 983.04 PAL @ 15.36M) */
    float    line_pos;         /* sample offset inside current line [0 .. nom_line_samples) */
    int      in_sync;          /* currently below sync threshold */
    int      sync_run;         /* consecutive samples below sync threshold */
    int      hsync_locked;     /* 1 = flywheel PLL locked to H-sync phase, 0 = acquiring */
    int      missed_hsync;     /* consecutive free-run lines without H-sync */
    int      vsync_armed;      /* prevents re-triggering V-sync during same vertical interval */
    int      vsync_cooldown;   /* lines until next V-sync allowed */
    int      cur_line;         /* current line index within field */
    int      lines_last_field; /* detected lines in previous field (for NTSC/PAL auto) */
    cvbs_std_t detected_std;

    /* Interlaced field phase, in *samples* since the last V-sync.
     *
     * A PAL field is 312.5 lines and an NTSC field 262.5, so a whole-line counter
     * cannot represent the field: carrying `cur_line % 312` across a gap loses
     * half a line per field.  The authoritative position is therefore a sample
     * phase that a capture gap advances by the exact number of missing samples;
     * `cur_line` is derived from it (`field_phase / nom_line_samples`), and
     * `field_parity` says which field of the frame it belongs to.  Half-lines are
     * the natural unit for the model: half_line = field_phase / (nom/2), 625 per
     * PAL frame and 525 per NTSC frame. */
    float    field_phase;      /* phase at phase_pos, in samples */
    uint64_t phase_pos;
    float    field_period;     /* 312.5 (PAL) / 262.5 (NTSC) * nom_line_samples */
    int      field_parity;     /* 0 = first field of the frame, 1 = second */
    int      gap_lines;        /* lines predicted across the last gap (telemetry) */
    /* Short sample-deletion repair (G2 capture path).  A contiguous 2.0 ms
     * (30,720 sample) pause or one dropped 1.5 ms (23,040 sample) capture
     * half removes 31.47 / 23.60 NTSC lines: the H-sync grid jumps by the
     * fractional line and every later scanline lands 31 / 23 rows too high.
     *
     * An off-grid edge inside one of the two phase windows is only a
     * candidate.  The deletion is confirmed by a second edge one line later
     * at the same phase with no on-grid edge in between, so a single false
     * sync edge (or picture content that crosses the sync level on every
     * line) changes nothing.  Rows painted by the free-running flywheel while
     * the decision is pending are provisional and are undone on confirmation.
     *
     * A confirmed deletion is checked a second time when its field ends: the
     * field interval has to be short by the same amount.  If it is not, the
     * edges were not a deletion and the field is marked ambiguous (not
     * published).  A deletion-sized deficit that cannot be placed costs two
     * fields.  After three such events within 50 fields the repair suspends
     * itself for 600 fields and the legacy path (one field per deletion)
     * runs meanwhile.
     *
     * The windows are fractions of a line, the deletions a fixed number of
     * samples, so the source's line rate moves the residue: at 15.36 MSPS
     * the 2.0 ms class needs a line of 975.64..978.13 samples (about -1950
     * to +590 ppm around nominal NTSC), the 1.5 ms class 973.92..977.64.
     * Above the 2.0 ms window the residue approaches half a line, where the
     * shifted H-syncs look like the vertical interval's half-line pulses
     * (exactly so for a 60.00 Hz camera, +1000 ppm).  The line length is
     * measured from the clean field interval, and unless both windows keep
     * FM_GAP_ROOM_MIN samples of room around a nominal deletion the repair
     * stands down to the legacy path (gap_noroom).
     *
     * NTSC only: the PAL residuals (0.25 / 0.44 line) collide with the normal
     * lock window, so PAL keeps the pre-repair behaviour.
     *
     * Off by default: the two deletion sizes are a property of the G2 capture
     * path, and the demodulator is shared with the G3/N3 daemons.  With the
     * switch off the sync path is the pre-repair one. */
    int      gap_repair_on;    /* runtime switch; see fm_cvbs_set_gap_repair() */
    uint8_t  gap_events_cur;   /* this field: 0 none, 1 one placed deletion, 2 ambiguous */
    uint8_t  gap_events_last;  /* same, for the last completed field */
    uint8_t  gap_cand_cls;     /* pending candidate class (0 = none) */
    uint8_t  gap_rephase;      /* next confirmed jump only re-phases the flywheel */
    uint8_t  gap_sus_n;        /* provisional flywheel rows held below */
    uint8_t  edge_defer;       /* early edge waiting for the full H-sync width */
    uint8_t  edge_prev_inc;    /* the last accepted H edge advanced the line index */
    uint8_t  sh_valid;         /* the grid from before an early edge is still held */
    uint8_t  vsync_virtual;    /* last field boundary was inferred, not seen */
    uint8_t  gap_event_cls;    /* class of the H-edge-confirmed deletion in this field */
    uint16_t gap_fuse;         /* leaky count of deletions the field interval disowned */
    uint16_t gap_commit_line;  /* 1 + flywheel line at which an on-grid edge last turned
                                * provisional rows into picture rows; 0 = not in this field */
    uint16_t gap_suspend;      /* fields left until a tripped repair re-arms */
    uint8_t  gap_noroom;       /* the measured line length leaves a class window
                                * less than FM_GAP_ROOM_MIN samples: legacy path */
    uint16_t rows_gap_held;    /* rows in last field filled from history */
    uint16_t rows_gap_held_cur;/* ... in current field */
    uint16_t field_lines_par[2]; /* clean line count of a field, by its parity */
    uint16_t field_lines_cand[2];/* a count two or more lines off that, seen once;
                                  * taken as the reference on its second sighting */
    float    vph_clean[2];     /* clean V-sync flywheel phase, by the new field's parity */
    float    gap_cand_line_pos;/* flywheel position of the candidate edge */
    float    edge_prev_pos;    /* flywheel position just before the last accepted edge */
    float    sh_pos0;          /* held grid: flywheel position at sh_t0 ... */
    int32_t  sh_line;          /* ... and the line that was in progress */
    uint64_t sh_t0;            /* sample position of the early edge */
    uint64_t gap_cand_pos;     /* sample position of the candidate edge */
    /* Telemetry: monotonic counters since init. */
    uint32_t gap_stat_cand;      /* off-grid edges that entered a phase window */
    uint32_t gap_stat_confirmed; /* confirmed deletions (line index shifted) */
    uint32_t gap_stat_cross;     /* ... of which closed a field without its V-sync */
    uint32_t gap_stat_late;      /* deletions placed from the V-sync deficit */
    uint32_t gap_stat_rephase;   /* re-phases without a line shift */
    uint32_t gap_stat_ambig;     /* fields marked ambiguous */
    uint32_t gap_stat_early;     /* early edges followed provisionally */
    uint32_t gap_stat_refuted;   /* ... that the old grid later disowned */
    uint32_t gap_stat_unverified;/* confirmed deletions the field interval did not show */
    uint32_t gap_stat_fuse;      /* times the repair suspended itself */
    uint32_t gap_stat_len;       /* fields held because their line count was off */
    /* Short field intervals by size, counted whether or not they were
     * repaired: [0] ~1.5 ms, [1] ~2.0 ms, [2] ~3.0 ms, [3] any other. */
    uint32_t gap_deficit_hist[4];
    int32_t  gap_deficit_last;   /* last field-interval deficit, in samples */
    /* Deficits within 100 samples of a nominal deletion, as their deviation
     * from it ([0] 1.5 ms, [1] 2.0 ms): count, sum, smallest, largest.  The
     * phase windows leave only +14 samples of room above 2.0 ms; this is how
     * to see where a unit's real deletions sit. */
    uint32_t gap_dev_n[2];
    int32_t  gap_dev_sum[2];
    int16_t  gap_dev_min[2];
    int16_t  gap_dev_max[2];
    uint32_t gap_pos_hist[CVBS_GAP_POS_BINS]; /* candidate position modulo one 1.5 ms half */
    /* Rows decoded on a missed H-sync since the last accepted edge.  If the
     * missed edges turn out to be a sample deletion, these rows mix pre- and
     * post-gap samples: the history row each one overwrote is restored and
     * the hole fill replaces it. */
    int16_t  gap_sus_y[CVBS_GAP_SUSPECT_MAX];
    uint8_t  gap_sus_par[CVBS_GAP_SUSPECT_MAX];
    uint8_t  gap_sus_written[CVBS_GAP_SUSPECT_MAX];
    uint8_t  gap_sus_hist_ok[CVBS_GAP_SUSPECT_MAX];
    uint8_t  gap_sus_valid[CVBS_GAP_SUSPECT_MAX];
    uint8_t  gap_sus_held[CVBS_GAP_SUSPECT_MAX];
    uint32_t gap_sus_hist[CVBS_GAP_SUSPECT_MAX][CVBS_OUT_W];
    uint32_t gap_sus_fb[CVBS_GAP_SUSPECT_MAX][CVBS_OUT_W];

    /* Current line scratch buffer (max 2048 samples @ 30.72 MSPS) */
    float    line_buf[2048];
    float    raw_buf[2048];    /* un-filtered baseband for linear de-click & sync-tip noise meter */
    int      line_len;
    int      line_has_raw;     /* 1 when process_baseband_sample populated raw_buf */
    float    last_good_bb;
    uint32_t pq_line_clicks;

    /* Picture Quality engine configuration & adaptive state (clean-room MIT DSP) */
    cvbs_pq_mode_t pq_mode;    /* CVBS_PQ_AUTO (default), SHARP, or RESCUE */
    float    chroma_scale;     /* user chroma saturation multiplier (0.10 .. 2.00) */
    int      ntsc_setup;       /* 1 = subtract 7.5 IRE NTSC setup, 0 = zero-setup FPV */
    int      declick_on;       /* 1 = linear FM click suppression in AUTO/RESCUE */
    float    pq_click_thr;     /* click threshold in rad/sample */

    /* Sync-tip noise meter & asymmetric per-field PQ levels */
    float    pq_noise_acc;
    uint32_t pq_noise_lines;
    uint32_t pq_field_clicks;
    uint32_t pq_last_clicks;
    float    pq_snr_db;
    int      pq_level;         /* 0..256 (0 >= 34 dB clean, 256 <= 18 dB noisy) */
    int      pq_col_fade;      /* 0..256 (0 >= 12 dB full color, 256 <= 5 dB mono) */
    int      pq_seen_field;

    /* Steady field-median black & video-span reference (reduces line brightness flicker) */
    float    sb_blk_grp[5], sb_blk_med[64], sb_blk_held;
    float    sb_spn_grp[5], sb_spn_med[64], sb_spn_held;
    uint32_t sb_count;
    int      sb_ready;

    /* 2nd-order free-running subcarrier burst flywheel + PAL V-switch */
    float    bf_mc[2], bf_ms[2], bf_turn;
    uint64_t bf_mstart[2], bf_last_start;
    int      bf_mvalid[2], bf_cls;
    int      bf_vote, bf_bad, bf_locked;
    int      bf_line_frame;    /* 0 = free-running subcarrier, 1 = H-sync-locked line frame */
    float    bf_lmc[2], bf_lms[2];
    int      bf_lmvalid[2], bf_lvote;
    float    bf_amp_ema;
    float    pal_prev_c, pal_prev_s;
    uint64_t pal_prev_start;
    int      pal_prev_valid, pal_sw;
    uint64_t cur_line_start_pos;

    /* Vertical 1-row state for edge-aware chroma & luma denoise (scalar path) */
    float    pq_prev_u[CVBS_OUT_W], pq_prev_v[CVBS_OUT_W];
    int      pq_prev_c_row;
    uint32_t pq_prev_c_field;
    float    pq_prev_y[CVBS_OUT_W];
    int      pq_prev_y_row;
    uint32_t pq_prev_y_field;

    /* Optional temporal filter + lost-line hold (clean-room port of the
     * Tinkerglass calm/hold_lost_lines ideas).  The caller supplies a
     * zero-initialised buffer of 2 * CVBS_OUT_H_MAX * CVBS_OUT_W ARGB pixels
     * through fm_cvbs_temporal_attach(); NULL disables both. */
    uint32_t *tf_prev;
    int      tf_on;
    int      hold_lost_on;
    uint8_t  tf_valid[2][CVBS_OUT_H_MAX];
    uint8_t  tf_held[2][CVBS_OUT_H_MAX];

    /* Interlaced field-parity stabilizer for sub-line vertical blit */
    int      par_prev, par_alt_votes, par_const_votes, par_vshift;

    /* Precomputed 7-tap Gaussian horizontal luma LPF (levels 1..8, symmetric 4 taps) */
    float    pq_lpf_taps[9][4];

    /* Output framebuffer (ARGB8888, 640 x active_h) */
    uint32_t fb[CVBS_OUT_W * CVBS_OUT_H_MAX];
    int      out_h;            /* 240 for NTSC, 288 for PAL */

    /* Line placement across capture-window boundaries.
     * A window starts mid-field, so lines decoded before its first V-sync cannot be
     * addressed by row yet.  They are staged and placed backwards from that V-sync. */
    int      line_unplaced;    /* 1 = current line has no known row yet */
    int      resync;           /* 1 = accept the next H-sync edge at any phase */
    /* The first line that completes after a gap started in the middle of the
     * previous window's signal, so its first samples are sync/blanking rather
     * than picture.  It is dropped instead of written to a known-good row. */
    int      skip_line;
    int      stage_head;       /* next ring slot */
    int      stage_n;          /* staged lines, 0 .. CVBS_STAGE_LINES */
    int      stage_lost;       /* 1 = ring overflowed; discard the batch */
    int      field_len_hint;   /* lines in the last complete field */
    uint32_t stage[CVBS_STAGE_LINES * CVBS_OUT_W];

    /* Precomputed per-standard / per-rate geometry.
     * These used to be recomputed from sample_rate_hz on every sample or every
     * line; they only change when the sample rate or the detected standard
     * changes, so fm_cvbs_apply_std() refreshes them once. */
    float    us_to_s;          /* sample_rate_hz * 1e-6 */
    float    w_sc;             /* 2*pi*fsc/fs */
    float    act_start;        /* first active-video sample, in samples */
    float    step;             /* line_buf samples per output pixel */
    float    sc_half_f;        /* 0.5*fs/fsc, fractional half-subcarrier */
    int      sc_margin;
    int      first_active;     /* first active field line (NTSC 20, PAL 24) */
    int      bp_s0, bp_s1;     /* back-porch window */
    int      st_s0, st_s1;     /* sync-tip window */
    int      cb0, cb1;         /* colour-burst window */
    int      min_hsync_s;      /* >= 2.0 us sync run */
    int      resync_run_s;     /* >= 3.5 us after V-sync */
    int      vsync_s;          /* >= 13.5 us broad pulse */
    float    line_limit;       /* nom_line_samples * 1.06 flywheel limit */
    /* Envelope tracking and the sync slice threshold follow AGC/fading, which
     * move far slower than the sample clock.  They are refreshed every 8th
     * sample instead of on every sample. */
    uint32_t env_tick;
    float    sync_thr_cur;
    /* cos/sin of the subcarrier LO at each output pixel position.  The pixel
     * grid (act_start + x*step) is fixed for a given standard and rate, so the
     * two transcendental approximations are hoisted out of the per-pixel loop. */
    float    lo_cos[CVBS_OUT_W];
    float    lo_sin[CVBS_OUT_W];
    /* Per-pixel sample positions for a full-length line: idx/frac for the centre
     * sample and for the two +/-half-subcarrier comb taps.  Removes three
     * float->int conversions and the position multiply from every pixel; a short
     * line falls back to the clamped scalar path. */
    int      px_idx[CVBS_OUT_W];
    float    px_frac[CVBS_OUT_W];
    int      px_ip[CVBS_OUT_W];
    float    px_fpf[CVBS_OUT_W];
    int      px_in[CVBS_OUT_W];
    float    px_fnf[CVBS_OUT_W];
    /* Sharp-path Catmull-Rom cubic interpolation weights for px_frac/fpf/fnf. */
    float    px_wc[CVBS_OUT_W][4];
    float    px_wa[CVBS_OUT_W][4];
    float    px_wb[CVBS_OUT_W][4];
    int      px_min_len;       /* line_len below this uses the scalar path */
    int      px_lo_ok;         /* 1 when the first pixel is past sc_margin */

    /* Colour killer state (burst power vs measured back-porch noise) */
    float    burst_cos;        /* latched burst reference, reused while in grace */
    float    burst_sin;
    float    colour_noise;     /* smoothed back-porch noise power, normalised */
    float    chroma_gain;      /* current chroma gain (telemetry) */
    int      colour_hold;      /* consecutive usable bursts, decays on a bad line */
    int      pal_odd;          /* PAL: V is inverted on this line (burst swung +45) */
    /* Progressive chroma: vertical U/V averaging over 2/4 lines as the SNR
     * drops, instead of an all-or-nothing colour gate.  Stage 0 full, 1 half
     * (2-line), 2 quarter (4-line), 3 mono. */
    int      chroma_stage;
    int      chroma_hist;      /* 1 once a colour line has filled the history */
    int      chroma_hist_idx;  /* ring slot of the current line */
    float    u_hist[4][CVBS_OUT_W], v_hist[4][CVBS_OUT_W];

    /* Telemetry / lock diagnostics */
    uint32_t hsync_count;
    uint32_t vsync_count;
    uint32_t frames_completed;
    /* Samples between the last two V-syncs.  This is the only measurement that
     * separates 50 Hz PAL (20.00 ms) from 59.94 Hz NTSC (16.68 ms) without
     * needing a full field in one buffer: the gap is in demod-rate samples, so
     * PAL = 307,200 and NTSC = 256,256 at 15.36 MSPS. */
    uint64_t sample_pos;
    uint64_t last_vsync_pos;
    uint32_t vsync_gap_samples;
    uint32_t vsync_gap_clean;  /* last clean field interval, for deficit repair */
    /* Measured H-sync interval, averaged over many lines.  Independent of the
     * configured geometry: PAL is 983.04 samples/line at 15.36 MSPS, NTSC
     * 976.21 — a 0.7 % difference that needs ~1000 averaged lines to resolve.
     * line_avg_x100 holds the mean line length * 100. */
    uint64_t last_hsync_pos;
    uint64_t line_sum;
    uint32_t line_n;
    uint32_t line_avg_x100;
    float    sync_height_avg;  /* stable pulse height for luma recovery */
    uint32_t vbi_blanked;      /* vertical-interval lines drawn black */
    uint32_t interp_rows;      /* rows rebuilt from neighbours at field end */
    /* Last field, before any standard switch. Black pixels alone are not
     * evidence of a lost line. Account for the source of each row separately. */
    uint16_t height_last, rows_interp, rows_held, rows_blank;
    uint16_t black_rows, black_bands;
    uint32_t reacquired_levels, rejected_vsync, free_wraps;
    uint8_t  stage_blank[CVBS_STAGE_LINES];
    uint8_t  row_blank[CVBS_OUT_H_MAX];
    uint8_t  row_written[CVBS_OUT_H_MAX];  /* rows written in the current field */
    uint8_t  row_queued[CVBS_OUT_H_MAX];   /* worker-path rows queued for pixel_batch */
    uint8_t  row_interp[CVBS_OUT_H_MAX];   /* rows rebuilt by interpolate_missing() */
    uint32_t row_done_id[CVBS_OUT_H_MAX];  /* field_id when pixel worker finished row */
    /* Coverage of the field that just ended, snapshotted before row_written is
     * cleared.  Host harnesses need it to score a field on the rows it actually
     * produced instead of on rows that still hold the previous field. */
    uint8_t  row_prev[CVBS_OUT_H_MAX];
    uint16_t rows_last_field;  /* decoded picture rows only */
    int      color_locked;
    float    last_burst_amp;
    float    est_snr_db;
    uint32_t last_seq;         /* continuous-intake sequence */
    int      seq_valid;
    /* Samples that elapsed between two capture windows (wall-clock, converted
     * by the caller).  A gap keeps the row known: the field phase advances by
     * gap_samples / nom_line_samples, so a 4 ms window can be placed without
     * waiting for a V-sync. */
    uint32_t gap_missing_samples;
    /* Rolling-strip publication hook (NULL = disabled). */
    fm_cvbs_pub_hook_t pub_hook;
    void              *pub_ctx;
    /* Per-row completion hook called after the pixel worker wrote a row.
     * Rolling-strip rolling publication runs here, off the demod thread. */
    void (*row_hook)(void *ctx, fm_cvbs_demod_t *d, int y);
    void  *row_hook_ctx;
    /* Vertical-interval line blanking.  Default on for clean CVBS; G2 phase
     * streams reconstructed from clipped FM sync tips need it off because
     * low-amplitude active pixels can otherwise look like VBI pulses. */
    int vbi_blank_on;
};

/* Initialize demodulator state for a given sample rate (e.g. 15360000 or 7680000). */
void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color);

/* Select NTSC/PAL by hand, or return to auto-detect (CVBS_STD_AUTO). */
void fm_cvbs_set_std(fm_cvbs_demod_t *d, cvbs_std_t std);

/* Select the FM discriminator: 0 = fast_atan2f (default), 1 = D32-R2
 * 32-sector quantized phase difference with click suppression. */
void fm_cvbs_set_disc_mode(fm_cvbs_demod_t *d, int mode);

/* Select CCIR Rec. 405-1 FM video de-emphasis.  AUTO (default) picks NTSC/PAL
 * from the detected or forced standard.  State resets on mode/std/gap changes. */
void fm_cvbs_set_deemph(fm_cvbs_demod_t *d, cvbs_deemph_t mode);

/* Select the FM phase-impulse despiker.  NEIGHBOR (default) replaces isolated
 * +/-1.3 rad peaks/troughs with the average of their neighbors; LEGACY keeps
 * the old absolute clicker for regression fixtures; IMPULSE applies an
 * adjacent opposite-step pair filter to phase-I8 input (the G2 raw/phase
 * paths; pairs straddling a host chunk boundary are left unchanged); OFF
 * disables despiking. */
void fm_cvbs_set_despiker(fm_cvbs_demod_t *d, cvbs_despiker_t mode);

/* Enable/disable blanking of vertical-interval lines detected at 32.3 us.
 * Default on; G2 reconstructed-phase streams disable it to avoid false black
 * bands from clipped/dark active video. */
void fm_cvbs_set_vbi_blank(fm_cvbs_demod_t *d, int on);

/* Select the analog picture-quality engine mode (AUTO default / SHARP / RESCUE). */
void fm_cvbs_set_pq_mode(fm_cvbs_demod_t *d, cvbs_pq_mode_t mode);

/* Attach caller-owned two-field ARGB history for motion-adaptive temporal
 * filtering and lost-line hold, and enable both.  Buffer size is
 * 2 * CVBS_OUT_H_MAX * CVBS_OUT_W uint32_t pixels.  NULL detaches. */
void fm_cvbs_temporal_attach(fm_cvbs_demod_t *d, uint32_t *prev_pixels, int enable);
void fm_cvbs_set_temporal(fm_cvbs_demod_t *d, int on);
void fm_cvbs_set_hold_lost(fm_cvbs_demod_t *d, int on);
/* Enable/disable the short sample-deletion repair and the interlace
 * re-phase fix that comes with it.  Off after fm_cvbs_init() unless the
 * library is built with -DODJI_GAP_REPAIR_DEFAULT=1 (host tests use that to
 * run the whole suite on both paths); the G2 daemon enables it.  When
 * disabled, short fields keep the legacy fail-closed geometry behaviour. */
void fm_cvbs_set_gap_repair(fm_cvbs_demod_t *d, int on);
/* Mean line length in samples from the last clean field interval; the
 * H-interval mean, then the nominal length, until one was seen. */
float fm_cvbs_field_line_samples(const fm_cvbs_demod_t *d);
/* Room in samples on the tighter side of the 2.0 ms (two_ms != 0) or 1.5 ms
 * phase window at that line length.  With either below FM_GAP_ROOM_MIN the
 * repair stands down (gap_noroom). */
int  fm_cvbs_gap_room(const fm_cvbs_demod_t *d, int two_ms);
#define ODJI_HAVE_GAP_REPAIR_API 1

/* Set user chroma saturation in percent (clamped to 10..200, default 100). */
void fm_cvbs_set_chroma_pct(fm_cvbs_demod_t *d, uint32_t pct);

/* Enable/disable 7.5 IRE NTSC black setup removal (default 0 for zero-setup FPV). */
void fm_cvbs_set_ntsc_setup(fm_cvbs_demod_t *d, int on);

/* Declare a discontinuity between capture windows (samples were not delivered).
 * Lines decoded after this call are staged and placed from the next V-sync instead
 * of being written to a guessed row.  Safe to call when already unplaced. */
void fm_cvbs_reset_line(fm_cvbs_demod_t *d);

/* Process interleaved signed 16-bit I/Q pairs (count = number of complex samples).
 * Returns number of complete video fields finished during this call. */
int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count);

/* Process interleaved signed 8-bit I/Q pairs (count = number of complex samples).
 * Returns number of complete video fields finished during this call. */
int fm_cvbs_process_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count);

/* Process already-demodulated FM-S8 phase bytes (count = number of samples).
 * 127 codes == pi radians (the AP FM-S8 contract).  Skips the discriminator
 * and feeds the same baseband/sync/colour pipeline. */
int fm_cvbs_process_phase_i8(fm_cvbs_demod_t *d, const int8_t *phase, uint32_t count);

/* Continuous intake: arbitrary-length chunks.  seq must increase by one for
 * contiguous data; any other value declares a gap and re-locks the PLL.  The
 * first call after init (seq_valid == 0) also re-locks. */
/* Declare how many signal samples were lost since the previous window.  Call
 * immediately before a push whose seq breaks contiguity.  A positive value is
 * itself a discontinuity, so a caller that cannot produce a broken seq still
 * gets the gap path; 0 means "no missing samples" and only takes effect when the
 * seq also breaks (that is the plain reset). */
void fm_cvbs_set_gap(fm_cvbs_demod_t *d, uint32_t missing_samples);
int fm_cvbs_push_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count, uint32_t seq);
int fm_cvbs_push_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count, uint32_t seq);
int fm_cvbs_push_phase_i8(fm_cvbs_demod_t *d, const int8_t *phase, uint32_t count, uint32_t seq);
/* Like fm_cvbs_push_phase_i8(), but stops immediately after the sample that
 * completes a field and reports the consumed byte count in *used.  Lets a
 * latency-sensitive caller publish the stable previous field before any
 * samples of the next field overwrite d->fb.  In NEON builds pixel batches
 * stay queued across short non-field chunks for throughput; a field boundary
 * drains them before finish_rows(), and partial-field readers must call
 * fm_cvbs_flush_fb() before touching d->fb. */
int fm_cvbs_push_phase_i8_until_field(fm_cvbs_demod_t *d, const int8_t *phase,
                                      uint32_t count, uint32_t seq,
                                      uint32_t *used);

/* Convenience helper: scale active field (640 x out_h) into a target 640x360 ARGB canvas. */
void fm_cvbs_blit_640x360(const fm_cvbs_demod_t *d, uint32_t *dst_argb, int dst_stride_px);
void fm_cvbs_blit_fb_640x360(const uint32_t *fb, int src_h, int pq_mode,
                             int par_vshift, uint32_t *dst_argb, int dst_stride_px);
/* Row-range variant: blit canvas rows [row0, row1) (0..360).  Used by the
 * rolling-strip publisher so one band can be generated without touching the
 * rest of the canvas.  fm_cvbs_blit_fb_640x360() is rows(0, 360). */
void fm_cvbs_blit_fb_640x360_rows(const uint32_t *fb, int src_h, int pq_mode,
                                  int par_vshift, uint32_t *dst_argb,
                                  int dst_stride_px, int row0, int row1);
/* Geometry helpers shared with the strip publisher: the clamped source-row
 * span feeding canvas row y, and the highest source row needed by a band. */
void fm_cvbs_blit_src_row_span(int src_h, int pq_mode, int par_vshift, int y,
                               int *lo, int *hi);
int  fm_cvbs_blit_src_max_row(int src_h, int pq_mode, int par_vshift,
                              int row0, int row1);

/* Install/remove the publication hook. */
void fm_cvbs_set_pub_hook(fm_cvbs_demod_t *d, fm_cvbs_pub_hook_t hook, void *ctx);
void fm_cvbs_set_row_hook(fm_cvbs_demod_t *d,
                          void (*hook)(void *ctx, fm_cvbs_demod_t *d, int y),
                          void *ctx);
/* Join any queued NEON pixel batches so d->fb holds every decoded row.
 * Scalar builds: no-op.  Safe to call from inside the hook. */
void fm_cvbs_flush_fb(fm_cvbs_demod_t *d);

#ifdef ODJI_FM_CVBS_TEST
/* Host-test hook: phase-impulse pair filter result for one byte (prev/cur/next
 * are signed FM-S8 phase-difference bytes; next == cur disables lookahead). */
int8_t fm_cvbs_phase_impulse_test(int8_t prev, int8_t cur, int8_t next);
/* Host-test hook: render the current line_buf as one scanline.  Not built into the daemon. */
void fm_cvbs_decode_line_test(fm_cvbs_demod_t *d);
/* Host-test hook: run the field-end dropout repair. */
void fm_cvbs_finish_test(fm_cvbs_demod_t *d);
void fm_cvbs_interp_test(fm_cvbs_demod_t *d);
/* Host-test hook: run the temporal row filter/hold on one row at parity. */
void fm_cvbs_temporal_row_test(fm_cvbs_demod_t *d, uint32_t *row, int y, int parity);
/* Host-test hooks: one sample through the configured de-emphasis shelf and
 * neighbor despiker (despike returns 0 while buffering the first sample). */
float fm_cvbs_deemph_sample_test(fm_cvbs_demod_t *d, float x);
int fm_cvbs_despike_sample_test(fm_cvbs_demod_t *d, float x, float *out);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ODJI_FM_CVBS_DEMOD_H */
