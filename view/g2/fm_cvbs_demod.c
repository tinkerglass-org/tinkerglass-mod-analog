/*
 * fm_cvbs_demod.c — Real-time Analog FPV (NTSC / PAL) FM-CVBS demodulator
 *
 * Self-contained C99 implementation (no libm dependency in the hot path — uses
 * fast rational atan2 and small lookup tables so it compiles both on host and
 * into freestanding -nostdlib aarch64 E3T binaries like s2_sdr_daemon).
 */

#include "fm_cvbs_demod.h"
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

/* State of the short sample-deletion repair after fm_cvbs_init().  The G2
 * daemon turns it on at run time; host tests build a second time with 1 so
 * the whole suite also runs on the repair path. */
#ifndef ODJI_GAP_REPAIR_DEFAULT
#define ODJI_GAP_REPAIR_DEFAULT 0
#endif

#define PI_F          3.14159265358979323846f
#define TWO_PI_F      6.28318530717958647692f
#define INV_TWO_PI_F  0.15915494309189533577f
#define HALF_PI_F     1.57079632679489661923f

/* Reciprocal estimate + two Newton steps.  AArch64 seeds with the single
 * FRECPE instruction; other targets use a bit-hack seed.  fast_atan2f only
 * calls it with mn <= mx, so x is in [1e-12, 1] and the result in [0, 1].
 * This replaces the hardware divide in the per-sample FM discriminator. */
static inline float fast_recip(float x)
{
    float y;
#if defined(__aarch64__)
    __asm__("frecpe %s0, %s1" : "=w"(y) : "w"(x));
#else
    union { float f; uint32_t i; } u;
    u.f = x;
    u.i = 0x7EF311C3u - u.i;
    y = u.f;
#endif
    y = y * (2.0f - x * y);
    y = y * (2.0f - x * y);
    return y;
}

/* Fast rational atan2 approximation: max error < 0.004 rad, zero libm calls */
static inline float fast_atan2f(float y, float x)
{
    float ax = x < 0.0f ? -x : x;
    float ay = y < 0.0f ? -y : y;
    float mn = ax < ay ? ax : ay;
    float mx = ax > ay ? ax : ay;
    if (mx < 1e-12f) return 0.0f;
    float a = mn * fast_recip(mx);
    float s = a * a;
    float r = ((-0.0464964749f * s + 0.15931422f) * s - 0.327622764f) * s * a + a;
    if (ay > ax) r = HALF_PI_F - r;
    if (x < 0.0f) r = PI_F - r;
    if (y < 0.0f) r = -r;
    return r;
}

/* D32-R2 discriminator core: arg(x + i*y) quantized to 32 sectors (pi/16 step)
 * computed without atan2 — 4 sub-sectors from the min/max ratio (one
 * reciprocal), then the same quadrant folds as the AP-side atan LUT
 * (fm_s8_ap.h): work in sector units s in [0,16] over [0, pi]. */
static inline float d32r2_arg(float y, float x)
{
    float ay = y < 0.0f ? -y : y;
    float ax = x < 0.0f ? -x : x;
    float mn = ax < ay ? ax : ay;
    float mx = ax > ay ? ax : ay;
    int s;
    if (mx < 1e-12f) {
        s = 0;
    } else {
        float t = mn * fast_recip(mx);          /* [0,1] over the 45-deg octant */
        int k = (int)(t * 4.0f + 0.5f);         /* 4 sub-sectors per octant */
        if (k > 4) k = 4;
        s = k;
        if (ay > ax) s = 8 - s;                 /* 90 deg - angle */
        if (x < 0.0f) s = 16 - s;               /* 180 deg - angle */
    }
    float a = (float)s * (PI_F / 16.0f);
    if (y < 0.0f) a = -a;
    return a;
}

/* Per-sample FM discriminator dispatch.  Mode 1 adds click suppression: a phase
 * step beyond click_thr cannot come from the video carrier, so the last good
 * value is held instead of letting the spike through to the baseband LPF. */
static inline float disc_df(fm_cvbs_demod_t *d, float cross, float dot, float sign)
{
    if (d->disc_mode != 1)
        return sign * fast_atan2f(cross, dot);
    float df = d32r2_arg(cross, dot);
    if (!(d->pq_mode != CVBS_PQ_SHARP && d->declick_on) &&
        d->click_thr > 0.0f && (df > d->click_thr || df < -d->click_thr)) {
        if (d->disc_prev_ok)
            df = d->disc_prev;
        else
            df = df > 0.0f ? d->click_thr : -d->click_thr;
    } else {
        d->disc_prev = df;
        d->disc_prev_ok = 1;
    }
    return sign * df;
}

/* O(1) fast sin/cos approximation via Bhaskara/parabolic polynomial for chroma LO */
static inline float fast_sinf(float x)
{
    /* O(1) wrap to [-pi, pi] */
    float k = (float)(int)(x * INV_TWO_PI_F + (x >= 0.0f ? 0.5f : -0.5f));
    x -= k * TWO_PI_F;
    const float B = 4.0f / PI_F;
    const float C = -4.0f / (PI_F * PI_F);
    float y = B * x + C * x * (x < 0.0f ? -x : x);
    return 0.225f * (y * (y < 0.0f ? -y : y) - y) + y;
}

static inline float fast_cosf(float x)
{
    return fast_sinf(x + HALF_PI_F);
}

/* Fast log10 for telemetry (no libm): exponent + atanh series on the mantissa.
 * Max error ~1e-4 over normal positive floats. */
static inline float fast_log10f(float x)
{
    if (x <= 0.0f) return -99.0f;
    union { float f; uint32_t i; } u = { x };
    int e = (int)((u.i >> 23) & 0xffu) - 127;
    u.i = (u.i & 0x007fffffu) | 0x3f800000u;   /* mantissa in [1,2) */
    float m = u.f;
    float t = (m - 1.0f) / (m + 1.0f);
    float t2 = t * t;
    float ln = 2.0f * t * (1.0f + t2 * (1.0f / 3.0f + t2 * (1.0f / 5.0f + t2 * (1.0f / 7.0f))));
    return (float)e * 0.30102999566f + ln * 0.43429448190f;
}

/* Progressive chroma stage from the smoothed SNR, with hysteresis: improving a
 * stage needs +2 dB, degrading happens at the threshold. */
static int chroma_stage_for(float snr, int cur)
{
    const float thr[3] = { 20.0f, 15.0f, 10.0f };
    int want = 3;
    for (int i = 0; i < 3; i++) {
        float t = thr[i] + ((i < cur) ? 2.0f : 0.0f);
        if (snr >= t) { want = i; break; }
    }
    return want;
}

static inline int clamp_u8(float v)
{
    int iv = (int)(v + 0.5f);
    if (iv < 0) return 0;
    if (iv > 255) return 255;
    return iv;
}

/* ---- CCIR Rec. 405-1 FM video de-emphasis (1st-order shelf IIR) ----
 * y[n] = b0*x[n] + b1*x[n-1] - a1*y[n-1], DC gain 0 dB.  Coefficients are the
 * exact bilinear-transform values from the Track B handover for 15.36 and
 * 30.72 MSPS.  Other sample rates bypass the shelf and set deemph_bypass. */
#define CVBS_DEEMPH_CLAMP 8.0f

static void deemph_reset_state(fm_cvbs_demod_t *d)
{
    d->deemph_x1 = 0.0f;
    d->deemph_y1 = 0.0f;
}

static void deemph_configure(fm_cvbs_demod_t *d)
{
    deemph_reset_state(d);
    d->deemph_active = 0;
    d->deemph_bypass = 0;
    d->deemph_b0 = 1.0f;
    d->deemph_b1 = 0.0f;
    d->deemph_a1 = 0.0f;

    if (d->deemph_mode == CVBS_DEEMPH_OFF) return;

    const int pal = (d->deemph_mode == CVBS_DEEMPH_PAL) ||
                    (d->deemph_mode == CVBS_DEEMPH_AUTO &&
                     d->detected_std == CVBS_STD_PAL);
    const uint32_t fs = d->sample_rate_hz;
    float b0, b1, a1;
    if (fs == 15360000u) {
        if (pal) { b0 = 0.2404119f; b1 = -0.1210132f; a1 = -0.8806013f; }
        else     { b0 = 0.2624816f; b1 = -0.1669677f; a1 = -0.9044862f; }
    } else if (fs == 30720000u) {
        if (pal) { b0 = 0.2217750f; b1 = -0.1602988f; a1 = -0.9385238f; }
        else     { b0 = 0.2469761f; b1 = -0.1980809f; a1 = -0.9511048f; }
    } else {
        /* 7.68 MSPS and other rates are not in the coefficient table: bypass
         * rather than run mistuned coefficients or crash. */
        d->deemph_bypass = 1;
        return;
    }
    d->deemph_b0 = b0;
    d->deemph_b1 = b1;
    d->deemph_a1 = a1;
    d->deemph_active = 1;
}

static inline float deemph_clamp(float v)
{
    if (v > CVBS_DEEMPH_CLAMP) return CVBS_DEEMPH_CLAMP;
    if (v < -CVBS_DEEMPH_CLAMP) return -CVBS_DEEMPH_CLAMP;
    if (!(v == v)) return 0.0f;   /* NaN guard */
    return v;
}

static inline float deemph_process(fm_cvbs_demod_t *d, float x)
{
    if (!d->deemph_active) return x;
    float xc = deemph_clamp(x);
    float y = d->deemph_b0 * xc + d->deemph_b1 * d->deemph_x1 -
              d->deemph_a1 * d->deemph_y1;
    y = deemph_clamp(y);
    d->deemph_x1 = xc;
    d->deemph_y1 = y;
    return y;
}

/* ---- Neighbor-relative 1.3 rad FM phase-impulse despiker ----
 * Consumes one input sample, emits one delayed output once two history
 * samples exist.  An isolated peak/trough is replaced by the average of its
 * neighbors; monotonic edges are left untouched. */
static void despiker_reset(fm_cvbs_demod_t *d)
{
    d->desp_p0 = 0.0f;
    d->desp_p1 = 0.0f;
    d->desp_count = 0;
}

static inline float despike_thr_for(const fm_cvbs_demod_t *d)
{
    return (d->pq_mode == CVBS_PQ_SHARP) ? CVBS_DESPIKE_THR_SHARP : CVBS_DESPIKE_THR;
}

static inline int despike_neighbor_step(fm_cvbs_demod_t *d, float x, float *out)
{
    if (d->desp_count == 0) {
        d->desp_p1 = x;
        d->desp_count = 1;
        return 0;
    }
    if (d->desp_count == 1) {
        d->desp_p0 = d->desp_p1;
        d->desp_p1 = x;
        d->desp_count = 2;
        *out = d->desp_p0;      /* first sample has no left neighbor */
        return 1;
    }
    const float a = d->desp_p0;
    const float b = d->desp_p1;
    const float c = x;
    const float hi = a > c ? a : c;
    const float lo = a < c ? a : c;
    float y = b;
    const float thr = despike_thr_for(d);
    if (b > hi + thr || b < lo - thr) {
        y = 0.5f * (a + c);
        d->pq_line_clicks++;
    }
    d->desp_p0 = b;
    d->desp_p1 = x;
    *out = y;
    return 1;
}

/* ---- Phase-I8 adjacent impulse-pair filter (CVBS_DESPIKER_IMPULSE) ----
 * FM-S8 input on the G2 raw/phase paths is already a phase-difference byte
 * (127 codes == pi rad).  A single sample of phase thrown off and back appears
 * as two adjacent opposite-sign steps of large magnitude.  Following the idea
 * measured by Tinkerglass (FM-CLICKS.md: "phase impulses" ~2.5 dB better than
 * off / ~0.6 dB better than single-sample spikes on weak recordings), correct
 * both steps toward their average using e_n = (next-cur)/2 when the pair is
 * opposite and both magnitudes reach CVBS_PHASE_IMPULSE_THR (40 FM-S8 codes,
 * ~0.99 rad; kept above the full-chroma fixture's legitimate opposite steps).
 * The correction is local to three bytes, so the NEON 7-sample fast path keeps
 * running at full rate; pairs straddling a host chunk boundary are left
 * unchanged. */
#ifndef CVBS_PHASE_IMPULSE_THR
#define CVBS_PHASE_IMPULSE_THR 40
#endif

static inline int8_t phase_impulse_e(int8_t a, int8_t b)
{
    const int aa = a < 0 ? -a : a;
    const int bb = b < 0 ? -b : b;
    if (aa < CVBS_PHASE_IMPULSE_THR || bb < CVBS_PHASE_IMPULSE_THR)
        return 0;
    if ((a > 0 && b > 0) || (a < 0 && b < 0)) return 0;
    return (int8_t)(uint8_t)((((int)b) - ((int)a)) >> 1);
}

static inline int8_t phase_impulse_correct(int8_t prev, int8_t cur, int8_t next)
{
    const int e_prev = phase_impulse_e(prev, cur);
    const int e_cur  = phase_impulse_e(cur, next);
    return (int8_t)(uint8_t)((int)cur + e_cur - e_prev);
}

/* Refresh everything that only depends on the sample rate and the detected
 * standard.  Called from fm_cvbs_init() and whenever auto-detect flips NTSC/PAL.
 * The per-pixel subcarrier LO table is the expensive part (640 pixels), so it is
 * built here instead of inside the 9.2 Mpx/s scanline loop. */
/* Catmull-Rom cubic weights for fractional position t in [0,1). */
static inline void cubic_w4(float t, float w[4])
{
    const float t2 = t * t;
    w[0] = (-0.5f * t + 1.0f) * t2 - 0.5f * t;
    w[1] = (1.5f * t - 2.5f) * t2 + 1.0f;
    w[2] = (-1.5f * t + 2.0f) * t2 + 0.5f * t;
    w[3] = (0.5f * t - 0.5f) * t2;
}

static void fm_cvbs_apply_std(fm_cvbs_demod_t *d)
{
    const int   is_pal = (d->detected_std == CVBS_STD_PAL);
    const float fs     = (float)d->sample_rate_hz;
    const float us     = fs * 1e-6f;

    d->us_to_s = us;
    d->bp_s0 = (int)(5.0f * us);
    d->bp_s1 = (int)(8.8f * us);
    d->st_s0 = (int)(0.8f * us);
    d->st_s1 = (int)(3.9f * us);
    d->cb0   = (int)(5.3f * us);
    d->cb1   = (int)(7.8f * us);

    d->first_active = is_pal ? 24 : 20;  /* PAL fields are 312.5H: +1 VBI edge */
    d->act_start = (is_pal ? 10.6f : 9.75f) * us;
    d->step      = ((is_pal ? 52.0f : 52.4f) * us) / (float)CVBS_OUT_W;

    const float fsc = is_pal ? 4433618.75f : 3579545.45f;
    d->w_sc      = TWO_PI_F * fsc / fs;
    d->sc_half_f = 0.5f * fs / fsc;
    d->sc_margin = (int)d->sc_half_f + 2;

    float fpos_last = d->act_start;
    for (int x = 0; x < CVBS_OUT_W; x++) {
        const float fpos = d->act_start + (float)x * d->step;
        const float ph = d->w_sc * fpos;
        d->lo_cos[x] = fast_cosf(ph);
        d->lo_sin[x] = fast_sinf(ph);

        const int idx = (int)fpos;
        d->px_idx[x] = idx;
        d->px_frac[x] = fpos - (float)idx;

        const float fp = fpos - d->sc_half_f;
        const int ip = (int)fp;
        d->px_ip[x] = ip;
        d->px_fpf[x] = fp - (float)ip;

        const float fn = fpos + d->sc_half_f;
        const int in_ = (int)fn;
        d->px_in[x] = in_;
        d->px_fnf[x] = fn - (float)in_;
        cubic_w4(d->px_frac[x], d->px_wc[x]);
        cubic_w4(d->px_fpf[x], d->px_wa[x]);
        cubic_w4(d->px_fnf[x], d->px_wb[x]);
        fpos_last = fpos;
    }
    d->px_min_len = (int)fpos_last + d->sc_margin + 2;
    d->px_lo_ok = (d->act_start >= (float)d->sc_margin);

    d->min_hsync_s  = (int)(fs * 2.0e-6f);
    d->resync_run_s = (int)(fs * 3.5e-6f);
    d->vsync_s      = (int)(fs * 13.5e-6f);
    d->line_limit   = d->nom_line_samples * 1.06f;
    /* 312.5 PAL / 262.5 NTSC lines per field: the half line is why the phase is
     * kept in samples rather than in whole lines. */
    d->field_period = (is_pal ? 312.5f : 262.5f) * d->nom_line_samples;
    if (d->tf_prev) {
        for (int p = 0; p < 2; p++) {
            for (int y = 0; y < CVBS_OUT_H_MAX; y++) {
                d->tf_valid[p][y] = 0;
                d->tf_held[p][y] = 0;
            }
        }
    }
    deemph_configure(d);
}

void fm_cvbs_init(fm_cvbs_demod_t *d, uint32_t sample_rate_hz, int enable_color)
{
    uint8_t *p = (uint8_t *)d;
    for (uint32_t i = 0; i < sizeof(*d); i++) p[i] = 0;
    for (int i = 0; i < CVBS_OUT_H_MAX; ++i) d->row_done_id[i] = 0xffffffffu;
    d->vbi_blank_on = 1;
    d->gap_repair_on = ODJI_GAP_REPAIR_DEFAULT;

    if (sample_rate_hz == 0) sample_rate_hz = 15360000u;
    d->sample_rate_hz = sample_rate_hz;
    d->enable_color   = enable_color;
    d->force_std      = CVBS_STD_AUTO;
    d->detected_std   = CVBS_STD_NTSC;
    d->out_h          = 240;
    /* Live defaults: Rec.405-1 de-emphasis follows NTSC/PAL and the new
     * neighbor-relative despiker replaces the absolute clicker.  Synthetic
     * fixtures opt out explicitly via fm_cvbs_set_deemph(OFF) and
     * fm_cvbs_set_despiker(LEGACY). */
    d->deemph_mode    = CVBS_DEEMPH_AUTO;
    d->despiker_mode  = CVBS_DESPIKER_NEIGHBOR;

    /* Nominal NTSC line period = 63.5555 us */
    d->nom_line_samples = (float)sample_rate_hz / 15734.2657f;

    /* 1-pole baseband LPF around ~5.5 MHz (or 0.38 * fs for lower rates) */
    float fc = (float)sample_rate_hz * 0.36f;
    if (fc > 5600000.0f) fc = 5600000.0f;
    float rc = 1.0f / (TWO_PI_F * fc);
    float dt = 1.0f / (float)sample_rate_hz;
    d->lpf_alpha = dt / (rc + dt);

    /* Dedicated ~450 kHz LM1881-style sync-separator LPF (crushes FM noise clicks!) */
    float rc_s = 1.0f / (TWO_PI_F * 450000.0f);
    d->sync_lpf_alpha = dt / (rc_s + dt);

    d->sync_level  = -1.0f;
    d->white_level =  1.0f;
    d->level_init  =  0.0f;
    d->line_pos    =  0.0f;
    d->cur_line    =  0;

    d->burst_cos    = 1.0f;
    d->burst_sin    = 0.0f;
    d->chroma_gain  = 0.466f;   /* 2.33 * BURST_NOM_AMP (20 IRE nominal) */
    d->field_len_hint = 0;

    /* Click threshold for D32-R2 mode: 2*pi*7 MHz / fs caps any legitimate
     * per-sample phase step of an analog FPV carrier (~+/-6 MHz deviation). */
    d->disc_mode   = 0;
    d->click_thr  = TWO_PI_F * (7.0e6f / (float)sample_rate_hz);
    if (d->click_thr > PI_F) d->click_thr = PI_F;
    d->disc_prev   = 0.0f;
    d->disc_prev_ok = 0;

    /* Picture Quality engine defaults (clean-room MIT adaptive DSP). */
    d->pq_mode = CVBS_PQ_AUTO;
    d->chroma_scale = 1.0f;
    d->ntsc_setup = 0;
    d->declick_on = 1;
    d->pq_click_thr = TWO_PI_F * (6.8e6f / (float)sample_rate_hz);
    if (d->pq_click_thr < 2.2f) d->pq_click_thr = 2.2f;
    if (d->pq_click_thr > 3.05f) d->pq_click_thr = 3.05f;
    d->pq_prev_c_row = -9;
    d->pq_prev_y_row = -9;
    d->par_prev = -1;
    d->pq_lpf_taps[0][0] = 1.0f;
    for (int k = 1; k <= 8; k++) {
        float sg = 0.20f + 0.1125f * (float)k;
        float w[4], sum = 0.0f;
        for (int t = 0; t < 4; t++) {
            float x = -(float)(t * t) / (2.0f * sg * sg);
            float e = 1.0f + x * (1.0f / 64.0f);
            if (e < 0.0f) e = 0.0f;
            for (int it = 0; it < 6; it++) e *= e;
            w[t] = e;
            sum += t ? 2.0f * e : e;
        }
        float inv_sum = (sum > 0.0f) ? (1.0f / sum) : 1.0f;
        for (int t = 1; t < 4; t++) d->pq_lpf_taps[k][t] = w[t] * inv_sum;
        d->pq_lpf_taps[k][0] = 1.0f - 2.0f * (d->pq_lpf_taps[k][1] +
                                              d->pq_lpf_taps[k][2] +
                                              d->pq_lpf_taps[k][3]);
    }

    fm_cvbs_apply_std(d);
}

void fm_cvbs_set_disc_mode(fm_cvbs_demod_t *d, int mode)
{
    d->disc_mode = mode ? 1 : 0;
    d->disc_prev_ok = 0;
}

void fm_cvbs_set_deemph(fm_cvbs_demod_t *d, cvbs_deemph_t mode)
{
    if (mode != CVBS_DEEMPH_OFF && mode != CVBS_DEEMPH_NTSC &&
        mode != CVBS_DEEMPH_PAL && mode != CVBS_DEEMPH_AUTO)
        mode = CVBS_DEEMPH_AUTO;
    d->deemph_mode = mode;
    deemph_configure(d);
}

void fm_cvbs_set_vbi_blank(fm_cvbs_demod_t *d, int on)
{
    d->vbi_blank_on = on ? 1 : 0;
}

void fm_cvbs_set_despiker(fm_cvbs_demod_t *d, cvbs_despiker_t mode)
{
    if (mode != CVBS_DESPIKER_OFF && mode != CVBS_DESPIKER_LEGACY &&
        mode != CVBS_DESPIKER_NEIGHBOR && mode != CVBS_DESPIKER_IMPULSE)
        mode = CVBS_DESPIKER_NEIGHBOR;
    d->despiker_mode = mode;
    despiker_reset(d);
    d->last_good_bb = 0.0f;
}

void fm_cvbs_temporal_attach(fm_cvbs_demod_t *d, uint32_t *prev_pixels, int enable)
{
    d->tf_prev = prev_pixels;
    if (prev_pixels) {
        const int n = 2 * CVBS_OUT_H_MAX * CVBS_OUT_W;
        for (int i = 0; i < n; i++) prev_pixels[i] = 0u;
    }
    for (int p = 0; p < 2; p++) {
        for (int y = 0; y < CVBS_OUT_H_MAX; y++) {
            d->tf_valid[p][y] = 0;
            d->tf_held[p][y] = 0;
        }
    }
    d->tf_on = prev_pixels && enable ? 1 : 0;
    d->hold_lost_on = prev_pixels && enable ? 1 : 0;
}

void fm_cvbs_set_temporal(fm_cvbs_demod_t *d, int on)
{
    d->tf_on = on ? 1 : 0;
}

void fm_cvbs_set_hold_lost(fm_cvbs_demod_t *d, int on)
{
    d->hold_lost_on = on ? 1 : 0;
}

/* Provisional rows become ordinary rows again and pending decisions are
 * dropped: from here on the sync path is the pre-repair one. */
static void gap_pending_clear(fm_cvbs_demod_t *d)
{
    for (unsigned i = 0; i < d->gap_sus_n; i++)
        if (d->gap_sus_written[i]) d->row_written[d->gap_sus_y[i]] = 1;
    d->gap_sus_n = 0;
    d->gap_cand_cls = 0;
    d->gap_rephase = 0;
    d->edge_defer = 0;
    d->sh_valid = 0;
    d->gap_event_cls = 0;
    d->gap_commit_line = 0;
}

void fm_cvbs_set_gap_repair(fm_cvbs_demod_t *d, int on)
{
    on = on ? 1 : 0;
    if (d->gap_repair_on && !on) gap_pending_clear(d);
    if (!d->gap_repair_on && on) {
        /* A manual re-enable also re-arms a tripped repair. */
        d->gap_fuse = 0;
        d->gap_suspend = 0;
        d->gap_noroom = 0;
    }
    d->gap_repair_on = on;
}

#ifdef ODJI_CVBS_NEON
static void neon_reset_vert_hist(void);
#endif
static void pq_reset_burst_and_hist(fm_cvbs_demod_t *d)
{
    d->pq_prev_c_row = -9;
    d->pq_prev_y_row = -9;
    d->bf_mvalid[0] = d->bf_mvalid[1] = 0;
    d->bf_lmvalid[0] = d->bf_lmvalid[1] = 0;
    d->bf_last_start = 0;
    d->bf_vote = d->bf_lvote = d->bf_bad = d->bf_locked = 0;
    d->bf_line_frame = 0;
    d->bf_turn = 0.0f;
    d->bf_amp_ema = 0.0f;
    d->pal_prev_valid = 0;
    d->sb_ready = 0;
    d->sb_count = 0;
    d->line_has_raw = 0;
    d->pq_line_clicks = 0;
    d->pq_noise_acc = 0.0f;
    d->pq_noise_lines = 0;
    d->pq_field_clicks = 0;
    d->pq_last_clicks = 0;
    d->pq_snr_db = 0.0f;
    d->par_prev = -1;
    d->par_alt_votes = 0;
    d->par_const_votes = 0;
    d->par_vshift = 0;
    deemph_reset_state(d);
    despiker_reset(d);
#ifdef ODJI_CVBS_NEON
    neon_reset_vert_hist();
#endif
}

static int pq_step(int cur, float snr, float hi, float lo)
{
    int target = (int)((hi - snr) * (256.0f / (hi - lo)));
    if (target < 0) target = 0;
    if (target > 256) target = 256;
    if (target > cur) return cur + (target - cur + 1) / 2;
    if (target < cur - 4) {
        int down = (cur - target + 3) / 4;
        return cur - (down > 4 ? down : 4);
    }
    return cur;
}

static void pq_insert_f(float *arr, uint32_t n, float v)
{
    while (n > 0 && arr[n - 1] > v) {
        arr[n] = arr[n - 1];
        n--;
    }
    arr[n] = v;
}

static void pq_collect_sb(fm_cvbs_demod_t *d, float blank, float span)
{
    uint32_t cnt = d->sb_count;
    if (cnt >= 320u) return;
    uint32_t slot = cnt % 5u;
    pq_insert_f(d->sb_blk_grp, slot, blank);
    pq_insert_f(d->sb_spn_grp, slot, span);
    if (slot == 4u) {
        uint32_t g = cnt / 5u;
        pq_insert_f(d->sb_blk_med, g, d->sb_blk_grp[2]);
        pq_insert_f(d->sb_spn_med, g, d->sb_spn_grp[2]);
    }
    if (!d->sb_ready && cnt < 5u) {
        d->sb_blk_held = d->sb_blk_grp[slot / 2u];
        d->sb_spn_held = d->sb_spn_grp[slot / 2u];
    }
    d->sb_count = cnt + 1u;
}

static void pq_finish_field_sb(fm_cvbs_demod_t *d)
{
    uint32_t groups = d->sb_count / 5u;
    if (groups >= 5u) {
        float nb = d->sb_blk_med[groups / 2u];
        float ns = d->sb_spn_med[groups / 2u];
        if (!d->sb_ready) {
            d->sb_blk_held = nb;
            d->sb_spn_held = ns;
            d->sb_ready = 1;
        } else {
            float lim = d->sb_spn_held * 0.08f;
            float db = nb - d->sb_blk_held;
            float ds = ns - d->sb_spn_held;
            d->sb_blk_held = (db > lim || db < -lim) ? nb : (d->sb_blk_held + 0.25f * db);
            d->sb_spn_held = (ds > lim || ds < -lim) ? ns : (d->sb_spn_held + 0.25f * ds);
        }
    }
    d->sb_count = 0;
}

static void pq_finish_field_noise(fm_cvbs_demod_t *d)
{
    if (d->pq_noise_lines >= 16u) {
        float n = (float)d->pq_noise_lines;
        /* Repaired clicks already had their spike interpolated out; weight mildly. */
        /* Repaired clicks should not dominate the noise estimate; keep a small
         * residual term so persistent click storms still raise the filter. */
        float noise = d->pq_noise_acc / n + 0.00015f * (float)d->pq_field_clicks / n;
        float snr = (noise > 1e-12f) ? (-10.0f * fast_log10f(noise)) : 60.0f;
        d->pq_snr_db = snr;
        d->pq_last_clicks = d->pq_field_clicks;
        if (d->pq_mode == CVBS_PQ_AUTO) {
            /* Earlier 44/28 dB thresholds pinned pq_level at 220-256 (maximum
             * 7-tap blur) even at 31-36 dB, erasing multiburst detail. */
            d->pq_level = pq_step(d->pq_level, snr, 32.0f, 16.0f);
            d->pq_col_fade = pq_step(d->pq_col_fade, snr, 12.0f, 5.0f);
        }
    }
    d->pq_noise_acc = 0.0f;
    d->pq_noise_lines = 0;
    d->pq_field_clicks = 0;
}

void fm_cvbs_set_pq_mode(fm_cvbs_demod_t *d, cvbs_pq_mode_t mode)
{
    if (mode != CVBS_PQ_SHARP && mode != CVBS_PQ_RESCUE) mode = CVBS_PQ_AUTO;
    d->pq_mode = mode;
    d->pq_noise_acc = 0.0f;
    d->pq_noise_lines = 0;
    d->pq_field_clicks = 0;
    d->pq_seen_field = 0;
    d->pq_prev_c_row = -9;
    d->pq_prev_y_row = -9;
    d->pq_level = (mode == CVBS_PQ_RESCUE) ? 256 : 0;
    d->pq_col_fade = (mode == CVBS_PQ_RESCUE) ? 256 : 0;
    pq_reset_burst_and_hist(d);
}

void fm_cvbs_set_chroma_pct(fm_cvbs_demod_t *d, uint32_t pct)
{
    if (pct < 10u) pct = 10u;
    if (pct > 200u) pct = 200u;
    d->chroma_scale = (float)pct * 0.01f;
}

void fm_cvbs_set_ntsc_setup(fm_cvbs_demod_t *d, int on)
{
    d->ntsc_setup = on ? 1 : 0;
}

/* Select NTSC/PAL by hand, or return to auto-detect (CVBS_STD_AUTO).
 * Forcing a standard sets the line geometry and rebuilds the chroma LO table
 * immediately; AUTO keeps the current detection and lets the next V-sync decide.
 * Safe to call before or after fm_cvbs_init(). */
void fm_cvbs_set_std(fm_cvbs_demod_t *d, cvbs_std_t std)
{
    if (std != CVBS_STD_NTSC && std != CVBS_STD_PAL) std = CVBS_STD_AUTO;
    d->force_std = std;
    if (std == CVBS_STD_AUTO) {
        deemph_reset_state(d);
        despiker_reset(d);
        return;
    }

    const uint32_t fs = d->sample_rate_hz ? d->sample_rate_hz : 15360000u;
    d->detected_std = std;
    d->nom_line_samples = (float)fs /
                          (std == CVBS_STD_PAL ? 15625.0f : 15734.2657f);
    d->out_h = (std == CVBS_STD_PAL) ? 288 : 240;
    fm_cvbs_apply_std(d);
    pq_reset_burst_and_hist(d);
}

void fm_cvbs_set_gap(fm_cvbs_demod_t *d, uint32_t missing_samples)
{
    d->gap_missing_samples = missing_samples;
    if (missing_samples > 0u) {
        deemph_reset_state(d);
        despiker_reset(d);
    }
}

/* Line-locked timing recovery (the measured-edge analogue): a VTX crystal runs
 * about 1 % off the nominal standard rate, and every sample->line conversion
 * that divides by the nominal rate misplaces rows across capture gaps — the
 * visible roll.  `line_avg_x100` is the measured mean H-sync interval (x100);
 * once it is available and within 5 % of nominal, use it instead of the
 * nominal rate.  Before the first measurement (or on an implausible value)
 * the nominal rate is returned, so behaviour is unchanged until the signal
 * has been measured. */
static float fm_eff_line_samples(const fm_cvbs_demod_t *d)
{
    float nom = d->nom_line_samples;
    if (!(nom > 1.0f)) nom = 976.0f;
    if (d->line_avg_x100 > 0u) {
        float meas = (float)d->line_avg_x100 / 100.0f;
        if (meas > nom * 0.95f && meas < nom * 1.05f) return meas;
    }
    return nom;
}

static inline void pub_notify(fm_cvbs_demod_t *d, int event)
{
    if (d->pub_hook) d->pub_hook(d->pub_ctx, d, event);
}

void fm_cvbs_set_pub_hook(fm_cvbs_demod_t *d, fm_cvbs_pub_hook_t hook, void *ctx)
{
    d->pub_hook = hook;
    d->pub_ctx = ctx;
}

void fm_cvbs_set_row_hook(fm_cvbs_demod_t *d,
                          void (*hook)(void *ctx, fm_cvbs_demod_t *d, int y),
                          void *ctx)
{
    d->row_hook = hook;
    d->row_hook_ctx = ctx;
}

/* Keep old pixels for holdover, but never count an earlier field as fresh. */
static void discard_coverage(fm_cvbs_demod_t *d)
{
    for (int i = 0; i < CVBS_OUT_H_MAX; ++i) {
        d->row_written[i] = d->row_blank[i] = d->row_interp[i] = 0;
        d->row_queued[i] = 0;
        d->row_done_id[i] = 0xffffffffu;
    }
}

/* A capture-window restart invalidates every pending deletion decision.  The
 * provisional rows were decoded from samples before the restart, on the
 * flywheel grid: they are what the pre-repair path would have painted. */
static void gap_state_reset(fm_cvbs_demod_t *d)
{
    gap_pending_clear(d);
    d->vsync_virtual = 0;
}

/* Gap between two capture windows.  If the row is known, keep it: advance the
 * field phase by the exact number of missing samples and stay placed, so the lines
 * in this window land on their real rows instead of being staged and dropped.
 *
 * The phase is a sample count, not a line count, because an interlaced field is
 * 312.5 (PAL) or 262.5 (NTSC) lines.  Advancing a whole-line counter loses half a
 * line per field, which after a handful of gaps is several rows of drift — the
 * reason the first attempt at this (whole lines, `cur_line % 312`) showed no gain.
 * A gap therefore advances the phase by `missing` exactly, wraps by the *field*
 * period (not by the active-line count) and flips the field parity on each wrap.
 * The H-sync phase still has to re-lock: the sub-line offset is unknown, so the
 * first line after the gap may be short. */
static void fm_cvbs_gap(fm_cvbs_demod_t *d)
{
    uint32_t missing = d->gap_missing_samples;
    d->gap_missing_samples = 0u;
    if (!d->seq_valid || missing == 0u || d->line_unplaced || !d->vsync_count) {
        d->gap_lines = 0;
        fm_cvbs_reset_line(d);
        return;
    }
    pub_notify(d, FM_CVBS_PUB_ABORT);
    float nls = fm_eff_line_samples(d);
    if (!(nls > 1.0f)) nls = (float)(d->sample_rate_hz ? d->sample_rate_hz : 15360000u) / 15625.0f;
    /* Keep the field wrap on the same line clock as the row prediction below.
     * field_phase counts real samples and a field is a fixed 262.5/312.5 lines,
     * so the field ends after (field_period / nom_line_samples) *measured* lines.
     * Scaling the nominal period by (measured / nominal) puts the parity flip and
     * the row clamp on the true field boundary instead of ~3.6 lines late; with no
     * measurement fm_eff_line_samples() returns nominal and this is a no-op. */
    float nom = d->nom_line_samples;
    float period = (nom > 1.0f && d->field_period > 0.0f)
                     ? (d->field_period / nom) * nls
                     : d->field_period;
    if (!(period > nls)) period = 312.5f * nls;

    d->field_phase += (float)(d->sample_pos - d->phase_pos) + (float)missing;
    d->phase_pos = d->sample_pos;
    d->last_hsync_pos = d->last_vsync_pos = 0;
    if (d->field_phase >= period) discard_coverage(d);
    while (d->field_phase >= period) {
        d->field_phase -= period;
        d->field_parity ^= 1;
    }

    int lines = (int)(d->field_phase / nls + 0.5f);
    if (lines < 0) lines = 0;
    /* Keep the predicted row inside one field; the next V-sync re-anchors anyway. */
    int max_lines = (int)(period / nls) - 1;
    if (lines > max_lines) lines = max_lines;
    d->cur_line  = lines;
    d->gap_lines = lines;
    d->chroma_hist = 0;
    d->vsync_cooldown -= (int)((float)missing / nls);
    if (d->vsync_cooldown < 0) d->vsync_cooldown = 0;
    d->stage_n       = 0;
    d->stage_lost    = 0;
    d->resync        = 1;
    d->skip_line     = 1;
    d->in_sync       = 0;
    d->sync_run      = 0;
    d->sync_int      = 0.0f;
    d->line_len      = 0;
    d->line_pos      = 0.0f;
    d->prev_i        = 0;
    d->prev_q        = 0;
    gap_state_reset(d);
    pq_reset_burst_and_hist(d);
}

void fm_cvbs_reset_line(fm_cvbs_demod_t *d)
{
    pub_notify(d, FM_CVBS_PUB_ABORT);
    discard_coverage(d);
    gap_state_reset(d);
    d->cur_line = 0;
    d->sync_height_avg = 0;
    d->chroma_hist = 0;
    d->sync_thr_locked = 0.0f;
    d->skip_line = 0;
    d->gap_missing_samples = 0;
    d->last_hsync_pos = d->last_vsync_pos = 0;
    /* Samples were dropped between capture windows: the line counter no longer tells
     * where we are inside the field, and the daemon sleeps between captures, so a
     * staged line from the previous window is not adjacent to this window's V-sync.
     * Drop the staged tail and re-lock on the next H-sync edge. */
    d->stage_n       = 0;
    d->stage_lost    = 0;
    d->line_unplaced = 1;
    d->resync        = 1;
    d->in_sync       = 0;
    d->sync_run      = 0;
    d->sync_int      = 0.0f;
    d->line_len      = 0;
    d->line_pos      = 0.0f;
    d->prev_i        = 0;
    d->prev_q        = 0;
    pq_reset_burst_and_hist(d);
}

/* Colour killer: a burst is accepted when its power clears both an absolute floor
 * and a multiple of the measured back-porch noise.  A real radio chain can deliver a
 * burst well below the nominal 40 IRE level, so the gate is relative, not fixed. */
#define CK_MIN_AMP2    0.0012f   /* absolute floor, amp^2 (100 IRE = 1.0) */
#define CK_MAX_AMP2    0.16f     /* reject broadband back-porch FM spikes */
#define CK_SNR_K       3.0f      /* burst power must exceed K x the correlated noise power */
#define CK_HYST        0.35f     /* easier to stay locked than to lock */
#define CK_GAIN_MIN    1.0f
#define CK_GAIN_MAX    8.0f      /* restores saturation when the chain attenuates burst */
#define CK_HOLD        4         /* good lines kept as grace after a bad one */
#define BURST_NOM_AMP  0.2f      /* 20 IRE peak (40 IRE pp) burst amplitude, normalised to 100 IRE (G3 ACC nominal) */

static void fill_black(uint32_t *dst)
{
    for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = 0xff000000u;
}

/* ---- Motion-adaptive temporal filter and lost-line hold ----
 * Clean-room implementation of the Tinkerglass temporal_filter and
 * hold_lost_lines ideas (see README.md): still pixels are mixed with the
 * same line of the previous field of the same parity, weighted by local
 * motion; moving areas are left untouched.  No extra frame is delayed: the
 * history only feeds the current pixel.  The host supplies the history
 * buffer because the freestanding daemon cannot allocate memory. */
static inline int temporal_luma(uint32_t p)
{
    return (int)((77u * ((p >> 16) & 0xffu) +
                  150u * ((p >> 8) & 0xffu) +
                   29u * (p & 0xffu)) >> 8);
}

static void temporal_row_apply(fm_cvbs_demod_t *d, uint32_t *row,
                               int y, int parity)
{
    if (!d || !row || !d->tf_prev) return;
    if (y < 0 || y >= CVBS_OUT_H_MAX) return;
    const int h = d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX ? d->out_h : 240;
    if (y >= h) return;
    parity &= 1;
    uint32_t *prev = d->tf_prev +
        (parity * CVBS_OUT_H_MAX + y) * CVBS_OUT_W;
    if (!d->tf_valid[parity][y] || !d->tf_on || d->row_blank[y]) {
#if defined(__aarch64__)
        for (int x = 0; x < CVBS_OUT_W; x += 16) {
            uint32x4_t a = vld1q_u32(row + x);
            uint32x4_t b = vld1q_u32(row + x + 4);
            uint32x4_t c = vld1q_u32(row + x + 8);
            uint32x4_t e = vld1q_u32(row + x + 12);
            vst1q_u32(prev + x, a);
            vst1q_u32(prev + x + 4, b);
            vst1q_u32(prev + x + 8, c);
            vst1q_u32(prev + x + 12, e);
        }
#else
        for (int x = 0; x < CVBS_OUT_W; x += 4) {
            prev[x] = row[x];
            prev[x + 1] = row[x + 1];
            prev[x + 2] = row[x + 2];
            prev[x + 3] = row[x + 3];
        }
#endif
        d->tf_valid[parity][y] = 1;
        d->tf_held[parity][y] = 0;
        return;
    }

    int16_t ldiff[CVBS_OUT_W];
    for (int x = 0; x < CVBS_OUT_W; x++) {
        int dl = temporal_luma(row[x]) - temporal_luma(prev[x]);
        ldiff[x] = (int16_t)dl;
    }
    /* More mixing as the link gets noisier, matching the decoder's own
     * noise estimate; clean pictures only blend very alike neighbours. */
    int reach = 12 + (d->pq_level * 28 + 128) / 256;
    if (reach < 12) reach = 12;
    if (reach > 40) reach = 40;
    const int scale = (128 * 256) / reach;

    for (int x = 0; x < CVBS_OUT_W; x++) {
        int sum = 0;
        for (int k = -2; k <= 2; k++) {
            int xi = x + k;
            if (xi < 0) xi = 0;
            if (xi >= CVBS_OUT_W) xi = CVBS_OUT_W - 1;
            int v = ldiff[xi];
            sum += v < 0 ? -v : v;
        }
        const int mean = sum / 5;
        int w = mean < reach ? ((reach - mean) * scale) >> 8 : 0;
        if (w > 128) w = 128;
        uint32_t a = row[x], b = prev[x];
        if (w) {
            const uint32_t inv = (uint32_t)(256 - w);
            const uint32_t ww = (uint32_t)w;
            uint32_t r = (((a >> 16) & 0xffu) * inv + ((b >> 16) & 0xffu) * ww + 128u) >> 8;
            uint32_t g = (((a >> 8) & 0xffu) * inv + ((b >> 8) & 0xffu) * ww + 128u) >> 8;
            uint32_t bl = ((a & 0xffu) * inv + (b & 0xffu) * ww + 128u) >> 8;
            a = 0xff000000u | (r << 16) | (g << 8) | bl;
        }
        row[x] = a;
        prev[x] = a;
    }
    d->tf_valid[parity][y] = 1;
    d->tf_held[parity][y] = 0;
}

/* Show the same line of the previous frame while a field is missing it, for
 * at most two fields in a row (the hold_lost_lines rule in Tinkerglass). */
static int temporal_hold_row(fm_cvbs_demod_t *d, int y)
{
    if (!d || !d->tf_prev || !d->hold_lost_on) return 0;
    if (y < 0 || y >= CVBS_OUT_H_MAX) return 0;
    const int h = d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX ? d->out_h : 240;
    if (y >= h) return 0;
    const int p = d->field_parity & 1;
    if (!d->tf_valid[p][y] || d->tf_held[p][y] >= 2 || d->row_blank[y])
        return 0;
    const uint32_t *prev = d->tf_prev +
        (p * CVBS_OUT_H_MAX + y) * CVBS_OUT_W;
    uint32_t *dst = &d->fb[y * CVBS_OUT_W];
    for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = prev[x];
    d->tf_held[p][y]++;
    d->row_interp[y] = 1;
    d->interp_rows++;
    return 1;
}

/* Gap repair uses the same-parity previous-field history even when the global
 * lost-signal hold is off.  It is limited to the bounded hole left by one
 * detected mid-field sample deletion, never used for ordinary quality drops. */
static int gap_can_hold(const fm_cvbs_demod_t *d, int y)
{
    if (!d || !d->tf_prev) return 0;
    if (y < 0 || y >= CVBS_OUT_H_MAX) return 0;
    const int h = d->out_h > 0 && d->out_h <= CVBS_OUT_H_MAX ? d->out_h : 240;
    if (y >= h) return 0;
    const int p = d->field_parity & 1;
    return d->tf_valid[p][y] && d->tf_held[p][y] < 2 && !d->row_blank[y];
}

static int gap_hold_row(fm_cvbs_demod_t *d, int y)
{
    if (!gap_can_hold(d, y)) return 0;
    const int p = d->field_parity & 1;
    const uint32_t *prev = d->tf_prev +
        (p * CVBS_OUT_H_MAX + y) * CVBS_OUT_W;
    uint32_t *dst = &d->fb[y * CVBS_OUT_W];
    for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = prev[x];
    d->tf_held[p][y]++;
    d->row_interp[y] = 1;
    d->interp_rows++;
    d->rows_gap_held_cur++;
    return 1;
}

/* Place the staged lines backwards from a V-sync that just arrived. */
static __attribute__((noinline)) void place_staged(fm_cvbs_demod_t *d)
{
    const int is_pal      = (d->detected_std == CVBS_STD_PAL);
    const int first_active = d->first_active;
    const int active_h     = is_pal ? 288 : 240;

    int n = d->stage_n;
    if (n <= 0 || d->stage_lost) {
        d->stage_n = 0;
        d->stage_lost = 0;
        d->line_unplaced = 0;
        return;
    }

    int flen = d->field_len_hint;
    if (flen < 200 || flen > 350) flen = is_pal ? 312 : 262;

    /* Oldest staged line sits at field line (flen - n). */
    int base  = flen - n - first_active;
    int first = (d->stage_head - n + CVBS_STAGE_LINES) % CVBS_STAGE_LINES;
    for (int k = 0; k < n; k++) {
        int y = base + k;
        if (y < 0 || y >= active_h) continue;
        const uint32_t *src = &d->stage[((first + k) % CVBS_STAGE_LINES) * CVBS_OUT_W];
        uint32_t *dst = &d->fb[y * CVBS_OUT_W];
        for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = src[x];
        d->row_written[y] = 1;
        d->row_interp[y] = 0;
        d->row_blank[y] = d->stage_blank[(first + k) % CVBS_STAGE_LINES];
        temporal_row_apply(d, dst, y, d->field_parity);
    }
    d->stage_n = 0;
    d->stage_lost = 0;
    d->line_unplaced = 0;
}

/* Rebuild rows that the field never produced (a lost window, or a line too short to
 * decode) from the nearest written rows above and below.  Rows with no neighbour at
 * all keep the previous field's content. */
static __attribute__((noinline)) void interpolate_missing(fm_cvbs_demod_t *d)
{
    const int h = d->out_h > 0 ? d->out_h : 240;
    int y = 0;
    while (y < h) {
        if (d->row_written[y]) { y++; continue; }
        int y0 = y;
        while (y < h && !d->row_written[y]) y++;
        int y1 = y;
        /* A bounded hole from a detected mid-field deletion gets same-parity
         * history instead of a 31-row vertical smear. */
        if (d->gap_events_cur == 1u && (y1 - y0) <= 40) {
            int all_holdable = 1;
            for (int r = y0; r < y1; r++) {
                if (!gap_can_hold(d, r)) { all_holdable = 0; break; }
            }
            if (all_holdable) {
                for (int r = y0; r < y1; r++) gap_hold_row(d, r);
                continue;
            }
        }
        /* Extend #83's repair to 40 rows only between two picture rows.
         * Do not stretch one edge row over a large part of a moving field. */
        int wide_gap = (y1-y0 > 40) ||
            (y1-y0 > 4 && (y0 == 0 || y1 == h ||
             d->row_blank[y0-1] || d->row_blank[y1]));
        /* A lost window or a field with no rows left: show the same-parity
         * frame's line (up to two fields) before falling back to the old
         * framebuffer content. */
        if (wide_gap) {
            for (int r = y0; r < y1; r++) temporal_hold_row(d, r);
            continue;
        }
        const uint32_t *above = (y0 > 0) ? &d->fb[(y0 - 1) * CVBS_OUT_W] : 0;
        const uint32_t *below = (y1 < h) ? &d->fb[y1 * CVBS_OUT_W] : 0;
        if (!above && !below) {
            for (int r = y0; r < y1; r++) temporal_hold_row(d, r);
            continue;
        }
        for (int r = y0; r < y1; r++) {
            uint32_t *dst = &d->fb[r * CVBS_OUT_W];
            if (above && below) {
                int a = r - (y0 - 1);       /* distance below the upper row */
                int b = y1 - r;             /* distance above the lower row */
                int ws = a + b;
                for (int x = 0; x < CVBS_OUT_W; x++) {
                    uint32_t ca = above[x], cb = below[x];
                    int rr = (((ca >> 16) & 0xff) * b + ((cb >> 16) & 0xff) * a) / ws;
                    int gg = (((ca >>  8) & 0xff) * b + ((cb >>  8) & 0xff) * a) / ws;
                    int bb = ((ca & 0xff) * b + (cb & 0xff) * a) / ws;
                    dst[x] = 0xff000000u | ((uint32_t)rr << 16) | ((uint32_t)gg << 8) | (uint32_t)bb;
                }
            } else if (above) {
                for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = above[x];
            } else {
                for (int x = 0; x < CVBS_OUT_W; x++) dst[x] = below[x];
            }
            d->row_interp[r] = 1;
            d->interp_rows++;
        }
    }
}

static void finish_rows(fm_cvbs_demod_t *d, int publish_event)
{
    uint32_t before = d->interp_rows;
    d->rows_gap_held_cur = 0;
    interpolate_missing(d);
    d->height_last = d->out_h;
    d->rows_interp = (uint16_t)(d->interp_rows - before);
    d->rows_last_field = d->rows_blank = 0;
    d->black_rows = d->black_bands = 0;
    int previous_black = 0;
    for (int y = 0; y < CVBS_OUT_H_MAX; ++y) {
        d->row_prev[y] = 0;
        if (y >= d->height_last) continue;
        if (d->row_blank[y]) d->rows_blank++;
        else if (d->row_written[y]) {
            d->rows_last_field++;
            d->row_prev[y] = 1;
        }
        int black = 1;
        for (int x = 0; x < CVBS_OUT_W; ++x)
            if (d->fb[y*CVBS_OUT_W+x] != 0xff000000u) { black = 0; break; }
        d->black_rows += black;
        d->black_bands += black && !previous_black;
        previous_black = black;
    }
    d->rows_held = d->height_last - d->rows_last_field - d->rows_interp - d->rows_blank;
    d->rows_gap_held = d->rows_gap_held_cur;
    d->gap_events_last = d->gap_events_cur;
    d->gap_events_cur = 0;
    pq_finish_field_sb(d);
    pq_finish_field_noise(d);
    if (publish_event) pub_notify(d, publish_event);
    discard_coverage(d);
}

/* Render one completed scanline from d->line_buf[0 .. d->line_len-1] into d->fb */
#ifdef ODJI_CVBS_NEON
#include "cvbs_neon.h"
#else
#define drain_batches() ((void)0)
#define neon_reset_vert_hist() ((void)0)
#endif

void fm_cvbs_flush_fb(fm_cvbs_demod_t *d)
{
    (void)d;
    drain_batches();
}

#ifdef ODJI_CVBS_PROFILE
#include "cvbs_profile.h"
uint64_t cvbs_line_ticks, cvbs_pixel_ticks, cvbs_lines, cvbs_fast, cvbs_full_color;
#define PROFILE_ROW(d) do { \
    uint64_t start_tick = cvbs_ticks(); \
    decode_scanline_pub(d); \
    cvbs_line_ticks += cvbs_ticks() - start_tick; \
} while (0)
#else
#define PROFILE_ROW(d) decode_scanline_pub(d)
#endif

static __attribute__((noinline)) void decode_scanline(fm_cvbs_demod_t *d)
{
    const int is_pal = (d->detected_std == CVBS_STD_PAL);
    const int first_active = d->first_active;
    const int active_h     = is_pal ? 288 : 240;
    d->out_h = active_h;
    /* PAL parity alternates every line even when the burst is rejected; the burst
     * resynchronises it below. */
    if (is_pal) d->pal_odd ^= 1;

    int y = d->cur_line - first_active;
    uint32_t *dst;
    if (!d->line_unplaced && d->skip_line) {
        /* First line after a capture gap: it began mid-signal, so its leading
         * samples are not picture.  Drop it rather than paint a torn row; the
         * neighbouring windows overlap it and interpolate_missing() can fill a
         * single-row hole at field end. */
        d->skip_line = 0;
        return;
    }
    if (d->line_unplaced) {
        /* No known row yet: stage the line; place_staged() addresses it at the next V-sync. */
        int slot = d->stage_head;
        d->stage_blank[slot] = 0;
        dst = &d->stage[slot * CVBS_OUT_W];
        d->stage_head = (slot + 1) % CVBS_STAGE_LINES;
        if (d->stage_n < CVBS_STAGE_LINES) d->stage_n++;
        else d->stage_lost = 1;
        y = -1;
    } else {
        if (y < 0 || y >= active_h) return;
        dst = &d->fb[y * CVBS_OUT_W];
    }
    if (d->line_len < 64) {
        /* Too short to decode.  While unplaced it must still occupy a ring slot so the
         * rest stay aligned; once placed, leave the row alone and let
         * interpolate_missing() rebuild it from its neighbours at field end. */
        if (d->line_unplaced) {
            fill_black(dst);
            d->stage_blank[(d->stage_head + CVBS_STAGE_LINES - 1) % CVBS_STAGE_LINES] = 1;
        }
        return;
    }

    const int pq_on = (d->pq_mode != CVBS_PQ_SHARP);
    const int pq_rescue = (d->pq_mode == CVBS_PQ_RESCUE);
    const float fs = (float)d->sample_rate_hz;
    const float us_to_s = d->us_to_s;

    /* Zero-latency linear FM click interpolation (legacy absolute clicker only).
     * Neighbor despiking already replaced isolated spikes sample-by-sample. */
    if (d->line_has_raw) {
        if (d->despiker_mode == CVBS_DESPIKER_LEGACY &&
            pq_on && d->declick_on && d->pq_line_clicks > 0u) {
            const float thr = d->pq_click_thr;
            const int len = d->line_len;
            const float alpha = d->lpf_alpha;
            int j = 0;
            while (j < len) {
                float rv = d->raw_buf[j];
                if (rv <= thr && rv >= -thr) { j++; continue; }
                int e = j + 1;
                while (e < len && e < j + 8) {
                    float re = d->raw_buf[e];
                    if (re <= thr && re >= -thr) break;
                    e++;
                }
                float a = (j > 0) ? d->raw_buf[j - 1] : ((e < len) ? d->raw_buf[e] : 0.0f);
                float b = (e < len) ? d->raw_buf[e] : a;
                float inv_n = 1.0f / (float)(e - j + 1);
                for (int t = j; t < e; t++) {
                    d->raw_buf[t] = a + (b - a) * ((float)(t - j + 1) * inv_n);
                }
                int r_end = e + 10;
                if (r_end > len) r_end = len;
                float y_s = (j > 0) ? d->line_buf[j - 1] : d->raw_buf[j];
                for (int t = j; t < r_end; t++) {
                    y_s += alpha * (d->raw_buf[t] - y_s);
                    d->line_buf[t] = y_s;
                }
                j = e;
            }
        }
        if (d->pq_line_clicks > 0u) {
            if (pq_on && d->declick_on)
                d->pq_field_clicks += d->pq_line_clicks;
            d->pq_line_clicks = 0u;
        }
    }

    /* Standard video line geometry (measured from H-sync falling edge = 0 us),
     * precomputed in fm_cvbs_apply_std():
     *   Sync tip:    0.0 ..  4.7 us
     *   Back porch:  4.7 ..  9.4 us  (color burst ~5.3 .. 7.8 us)
     *   Active video: 9.4 .. 62.0 us (NTSC, 52.6 us) / 10.5 .. 62.5 us (PAL, 52.0 us)
     */
    int bp_s0 = d->bp_s0;
    int bp_s1 = d->bp_s1;
    int st_s0 = d->st_s0;
    int st_s1 = d->st_s1;
    if (bp_s1 >= d->line_len) bp_s1 = d->line_len - 1;
    if (st_s1 >= d->line_len) st_s1 = d->line_len - 1;

    /* Per-line DC clamping using this line's sync-tip and back-porch averages */
    float sync_avg = 0.0f;
    int sync_n = 0;
    for (int i = st_s0; i < st_s1; i++) { sync_avg += d->line_buf[i]; sync_n++; }
    if (sync_n > 0) sync_avg /= (float)sync_n;
    else sync_avg = d->sync_level;

    float blank_avg = 0.0f;
    int blank_n = 0;
    for (int i = bp_s0; i < bp_s1; i++) { blank_avg += d->line_buf[i]; blank_n++; }
    if (blank_n > 0) blank_avg /= (float)blank_n;
    else blank_avg = sync_avg + 0.286f * (d->white_level - d->sync_level);

    if (!d->line_unplaced) d->row_blank[y] = 0;

    /* Vertical-interval line (equalising or broad pulse): sync is low again at
     * ~32.3..33.5 us where a normal line carries picture.  Draw it black instead of
     * a torn row.  Only a pulse that reaches down to the sync tip counts: picture
     * (even a very dark scene) sits at or above blanking level, so a loose trigger
     * mis-draws dark active lines as harsh pure-black bands (observed on G3, ap8,
     * dark scene: ratio 20-40 % rows scattered through the field).  0.15 of the
     * sync-to-blanking range keeps genuine V-blank pulses (ratio ~0) and rejects
     * dark picture. */
    {
        int w0 = (int)(32.3f * us_to_s);
        int w1 = (int)(33.5f * us_to_s);
        if (w1 > w0 && w1 < d->line_len) {
            float m = 0.0f;
            for (int i = w0; i < w1; i++) m += d->line_buf[i];
            m /= (float)(w1 - w0);
            if (d->vbi_blank_on && (blank_avg - sync_avg) > 0.05f &&
                m < sync_avg + 0.15f * (blank_avg - sync_avg)) {
                fill_black(dst);
                if (d->line_unplaced)
                    d->stage_blank[(d->stage_head + CVBS_STAGE_LINES - 1) % CVBS_STAGE_LINES] = 1;
                else {
                    d->row_blank[y] = d->row_written[y] = 1;
                    temporal_row_apply(d, dst, y, d->field_parity);
                }
                d->vbi_blanked++;
                return;
            }
        }
    }

    /* Sync pulse height = 0.2857 of full composite swing (40 IRE / 140 IRE).
     * Blend per-line sync height with global envelope for noise immunity. */
    float line_sync_h = blank_avg - sync_avg;
    float glob_span   = d->white_level - d->sync_level;
    if (glob_span < 0.05f) glob_span = 0.05f;
    /* Estimate the 40 IRE reference across lines. A single noisy porch
     * must not set the gain of that same row. Only repair an envelope
     * that has fallen below 80% of its expected 140 IRE span. */
    if (line_sync_h > 0.02f) {
        if (d->sync_height_avg == 0) d->sync_height_avg = line_sync_h;
        else d->sync_height_avg += 0.125f * (line_sync_h - d->sync_height_avg);
    }
    if (glob_span < 2.8f * d->sync_height_avg) {
        glob_span = 3.5f * d->sync_height_avg;
        float b_lo = sync_avg + 0.20f * glob_span;
        float b_hi = sync_avg + 0.40f * glob_span;
        if (blank_avg < b_lo) blank_avg = b_lo;
        if (blank_avg > b_hi) blank_avg = b_hi;
    }
    float video_span = glob_span * 0.7143f;
    if (line_sync_h > glob_span * 0.14f && line_sync_h < glob_span * 0.45f) {
        /* 40 IRE sync -> 100 IRE white = 2.5 * sync_h.  Prefer this per-line
         * sync-derived span: the 450 kHz white-envelope peak tracker reads
         * ~2-4 % low on sustained white, which over-gains mid-tones and grey. */
        video_span = 0.90f * (line_sync_h * 2.5f) + 0.10f * video_span;
        /* Anchor sync_thr_locked at exact 50% sync-to-blanking midpoint (20 IRE, bright-scene invariant) */
        if (d->hsync_locked) {
            float mid = 0.5f * (sync_avg + blank_avg);
            d->sync_thr_locked = (d->sync_thr_locked == 0.0f) ? mid : (0.75f * d->sync_thr_locked + 0.25f * mid);
        }
    } else if (line_sync_h >= glob_span * 0.45f && line_sync_h <= glob_span) {
        /* Dark-scene guard: when scene has little white, keep sync-derived span valid. */
        video_span = 2.0f * line_sync_h + (line_sync_h - glob_span * 0.45f);
    }
    if (video_span < 0.04f) video_span = 0.04f;
    float inv_video_span = 1.0f / video_span;

    /* Sync-tip noise meter on the filtered sync-tip interior (flat by definition,
     * immune to out-of-band FM f^2 noise and H-sync edge leakage at 7.68 MSPS). */
    if (pq_on && !d->line_unplaced && d->line_has_raw) {
        int nm0 = (int)(1.2f * us_to_s);
        int nm1 = (int)(3.6f * us_to_s);
        if (nm0 < 1) nm0 = 1;
        if (nm1 > d->line_len - 1) nm1 = d->line_len - 1;
        if (nm1 - nm0 > 6) {
            float q = 0.0f;
            for (int i = nm0 + 1; i < nm1; i++) {
                float dv = d->line_buf[i] - d->line_buf[i - 1];
                q += dv * dv;
            }
            float per = q / (2.0f * (float)(nm1 - nm0 - 1));
            d->pq_noise_acc += per * inv_video_span * inv_video_span;
            d->pq_noise_lines++;
        }
    }

    /* Steady field-median black & span reference for pixel luminance. */
    float use_blank = blank_avg;
    float use_inv_span = inv_video_span;
    if (!d->line_unplaced && d->line_has_raw) {
        pq_collect_sb(d, blank_avg, video_span);
        if (d->sb_spn_held >= 0.04f) {
            use_blank = d->sb_blk_held;
            use_inv_span = 1.0f / d->sb_spn_held;
        }
    }
    if (d->ntsc_setup && !is_pal) {
        use_blank += 0.075f / use_inv_span;
        use_inv_span *= (1.0f / 0.925f);
    }

    /* Optional quadrature color burst phase lock (requires fs >= 10 MSPS) */
    int use_chroma = 0;
    float burst_cos = d->burst_cos, burst_sin = d->burst_sin;
    float chroma_gain = d->chroma_gain;
    const float w_sc = d->w_sc;

    if (d->enable_color && fs >= 10000000.0f && bp_s1 > bp_s0 + 12) {
        int cb0 = d->cb0;
        int cb1 = d->cb1;
        if (cb1 > d->line_len - 1) cb1 = d->line_len - 1;
        float acc_c = 0.0f, acc_s = 0.0f, acc_2 = 0.0f;
        int cn = 0;
        for (int i = cb0; i < cb1; i++) {
            float v = (d->line_buf[i] - blank_avg) * inv_video_span;
            float ph = w_sc * (float)i;
            acc_c += v * fast_cosf(ph);
            acc_s += v * fast_sinf(ph);
            acc_2 += v * v;
            cn++;
        }
        if (cn > 8) {
            acc_c = (2.0f * acc_c) / (float)cn;
            acc_s = (2.0f * acc_s) / (float)cn;
            float amp2 = acc_c * acc_c + acc_s * acc_s;
            d->last_burst_amp = amp2;

            float total = acc_2 / (float)cn;
            float noise_p = total - 0.5f * amp2;
            if (noise_p < 0.0f) noise_p = 0.0f;
            d->colour_noise = (d->colour_noise <= 0.0f) ? noise_p
                                                        : (0.85f * d->colour_noise + 0.15f * noise_p);
            float n2 = d->colour_noise;

            if (noise_p > 1e-9f) {
                float snr_lin = amp2 * (float)cn / (4.0f * noise_p);
                if (snr_lin < 1.0f) snr_lin = 1.0f;
                float snr_db = 10.0f * fast_log10f(snr_lin);
                d->est_snr_db = (d->est_snr_db == 0.0f)
                                    ? snr_db
                                    : (0.9f * d->est_snr_db + 0.1f * snr_db);
            }

            if (pq_on || d->pq_mode == CVBS_PQ_SHARP) {
                /* 2nd-order burst flywheel in free-running subcarrier frame (supports
                 * real continuous-subcarrier cameras) with line-frame coherence fallback
                 * (for H-sync-reset generators/OSD chips). */
                const float fsc = is_pal ? 4433618.75f : 3579545.45f;
                const uint64_t start = d->cur_line_start_pos;
                const double cyc = (double)start * ((double)fsc / (double)fs);
                const float fph = (float)(cyc - (double)(uint64_t)cyc) * TWO_PI_F;
                const float cr = fast_cosf(fph), sr = fast_sinf(fph);
                const float ar_f = acc_c * cr - acc_s * sr;
                const float ai_f = -acc_s * cr - acc_c * sr;

                const int l_len = (d->line_len > 64) ? d->line_len : (int)d->nom_line_samples;
                const uint64_t dstart = (d->bf_last_start && start > d->bf_last_start)
                                            ? (start - d->bf_last_start) : 0u;
                const uint64_t k1 = (l_len > 0) ? ((dstart + (uint64_t)l_len / 2u) / (uint64_t)l_len) : 0u;
                const int follows = d->bf_last_start && k1 >= 1u && k1 <= 48u &&
                                    dstart + (uint64_t)l_len / 12u > k1 * (uint64_t)l_len &&
                                    dstart < k1 * (uint64_t)l_len + (uint64_t)l_len / 12u;
                if (!follows) {
                    if (is_pal) d->bf_mvalid[0] = d->bf_mvalid[1] = 0;
                    d->bf_cls = 0;
                } else if (is_pal) {
                    d->bf_cls ^= (int)(k1 & 1u);
                }
                d->bf_last_start = start;
                int c = is_pal ? d->bf_cls : 0;

                float snr_gate = CK_SNR_K * 4.0f * n2 / (float)cn;
                float gate_fb = CK_MIN_AMP2;
                if (snr_gate > gate_fb) gate_fb = snr_gate;
                if (d->colour_hold > 0 || d->bf_locked) gate_fb *= CK_HYST;
                int direct_ok = (amp2 > gate_fb && amp2 < CK_MAX_AMP2);

                float sig_amp2 = amp2 - 4.0f * n2 / (float)cn;
                if (sig_amp2 < 0.5f * amp2) sig_amp2 = 0.5f * amp2;

                int plausible = (amp2 > 0.0005f && amp2 < CK_MAX_AMP2 &&
                                 (d->bf_locked || amp2 > snr_gate));
                int usable = 0, k = 0;
                float ar = d->bf_line_frame ? acc_c : ar_f;
                float ai = d->bf_line_frame ? -acc_s : ai_f;
                float pr = 0.0f, pi = 0.0f;

                /* After VBI/dropped lines in PAL, pick the class with highest coherence
                 * so interlaced 312.5-line VBI half-line parity stays aligned. */
                if (is_pal && d->bf_locked && k1 > 2u && plausible) {
                    float best_coh = -1.0f;
                    int best_c = c;
                    for (int i = 0; i < 2; i++) {
                        if (!d->bf_mvalid[i] || start <= d->bf_mstart[i] || l_len <= 0) continue;
                        int ki = (int)((start - d->bf_mstart[i] + (uint64_t)l_len / 2u) / (uint64_t)l_len);
                        if (ki < 1 || ki > 64) continue;
                        float pi_r = d->bf_mc[i], pi_i = d->bf_ms[i];
                        if (!d->bf_line_frame) {
                            float t = d->bf_turn * (float)ki;
                            float tc = fast_cosf(t), ts = fast_sinf(t);
                            float nr = pi_r * tc - pi_i * ts;
                            float ni = pi_r * ts + pi_i * tc;
                            pi_r = nr; pi_i = ni;
                        }
                        float sr2 = ar + pi_r, si2 = ai + pi_i;
                        float ci = (sr2 * sr2 + si2 * si2) /
                                   (2.0f * (amp2 + pi_r * pi_r + pi_i * pi_i) + 1e-20f);
                        if (ci > best_coh) { best_coh = ci; best_c = i; }
                    }
                    if (best_coh > 0.0f) {
                        c = best_c;
                        d->bf_cls = c;
                    }
                }

                if (!d->bf_locked) {
                    /* Track both free-running (real continuous-subcarrier cameras)
                     * and line-frame (H-sync-reset generators/OSD) candidates until
                     * one achieves 6 coherent lines; pure noise locks neither. */
                    int f_ok = 0, l_ok = 0;
                    if (plausible) {
                        if (d->bf_mvalid[c]) {
                            float sr2 = ar_f + d->bf_mc[c], si2 = ai_f + d->bf_ms[c];
                            float cf = (sr2 * sr2 + si2 * si2) /
                                       (2.0f * (amp2 + d->bf_mc[c] * d->bf_mc[c] + d->bf_ms[c] * d->bf_ms[c]) + 1e-20f);
                            f_ok = (cf >= 0.72f);
                        } else {
                            d->bf_mc[c] = ar_f; d->bf_ms[c] = ai_f;
                            d->bf_mstart[c] = start; d->bf_mvalid[c] = 1;
                        }
                        if (d->bf_lmvalid[c]) {
                            float alr = acc_c, ali = -acc_s;
                            float lr2 = alr + d->bf_lmc[c], li2 = ali + d->bf_lms[c];
                            float cl = (lr2 * lr2 + li2 * li2) /
                                       (2.0f * (amp2 + d->bf_lmc[c] * d->bf_lmc[c] + d->bf_lms[c] * d->bf_lms[c]) + 1e-20f);
                            l_ok = (cl >= 0.72f);
                        } else {
                            d->bf_lmc[c] = acc_c; d->bf_lms[c] = -acc_s;
                            d->bf_lmvalid[c] = 1;
                        }
                    }
                    if (f_ok) {
                        d->bf_mc[c] += 0.25f * (ar_f - d->bf_mc[c]);
                        d->bf_ms[c] += 0.25f * (ai_f - d->bf_ms[c]);
                        d->bf_mstart[c] = start;
                        d->bf_vote++;
                    } else {
                        d->bf_vote = (d->bf_vote > 2) ? (d->bf_vote - 2) : 0;
                        if (plausible) { d->bf_mc[c] = ar_f; d->bf_ms[c] = ai_f; d->bf_mstart[c] = start; d->bf_mvalid[c] = 1; }
                    }
                    if (l_ok) {
                        d->bf_lmc[c] += 0.25f * (acc_c - d->bf_lmc[c]);
                        d->bf_lms[c] += 0.25f * (-acc_s - d->bf_lms[c]);
                        d->bf_lvote++;
                    } else {
                        d->bf_lvote = (d->bf_lvote > 2) ? (d->bf_lvote - 2) : 0;
                        if (plausible) { d->bf_lmc[c] = acc_c; d->bf_lms[c] = -acc_s; d->bf_lmvalid[c] = 1; }
                    }
                    if (d->bf_vote >= 6) {
                        d->bf_locked = 1;
                        d->bf_line_frame = 0;
                        d->bf_bad = 0;
                        usable = 1;
                        float amp = sig_amp2;
                        for (int it = 0; it < 5; it++) amp = 0.5f * (amp + sig_amp2 / (amp + 1e-9f));
                        d->bf_amp_ema = amp;
                    } else if (d->bf_lvote >= 6) {
                        d->bf_locked = 1;
                        d->bf_line_frame = 1;
                        d->bf_bad = 0;
                        for (int i = 0; i < 2; i++) {
                            if (d->bf_lmvalid[i]) {
                                d->bf_mc[i] = d->bf_lmc[i];
                                d->bf_ms[i] = d->bf_lms[i];
                                d->bf_mstart[i] = start;
                                d->bf_mvalid[i] = 1;
                            } else {
                                d->bf_mvalid[i] = 0;
                            }
                        }
                        d->bf_turn = 0.0f;
                        usable = 1;
                        float amp = sig_amp2;
                        for (int it = 0; it < 5; it++) amp = 0.5f * (amp + sig_amp2 / (amp + 1e-9f));
                        d->bf_amp_ema = amp;
                    }
                } else if (d->bf_line_frame) {
                    /* H-sync-reset line-frame mode: accept valid bursts without rejecting
                     * +/-1..2 sample H-sync jitter that wraps subcarrier phase; hold the
                     * flywheel reference on corrupted burst windows. */
                    ar = acc_c;
                    ai = -acc_s;
                    usable = direct_ok;
                    if (usable) {
                        if (d->bf_mvalid[c]) {
                            d->bf_mc[c] += 0.25f * (ar - d->bf_mc[c]);
                            d->bf_ms[c] += 0.25f * (ai - d->bf_ms[c]);
                        } else {
                            d->bf_mc[c] = ar;
                            d->bf_ms[c] = ai;
                        }
                        d->bf_mstart[c] = start;
                        d->bf_mvalid[c] = 1;
                        if (d->bf_bad > 0) d->bf_bad--;
                        float amp = sig_amp2;
                        for (int it = 0; it < 5; it++) amp = 0.5f * (amp + sig_amp2 / (amp + 1e-9f));
                        d->bf_amp_ema = (d->bf_amp_ema <= 0.0f) ? amp
                                                                 : (d->bf_amp_ema + 0.125f * (amp - d->bf_amp_ema));
                    } else {
                        d->bf_bad += 2;
                        if (d->bf_bad > 6) {
                            d->bf_vote = d->bf_lvote = d->bf_bad = d->bf_locked = 0;
                            d->bf_mvalid[0] = d->bf_mvalid[1] = 0;
                            d->bf_lmvalid[0] = d->bf_lmvalid[1] = 0;
                            d->bf_turn = 0.0f;
                        }
                    }
                } else {
                    ar = ar_f;
                    ai = ai_f;
                    if (!d->bf_mvalid[c] && plausible) {
                        d->bf_mc[c] = ar;
                        d->bf_ms[c] = ai;
                        d->bf_mstart[c] = start;
                        d->bf_mvalid[c] = 1;
                        usable = 1;
                    } else {
                        if (d->bf_mvalid[c] && start > d->bf_mstart[c] && l_len > 0) {
                            k = (int)((start - d->bf_mstart[c] + (uint64_t)l_len / 2u) / (uint64_t)l_len);
                            if (k >= 1 && k <= 64) {
                                float t = d->bf_turn * (float)k;
                                float tc = fast_cosf(t), ts = fast_sinf(t);
                                pr = d->bf_mc[c] * tc - d->bf_ms[c] * ts;
                                pi = d->bf_mc[c] * ts + d->bf_ms[c] * tc;
                            } else {
                                k = 0;
                            }
                        }
                        if (plausible && k) {
                            float sr2 = ar + pr, si2 = ai + pi;
                            float coh = (sr2 * sr2 + si2 * si2) /
                                        (2.0f * (amp2 + pr * pr + pi * pi) + 1e-20f);
                            usable = (coh >= 0.72f);
                        }
                    }
                    if (usable) {
                        if (k) {
                            float m2 = (pr * pr + pi * pi) * amp2;
                            if (m2 > 1e-24f) {
                                float nm = m2;
                                for (int it = 0; it < 5; it++) nm = 0.5f * (nm + m2 / (nm + 1e-30f));
                                float err = (ai * pr - ar * pi) / nm;
                                d->bf_turn += 0.03125f * err / (float)k;
                                if (d->bf_turn > 0.15f) d->bf_turn = 0.15f;
                                if (d->bf_turn < -0.15f) d->bf_turn = -0.15f;
                            }
                            d->bf_mc[c] = pr + 0.25f * (ar - pr);
                            d->bf_ms[c] = pi + 0.25f * (ai - pi);
                        } else {
                            d->bf_mc[c] = ar;
                            d->bf_ms[c] = ai;
                        }
                        d->bf_mstart[c] = start;
                        d->bf_mvalid[c] = 1;
                        if (d->bf_bad > 0) d->bf_bad--;
                        float amp = sig_amp2;
                        for (int it = 0; it < 5; it++) amp = 0.5f * (amp + sig_amp2 / (amp + 1e-9f));
                        d->bf_amp_ema = (d->bf_amp_ema <= 0.0f) ? amp
                                                                 : (d->bf_amp_ema + 0.125f * (amp - d->bf_amp_ema));
                    } else {
                        d->bf_bad += 2;
                        if (d->bf_bad > 6) {
                            d->bf_vote = d->bf_lvote = d->bf_bad = d->bf_locked = 0;
                            d->bf_mvalid[0] = d->bf_mvalid[1] = 0;
                            d->bf_lmvalid[0] = d->bf_lmvalid[1] = 0;
                            d->bf_turn = 0.0f;
                        }
                    }
                }

                if (d->bf_locked && d->bf_mvalid[c] && (usable || d->bf_bad <= 4)) {
                    /* Free-running subcarrier uses the smooth flywheel reference (cancels
                     * burst noise and 8.95-cycle window wobble).  Line-frame fallback uses
                     * the line's own burst when clean (zero fractional-sample rounding smear)
                     * and holds the flywheel prediction on corrupted bursts. */
                    float fc, fs_;
                    if (d->bf_line_frame && usable) {
                        fc = acc_c;
                        fs_ = acc_s;
                    } else {
                        float fr = usable ? d->bf_mc[c] : (k ? pr : d->bf_mc[c]);
                        float fi = usable ? d->bf_ms[c] : (k ? pi : d->bf_ms[c]);
                        fc = d->bf_line_frame ? fr : (fr * cr - fi * sr);
                        fs_ = d->bf_line_frame ? -fi : -(fr * sr + fi * cr);
                    }
                    float mag2 = fc * fc + fs_ * fs_;
                    if (mag2 > 1e-12f) {
                        float rr = mag2;
                        for (int it = 0; it < 5; it++) rr = 0.5f * (rr + mag2 / (rr + 1e-9f));
                        float inv_amp = 1.0f / (rr + 1e-6f);
                        float bc = -fc * inv_amp;
                        float bs = -fs_ * inv_amp;
                        if (is_pal) {
                            int sw = 0;
                            if (d->bf_line_frame) {
                                sw = (bs < 0.0f) ? 1 : 0;
                            } else if (d->pal_prev_valid && start > d->pal_prev_start && l_len > 0) {
                                uint64_t pd = start - d->pal_prev_start;
                                uint64_t pl = (pd + (uint64_t)l_len / 2u) / (uint64_t)l_len;
                                sw = d->pal_sw ^ (int)(pl & 1u);
                                if (pl == 1u) {
                                    float cross = ai_f * d->pal_prev_c - ar_f * d->pal_prev_s;
                                    float pm2 = (ar_f * ar_f + ai_f * ai_f) *
                                                (d->pal_prev_c * d->pal_prev_c + d->pal_prev_s * d->pal_prev_s);
                                    if (cross * cross > 0.25f * pm2) sw = (cross > 0.0f);
                                }
                            } else {
                                sw = (bs < 0.0f) ? 1 : 0;
                            }
                            d->pal_prev_c = ar_f; d->pal_prev_s = ai_f;
                            d->pal_prev_start = start; d->pal_prev_valid = 1; d->pal_sw = sw;
                            const float c45 = 0.70710678f;
                            float rs = sw ? -c45 : c45;
                            float nb = bc * c45 - bs * rs;
                            float ns = bc * rs + bs * c45;
                            bc = nb; bs = ns;
                            d->pal_odd = sw ? 0 : 1;
                        }
                        d->burst_cos = bc;
                        d->burst_sin = bs;
                        chroma_gain = 2.33f * BURST_NOM_AMP / (d->bf_amp_ema + 1e-6f);
                        if (chroma_gain < CK_GAIN_MIN) chroma_gain = CK_GAIN_MIN;
                        if (chroma_gain > CK_GAIN_MAX) chroma_gain = CK_GAIN_MAX;
                        d->chroma_gain = chroma_gain;
                        d->colour_hold = CK_HOLD;
                        use_chroma = 1;
                        d->color_locked = 1;
                    }
                } else if (direct_ok) {
                    /* Fast initial acquisition on clean signals (also covers line-reset fixtures). */
                    float r = amp2;
                    for (int it = 0; it < 5; it++) r = 0.5f * (r + amp2 / (r + 1e-9f));
                    float inv_amp = 1.0f / (r + 1e-6f);
                    float bc = -acc_c * inv_amp;
                    float bs = -acc_s * inv_amp;
                    if (is_pal) {
                        int odd = (bs < 0.0f) ? 1 : 0;
                        const float c45 = 0.70710678f;
                        float rs = odd ? -c45 : c45;
                        float nb = bc * c45 - bs * rs;
                        float ns = bc * rs + bs * c45;
                        bc = nb; bs = ns;
                        d->pal_odd = odd ? 0 : 1;
                    }
                    d->burst_cos = bc;
                    d->burst_sin = bs;
                    chroma_gain = 2.33f * BURST_NOM_AMP * inv_amp;
                    if (chroma_gain < CK_GAIN_MIN) chroma_gain = CK_GAIN_MIN;
                    if (chroma_gain > CK_GAIN_MAX) chroma_gain = CK_GAIN_MAX;
                    d->chroma_gain = chroma_gain;
                    if (d->colour_hold < CK_HOLD) d->colour_hold++;
                    use_chroma = 1;
                    d->color_locked = 1;
                } else if (d->colour_hold > 0) {
                    d->colour_hold--;
                    use_chroma = 1;
                    d->color_locked = 1;
                } else {
                    d->color_locked = 0;
                }

                if (use_chroma) {
                    burst_cos = d->burst_cos;
                    burst_sin = d->burst_sin;
                }
            } else {
                /* Legacy CVBS_PQ_SHARP colour killer (baseline). */
                float gate = CK_MIN_AMP2;
                float snr_gate = CK_SNR_K * 4.0f * n2 / (float)cn;
                if (snr_gate > gate) gate = snr_gate;
                if (d->colour_hold > 0) gate *= CK_HYST;

                int ok = (amp2 > gate && amp2 < CK_MAX_AMP2);
                if (ok) {
                    float r = amp2;
                    for (int k = 0; k < 5; k++) r = 0.5f * (r + amp2 / (r + 1e-9f));
                    float inv_amp = 1.0f / (r + 1e-6f);
                    float bc = -acc_c * inv_amp;
                    float bs = -acc_s * inv_amp;
                    if (is_pal) {
                        int odd = (bs < 0.0f) ? 1 : 0;
                        const float c45 = 0.70710678f;
                        float rs = odd ? -c45 : c45;
                        float nb = bc * c45 - bs * rs;
                        float ns = bc * rs + bs * c45;
                        bc = nb;
                        bs = ns;
                        d->pal_odd = odd ? 0 : 1;
                    }
                    d->burst_cos = bc;
                    d->burst_sin = bs;
                    chroma_gain = 2.33f * BURST_NOM_AMP * inv_amp;
                    if (chroma_gain < CK_GAIN_MIN) chroma_gain = CK_GAIN_MIN;
                    if (chroma_gain > CK_GAIN_MAX) chroma_gain = CK_GAIN_MAX;
                    d->chroma_gain = chroma_gain;
                    if (d->colour_hold < CK_HOLD) d->colour_hold++;
                } else if (d->colour_hold > 0) {
                    d->colour_hold--;
                }

                if (ok || d->colour_hold > 0) {
                    burst_cos = d->burst_cos;
                    burst_sin = d->burst_sin;
                    chroma_gain = d->chroma_gain;
                    use_chroma = 1;
                    d->color_locked = 1;
                } else {
                    d->color_locked = 0;
                }
            }
        }
    }

    float eff_chroma_gain = chroma_gain * d->chroma_scale;
    if (pq_on) {
        if (pq_rescue || d->pq_col_fade >= 256) {
            use_chroma = 0;
            eff_chroma_gain = 0.0f;
            d->color_locked = 0;
        } else {
            eff_chroma_gain *= (1.0f - (float)d->pq_col_fade * (1.0f / 256.0f));
        }
    }

    const float act_start = d->act_start;
    const float step      = d->step;

    /* Exact fractional half-subcarrier-cycle offset for clean zero-dot-crawl comb notch */
    const float sc_half_f = d->sc_half_f;
    const int   sc_margin = d->sc_margin;

    uint32_t *row = dst;

    /* Simple boxcar chroma LPF over 1 subcarrier cycle + LPF rolloff gain comp (1.22x) */
    float u_filt = 0.0f, v_filt = 0.0f;

    /* A full-length line uses the precomputed pixel grid; a short one falls back
     * to the clamped scalar path (rare, already-degraded lines only). */
    const int fast = d->px_lo_ok && (d->line_len >= d->px_min_len);
    const float *lb = d->line_buf;
    /* First colour line after a mono stretch has no history: use full chroma. */
    const int stage = (use_chroma && d->chroma_hist) ? d->chroma_stage : 0;
    const int slot  = d->chroma_hist_idx;
    /* Keep the high-SNR path free: only maintain the vertical history when a
     * reduced-bandwidth stage is active (or about to become active). */
    const int store_hist = (stage > 0 || d->chroma_stage > 0);

#ifdef ODJI_CVBS_PROFILE
    uint64_t pixels_start = cvbs_ticks();
    cvbs_lines++;
    cvbs_fast += fast;
    cvbs_full_color += fast && use_chroma && !store_hist;
#endif
#ifdef ODJI_CVBS_NEON
    /* SHARP has no vertical chroma history dependency and the worker supports
     * it directly; always batch it instead of falling back to the scalar row
     * path whenever chroma_stage > 0. */
    if (batching && fast && (pq_on || !store_hist ||
                             d->pq_mode == CVBS_PQ_SHARP) && !d->line_unplaced &&
        d->px_min_len <= CVBS_BATCH_MAX) {
        queue_row(d, dst, use_blank, use_inv_span, burst_cos, burst_sin,
                  eff_chroma_gain, is_pal && d->pal_odd, use_chroma && !pq_rescue,
                  y, d->frames_completed);
        d->chroma_hist = 0;
        d->chroma_stage = chroma_stage_for(d->est_snr_db, d->chroma_stage);
        d->row_written[y] = 1;
        d->row_queued[y] = 1;
        return;
    }
#endif
    if (pq_on) {
        float y_arr[CVBS_OUT_W], c_arr[CVBS_OUT_W];
        float ru_arr[CVBS_OUT_W], rv_arr[CVBS_OUT_W];
        float u_arr[CVBS_OUT_W], v_arr[CVBS_OUT_W];
        const float detail_keep = (d->pq_level < 128)
                                      ? (1.0f - (float)d->pq_level * (1.0f / 128.0f)) : 0.0f;

        for (int x = 0; x < CVBS_OUT_W; x++) {
            int idx, ip, in_;
            float frac, fpf, fnf, fpos = 0.0f;
            if (fast) {
                idx = d->px_idx[x]; frac = d->px_frac[x];
                ip  = d->px_ip[x];  fpf  = d->px_fpf[x];
                in_ = d->px_in[x];  fnf  = d->px_fnf[x];
            } else {
                fpos = act_start + (float)x * step;
                if (fpos < (float)sc_margin) fpos = (float)sc_margin;
                if (fpos > (float)(d->line_len - sc_margin - 2))
                    fpos = (float)(d->line_len - sc_margin - 2);
                idx = (int)fpos; frac = fpos - (float)idx;
                float fp = fpos - sc_half_f; ip = (int)fp; fpf = fp - (float)ip;
                float fn = fpos + sc_half_f; in_ = (int)fn; fnf = fn - (float)in_;
            }
            float raw = lb[idx] + frac * (lb[idx + 1] - lb[idx]);
            float comp = (raw - use_blank) * use_inv_span;
            float rp = lb[ip] + fpf * (lb[ip + 1] - lb[ip]);
            float rn = lb[in_] + fnf * (lb[in_ + 1] - lb[in_]);
            float s_prev = (rp - use_blank) * use_inv_span;
            float s_next = (rn - use_blank) * use_inv_span;
            float y_val = 0.5f * comp + 0.25f * (s_prev + s_next);
            float c_sig = comp - y_val;
            y_arr[x] = y_val;
            c_arr[x] = c_sig;
            if (use_chroma) {
                float c_lo, s_lo;
                if (fast) {
                    c_lo = d->lo_cos[x];
                    s_lo = d->lo_sin[x];
                } else {
                    float ph = w_sc * fpos;
                    c_lo = fast_cosf(ph);
                    s_lo = fast_sinf(ph);
                }
                float ru = c_lo * burst_cos + s_lo * burst_sin;
                float rv = s_lo * burst_cos - c_lo * burst_sin;
                if (is_pal && d->pal_odd) rv = -rv;
                ru_arr[x] = ru;
                rv_arr[x] = rv;
                u_arr[x] = eff_chroma_gain * c_sig * ru;
                v_arr[x] = -eff_chroma_gain * c_sig * rv;
            }
        }

        if (use_chroma) {
            /* Zero-phase forward + backward chroma LPF (eliminates rightward lag).
             * Alpha 0.32 at clean SNR preserves crisp bar edges while staying zero-phase;
             * 0.38 at noisy SNR keeps bar edges tight while the 4-line-equivalent
             * edge-aware vertical chroma blend removes chroma snow. */
            const float alpha = (d->pq_level >= 128) ? 0.38f : 0.32f;
            float uf = u_arr[0], vf = v_arr[0];
            for (int x = 0; x < CVBS_OUT_W; x++) {
                uf += alpha * (u_arr[x] - uf);
                vf += alpha * (v_arr[x] - vf);
                u_arr[x] = uf;
                v_arr[x] = vf;
            }
            uf = u_arr[CVBS_OUT_W - 1];
            vf = v_arr[CVBS_OUT_W - 1];
            for (int x = CVBS_OUT_W - 1; x >= 0; x--) {
                uf += alpha * (u_arr[x] - uf);
                vf += alpha * (v_arr[x] - vf);
                u_arr[x] = uf;
                v_arr[x] = vf;
            }

            /* Edge-aware vertical chroma blend. */
            if (!d->line_unplaced && y == d->pq_prev_c_row + 1 &&
                d->frames_completed == d->pq_prev_c_field) {
                if (d->pq_level < 128) {
                    float lim = 0.12f * eff_chroma_gain;
                    for (int x = 0; x < CVBS_OUT_W; x++) {
                        float du = d->pq_prev_u[x] - u_arr[x];
                        float dv = d->pq_prev_v[x] - v_arr[x];
                        float ad = (du < 0.0f ? -du : du) + (dv < 0.0f ? -dv : dv);
                        if (ad < lim) {
                            u_arr[x] += 0.25f * du;
                            v_arr[x] += 0.25f * dv;
                        }
                    }
                } else {
                    float keep = 0.78f * ((float)d->pq_level * (1.0f / 256.0f));
                    float lim = 0.60f * eff_chroma_gain;
                    for (int x = 0; x < CVBS_OUT_W; x++) {
                        float du = d->pq_prev_u[x] - u_arr[x];
                        float dv = d->pq_prev_v[x] - v_arr[x];
                        float ad = (du < 0.0f ? -du : du) + (dv < 0.0f ? -dv : dv);
                        if (ad < lim) {
                            u_arr[x] += keep * du;
                            v_arr[x] += keep * dv;
                        }
                    }
                }
            }
            if (!d->line_unplaced) {
                for (int x = 0; x < CVBS_OUT_W; x++) {
                    d->pq_prev_u[x] = u_arr[x];
                    d->pq_prev_v[x] = v_arr[x];
                }
                d->pq_prev_c_row = y;
                d->pq_prev_c_field = d->frames_completed;
            }

            /* Ring-free clamped luma detail recovery: subtract remodulated filtered
             * chroma from c_sig, clamped between 0 and c_sig so edges never ring. */
            if (detail_keep > 0.0f && eff_chroma_gain > 0.25f) {
                float inv_cg2 = 2.0f / eff_chroma_gain;
                for (int x = 0; x < CVBS_OUT_W; x++) {
                    float c = c_arr[x];
                    float c_remod = inv_cg2 * (u_arr[x] * ru_arr[x] - v_arr[x] * rv_arr[x]);
                    float lo = (c < 0.0f) ? c : 0.0f;
                    float hi = (c > 0.0f) ? c : 0.0f;
                    float delta = c - c_remod;
                    if (delta < lo) delta = lo;
                    if (delta > hi) delta = hi;
                    y_arr[x] += detail_keep * delta;
                }
            }
        }

        /* Adaptive 7-tap Gaussian horizontal luma LPF (skipped at level 0). */
        int k_lpf = (d->pq_level * 8 + 128) / 256;
        if (k_lpf > 0) {
            float tmp[CVBS_OUT_W];
            float t0 = d->pq_lpf_taps[k_lpf][0];
            float t1 = d->pq_lpf_taps[k_lpf][1];
            float t2 = d->pq_lpf_taps[k_lpf][2];
            float t3 = d->pq_lpf_taps[k_lpf][3];
            for (int x = 0; x < CVBS_OUT_W; x++) {
                int xm1 = x > 0 ? x - 1 : 0;
                int xm2 = x > 1 ? x - 2 : 0;
                int xm3 = x > 2 ? x - 3 : 0;
                int xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
                int xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
                int xp3 = x < CVBS_OUT_W - 3 ? x + 3 : CVBS_OUT_W - 1;
                tmp[x] = t0 * y_arr[x] + t1 * (y_arr[xm1] + y_arr[xp1]) +
                         t2 * (y_arr[xm2] + y_arr[xp2]) + t3 * (y_arr[xm3] + y_arr[xp3]);
            }
            for (int x = 0; x < CVBS_OUT_W; x++) y_arr[x] = tmp[x];
        }

        /* Edge-preserving vertical luma denoise when noisy. */
        if ((pq_rescue || d->pq_level >= 128) && !d->line_unplaced) {
            if (y == d->pq_prev_y_row + 1 && d->frames_completed == d->pq_prev_y_field) {
                float t_codes = 4.0f + (26.0f - d->pq_snr_db) * 1.2f;
                if (t_codes < 4.0f) t_codes = 4.0f;
                if (t_codes > 24.0f) t_codes = 24.0f;
                float T = t_codes * (1.0f / 255.0f);
                float twoT = 2.0f * T;
                for (int x = 0; x < CVBS_OUT_W; x++) {
                    float diff = d->pq_prev_y[x] - y_arr[x];
                    float ad = diff < 0.0f ? -diff : diff;
                    float w = (ad < T) ? ad : (twoT - ad);
                    if (w > 0.0f) y_arr[x] += (diff < 0.0f ? -0.5f * w : 0.5f * w);
                }
            }
            for (int x = 0; x < CVBS_OUT_W; x++) d->pq_prev_y[x] = y_arr[x];
            d->pq_prev_y_row = y;
            d->pq_prev_y_field = d->frames_completed;
        } else if (!d->line_unplaced) {
            d->pq_prev_y_row = -9;
        }

        for (int x = 0; x < CVBS_OUT_W; x++) {
            float yv = y_arr[x];
            if (use_chroma) {
                float u = u_arr[x], v = v_arr[x];
                float r = (yv + 1.140f * v) * 255.0f;
                float g = (yv - 0.395f * u - 0.581f * v) * 255.0f;
                float b = (yv + 2.032f * u) * 255.0f;
                row[x] = 0xff000000u |
                         ((uint32_t)clamp_u8(r) << 16) |
                         ((uint32_t)clamp_u8(g) << 8)  |
                         (uint32_t)clamp_u8(b);
            } else {
                uint32_t g8 = (uint32_t)clamp_u8(yv * 255.0f);
                row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
            }
        }
#ifdef ODJI_CVBS_PROFILE
        cvbs_pixel_ticks += cvbs_ticks() - pixels_start;
#endif
        d->chroma_hist = 0;
        d->chroma_stage = chroma_stage_for(d->est_snr_db, d->chroma_stage);
        if (!d->line_unplaced) {
            d->row_written[y] = 1;
            temporal_row_apply(d, row, y, d->field_parity);
        }
        return;
    }
    /* Luma-only path: no chroma IIR and no vertical history, so the per-pixel
     * work is independent and the compiler can vectorise it.  Used whenever
     * colour is off or the progressive stage has reached mono. */
    if (!(use_chroma && stage < 3)) {
        if (fast) {
            for (int x = 0; x < CVBS_OUT_W; x++) {
                int idx = d->px_idx[x];  float frac = d->px_frac[x];
                int ip  = d->px_ip[x];   float fpf  = d->px_fpf[x];
                int in_ = d->px_in[x];   float fnf  = d->px_fnf[x];
                float raw = lb[idx] + frac * (lb[idx + 1] - lb[idx]);
                float comp = (raw - blank_avg) * inv_video_span;
                float rp = lb[ip] + fpf * (lb[ip + 1] - lb[ip]);
                float rn = lb[in_] + fnf * (lb[in_ + 1] - lb[in_]);
                float s_prev = (rp - blank_avg) * inv_video_span;
                float s_next = (rn - blank_avg) * inv_video_span;
                float y_val  = 0.5f * comp + 0.25f * (s_prev + s_next);
                uint32_t g8 = (uint32_t)clamp_u8(y_val * 255.0f);
                row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
            }
        } else {
            for (int x = 0; x < CVBS_OUT_W; x++) {
                float fpos = act_start + (float)x * step;
                if (fpos < (float)sc_margin) fpos = (float)sc_margin;
                if (fpos > (float)(d->line_len - sc_margin - 2))
                    fpos = (float)(d->line_len - sc_margin - 2);
                int idx = (int)fpos; float frac = fpos - (float)idx;
                float fp = fpos - sc_half_f; int ip = (int)fp; float fpf = fp - (float)ip;
                float fn = fpos + sc_half_f; int in_ = (int)fn; float fnf = fn - (float)in_;
                float raw = lb[idx] + frac * (lb[idx + 1] - lb[idx]);
                float comp = (raw - blank_avg) * inv_video_span;
                float rp = lb[ip] + fpf * (lb[ip + 1] - lb[ip]);
                float rn = lb[in_] + fnf * (lb[in_ + 1] - lb[in_]);
                float s_prev = (rp - blank_avg) * inv_video_span;
                float s_next = (rn - blank_avg) * inv_video_span;
                float y_val  = 0.5f * comp + 0.25f * (s_prev + s_next);
                uint32_t g8 = (uint32_t)clamp_u8(y_val * 255.0f);
                row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
            }
        }
#ifdef ODJI_CVBS_PROFILE
        cvbs_pixel_ticks += cvbs_ticks() - pixels_start;
#endif
        d->chroma_hist = 0;
        d->chroma_stage = chroma_stage_for(d->est_snr_db, d->chroma_stage);
        if (!d->line_unplaced) {
            d->row_written[y] = 1;
            temporal_row_apply(d, row, y, d->field_parity);
        }
        return;
    }

    for (int x = 0; x < CVBS_OUT_W; x++) {
        int idx, ip, in_;
        float frac, fpf, fnf;
        float fpos = 0.0f;

        if (fast) {
            idx  = d->px_idx[x];  frac = d->px_frac[x];
            ip   = d->px_ip[x];   fpf  = d->px_fpf[x];
            in_  = d->px_in[x];   fnf  = d->px_fnf[x];
        } else {
            fpos = act_start + (float)x * step;
            if (fpos < (float)sc_margin) fpos = (float)sc_margin;
            if (fpos > (float)(d->line_len - sc_margin - 2))
                fpos = (float)(d->line_len - sc_margin - 2);
            idx = (int)fpos; frac = fpos - (float)idx;
            float fp = fpos - sc_half_f; ip = (int)fp; fpf = fp - (float)ip;
            float fn = fpos + sc_half_f; in_ = (int)fn; fnf = fn - (float)in_;
        }

        float raw = lb[idx] + frac * (lb[idx + 1] - lb[idx]);
        float comp = (raw - blank_avg) * inv_video_span;

        /* Fractional +/- half-cycle interpolation completely cancels subcarrier dot-crawl */
        float rp = lb[ip] + fpf * (lb[ip + 1] - lb[ip]);
        float rn = lb[in_] + fnf * (lb[in_ + 1] - lb[in_]);

        float s_prev = (rp - blank_avg) * inv_video_span;
        float s_next = (rn - blank_avg) * inv_video_span;
        float y_val  = 0.5f * comp + 0.25f * (s_prev + s_next);

        if (use_chroma && stage < 3) {
            float c_sig  = comp - y_val;

            /* Precomputed LO on a full line; a clamped line recomputes it. */
            float c_lo, s_lo;
            if (fast) {
                c_lo = d->lo_cos[x];
                s_lo = d->lo_sin[x];
            } else {
                float ph = w_sc * fpos;
                c_lo = fast_cosf(ph);
                s_lo = fast_sinf(ph);
            }
            /* Rotate by burst phase: cos(ph - phi_b) = c_lo*bc + s_lo*bs */
            float ref_u = c_lo * burst_cos + s_lo * burst_sin;
            float ref_v = s_lo * burst_cos - c_lo * burst_sin;
            if (is_pal && d->pal_odd) ref_v = -ref_v;   /* PAL: V inverted on these lines */

            float u_inst = chroma_gain * c_sig * ref_u;
            float v_inst = -chroma_gain * c_sig * ref_v;
            /* Low-pass chroma (~1.2 MHz) */
            u_filt = 0.70f * u_filt + 0.30f * u_inst;
            v_filt = 0.70f * v_filt + 0.30f * v_inst;

            /* Progressive chroma: average U/V over 2 or 4 lines as the SNR
             * drops.  Keeps colour longer and removes chroma noise smoothly. */
            float u_out = u_filt, v_out = v_filt;
            if (stage == 1) {
                u_out = 0.5f * (u_filt + d->u_hist[(slot + 3) & 3][x]);
                v_out = 0.5f * (v_filt + d->v_hist[(slot + 3) & 3][x]);
            } else if (stage == 2) {
                u_out = 0.25f * (u_filt + d->u_hist[(slot + 3) & 3][x] +
                                 d->u_hist[(slot + 2) & 3][x] + d->u_hist[(slot + 1) & 3][x]);
                v_out = 0.25f * (v_filt + d->v_hist[(slot + 3) & 3][x] +
                                 d->v_hist[(slot + 2) & 3][x] + d->v_hist[(slot + 1) & 3][x]);
            }
            if (store_hist) {
                d->u_hist[slot][x] = u_filt;
                d->v_hist[slot][x] = v_filt;
            }

            /* YUV -> RGB (Rec.601) */
            float r = (y_val + 1.140f * v_out) * 255.0f;
            float g = (y_val - 0.395f * u_out - 0.581f * v_out) * 255.0f;
            float b = (y_val + 2.032f * u_out) * 255.0f;
            row[x] = 0xff000000u |
                     ((uint32_t)clamp_u8(r) << 16) |
                     ((uint32_t)clamp_u8(g) << 8)  |
                     (uint32_t)clamp_u8(b);
        } else {
            uint32_t g8 = (uint32_t)clamp_u8(y_val * 255.0f);
            row[x] = 0xff000000u | (g8 << 16) | (g8 << 8) | g8;
        }
    }
#ifdef ODJI_CVBS_PROFILE
    cvbs_pixel_ticks += cvbs_ticks() - pixels_start;
#endif
    if (use_chroma && stage < 3 && store_hist) {
        d->chroma_hist_idx = (slot + 1) & 3;
        d->chroma_hist = 1;
    } else {
        d->chroma_hist = 0;
    }
    d->chroma_stage = chroma_stage_for(d->est_snr_db, d->chroma_stage);
    if (!d->line_unplaced) {
        d->row_written[y] = 1;
        temporal_row_apply(d, row, y, d->field_parity);
    }
}

static void decode_scanline_pub(fm_cvbs_demod_t *d)
{
    decode_scanline(d);
    if (d->pub_hook) d->pub_hook(d->pub_ctx, d, FM_CVBS_PUB_ROW_DONE);
}

/* ---- Short sample-deletion repair (see fm_cvbs_demod.h) ----------------- */

#define FM_GAP_2MS  1   /* 2.0 ms: 30,720 samples at 15.36 MSPS (RXDFE pause) */
#define FM_GAP_1P5  2   /* 1.5 ms: 23,040 samples (one dropped capture half)  */

/* The phase windows below are the NTSC residuals; see the header. */
static inline int gap_std_ok(const fm_cvbs_demod_t *d)
{
    return d->detected_std != CVBS_STD_PAL;
}

static inline int gap_live(const fm_cvbs_demod_t *d)
{
    return d->gap_repair_on && !d->gap_suspend && !d->gap_noroom && d->hsync_locked &&
           d->vsync_count > 0 && !d->line_unplaced && !d->skip_line && gap_std_ok(d);
}

/* Where an H edge lands on the pre-deletion flywheel grid, as a fraction of a
 * line (an on-grid edge is at ~1.037):
 *   2.000 ms = 31.468 lines -> 1.037 - 0.468 = 0.569, window 0.55..0.63;
 *   1.500 ms = 23.602 lines -> 1.037 - 0.602 = 0.435, window 0.38..0.47.
 * Equalising and broad pulses sit at 0.537, just below the first window. */
static inline int gap_class_rel(float rel)
{
    if (rel >= 0.55f && rel <= 0.63f) return FM_GAP_2MS;
    if (rel >= 0.38f && rel <= 0.47f) return FM_GAP_1P5;
    return 0;
}

static inline uint32_t gap_class_samples(const fm_cvbs_demod_t *d, int cls)
{
    return (cls == FM_GAP_2MS) ? (d->sample_rate_hz / 500U)
                               : ((d->sample_rate_hz * 3U) / 2000U);
}

/* Telemetry: size class of a short field interval. */
static void gap_deficit_note(fm_cvbs_demod_t *d, int deficit)
{
    const float nls = fm_eff_line_samples(d);
    const int slack = (int)(3.0f * nls);
    const int half = (int)((d->sample_rate_hz * 3U) / 2000U);
    const int g2 = (int)(d->sample_rate_hz / 500U);
    if (deficit < (int)(0.5f * nls) && deficit > -(int)(0.5f * nls)) return;
    d->gap_deficit_last = deficit;
    for (int c = 0; c < 2; c++) {
        const int dev = deficit - (c ? g2 : half);
        if (dev < -100 || dev > 100) continue;
        if (!d->gap_dev_n[c] || dev < d->gap_dev_min[c]) d->gap_dev_min[c] = (int16_t)dev;
        if (!d->gap_dev_n[c] || dev > d->gap_dev_max[c]) d->gap_dev_max[c] = (int16_t)dev;
        d->gap_dev_n[c]++;
        d->gap_dev_sum[c] += dev;
    }
    if (deficit >= half - slack && deficit <= half + slack) d->gap_deficit_hist[0]++;
    else if (deficit >= g2 - slack && deficit <= g2 + slack) d->gap_deficit_hist[1]++;
    else if (deficit >= 2 * half - slack && deficit <= 2 * half + slack) d->gap_deficit_hist[2]++;
    else d->gap_deficit_hist[3]++;
}

/* Largest deletion of a class whose first H edge still lands inside the
 * window of gap_class_rel() (rel_lo is its lower end), plus three samples of
 * V-sync timing jitter.  The V-sync deficit must not accept a size the H
 * edges would have refused: just above the 2.0 ms window the deletion is
 * n + 1/2 lines, the half-line pulses of the vertical interval then sit on
 * the old grid, and the rows before them are committed as picture rows. */
static inline int gap_class_max(float nls, int g, float rel_lo)
{
    const float whole = (float)(int)((float)g / nls);
    return (int)((whole + 1.037f - rel_lo) * nls) + 3;
}

/* Mean line length for the residue of a deletion: the last clean field
 * interval over its line count (the H-interval mean only picks the count).
 * The H-interval mean itself reads about 0.05 samples short on a synthetic
 * source, which is 1.6 samples of 2.0 ms room; the field interval does not
 * depend on how the edge detector treats the lines next to the vertical
 * interval. */
float fm_cvbs_field_line_samples(const fm_cvbs_demod_t *d)
{
    const float nls = fm_eff_line_samples(d);
    if (d->vsync_gap_clean > 100000u) {
        const float two = 2.0f * (float)d->vsync_gap_clean;
        const int half_lines = (int)(two / nls + 0.5f);
        if (half_lines > 400) return two / (float)half_lines;
    }
    return nls;
}

/* Samples of room on the tighter side of a class's phase window for a
 * nominal deletion at the measured line length.  The deletion is a fixed
 * count of samples and the line length is the camera's, so where the H edges
 * land after a deletion is a property of the source.  2.0 ms: 976.10 samples
 * per line leaves 14 samples above 30,720, 975.63 (+600 ppm) leaves none,
 * and at 975.24 (a 60.00 Hz camera) the residue is exactly half a line,
 * which the equalising pulses occupy.  1.5 ms: 36 samples at 976.10, none
 * from 977.64 (-1460 ppm). */
int fm_cvbs_gap_room(const fm_cvbs_demod_t *d, int two_ms)
{
    const float nls = fm_cvbs_field_line_samples(d);
    const float g = (float)gap_class_samples(d, two_ms ? FM_GAP_2MS : FM_GAP_1P5);
    const float lo = two_ms ? 0.55f : 0.38f;
    const float hi = two_ms ? 0.63f : 0.47f;
    const float whole = (float)(int)(g / nls);
    const float up = (whole + 1.037f - lo) * nls - g;
    const float dn = g - (whole + 1.037f - hi) * nls;
    const float r = up < dn ? up : dn;
    return (int)(r < 0.0f ? r - 1.0f : r);
}

/* A field interval that is short by one deletion.  A deletion that ends
 * inside the broad-pulse train delays the V-sync detection by up to the three
 * lines the train lasts; *late is that delay in samples. */
static int gap_class_deficit(const fm_cvbs_demod_t *d, int deficit, uint32_t *late)
{
    const float nls = fm_eff_line_samples(d);
    const int slack = (int)(3.0f * nls);
    const int g2 = (int)(d->sample_rate_hz / 500U);
    const int g15 = (int)((d->sample_rate_hz * 3U) / 2000U);
    const int g = (deficit >= g2 - slack && deficit <= gap_class_max(nls, g2, 0.55f)) ? g2
                : (deficit >= g15 - slack && deficit <= gap_class_max(nls, g15, 0.38f)) ? g15
                : 0;
    if (!g) return 0;
    *late = (deficit < g) ? (uint32_t)(g - deficit) : 0u;
    return 1;
}

/* Line count at which the V-sync of the current field is detected.  An
 * interlaced source alternates (262/263 NTSC), so it is learned per parity. */
static int gap_field_lines_now(const fm_cvbs_demod_t *d)
{
    const int p = d->field_parity & 1;
    int n = d->field_lines_par[p];
    if (!n) n = d->field_lines_par[p ^ 1];
    if (!n) n = (d->detected_std == CVBS_STD_PAL) ? 312 : 262;
    return n;
}

/* Is this the flywheel phase at which the V-sync that starts a field of the
 * given parity was last seen clean?  The parity matters: the two fields of an
 * interlaced source are half a line apart, and a 2.0 ms deletion (31.47
 * lines) moves the grid by almost exactly that much, so "either field" would
 * accept a flywheel that is off by the whole deletion. */
static int gap_vph_legal(const fm_cvbs_demod_t *d, float vph, int parity)
{
    const float ref = d->vph_clean[parity & 1];
    if (ref <= 0.0f) return 0;
    const float e = vph - ref;
    return e > -0.015f && e < 0.015f;
}

/* One more deletion the model could not account for: an H-edge reading the
 * field interval disowned, or a deletion-sized deficit that could not be
 * placed.  Each costs a field or two.  Three within 50 fields (the count
 * leaks one per field) mean this source or this signal defeats the model
 * (a camera whose line rate puts the 2.0 ms residue outside its window does
 * it at every deletion): run the legacy path for 600 fields, where a
 * deletion costs one field. */
static void gap_fuse_hit(fm_cvbs_demod_t *d)
{
    d->gap_fuse = (uint16_t)(d->gap_fuse + 100u);
    if (d->gap_fuse > 250u) {
        d->gap_fuse = 0u;
        d->gap_suspend = 600u;
        d->gap_stat_fuse++;
        gap_pending_clear(d);
    }
}

/* Telemetry: where inside a 1.5 ms capture half the first off-grid edge fell.
 * If deletions always start on a half boundary the transport can flag them
 * explicitly; a flat histogram says they do not. */
static void gap_pos_note(fm_cvbs_demod_t *d)
{
    const uint32_t half = (d->sample_rate_hz * 3U) / 2000U;
    if (!half) return;
    const uint32_t off = (uint32_t)(d->gap_cand_pos % half);
    d->gap_pos_hist[(off * CVBS_GAP_POS_BINS) / half]++;
}

/* The missed edges were ordinary: the provisional rows are picture rows.
 * Returns how many rows that made visible. */
static int gap_commit_suspects(fm_cvbs_demod_t *d)
{
    int n = 0;
    for (unsigned i = 0; i < d->gap_sus_n; i++) {
        if (d->gap_sus_written[i]) {
            d->row_written[d->gap_sus_y[i]] = 1;
            n++;
        }
    }
    d->gap_sus_n = 0;
    return n;
}

/* The missed edges were a deletion: the provisional rows mix pre- and
 * post-gap samples.  Put back the history rows they overwrote and leave the
 * rows unwritten so the hole fill covers them. */
static void gap_restore_suspects(fm_cvbs_demod_t *d)
{
    if (!d->gap_sus_n) return;
    drain_batches();   /* the pixel worker must have finished those rows */
    /* Newest first, so that the oldest copy of a row wins if one was saved
     * twice. */
    for (unsigned i = d->gap_sus_n; i-- > 0u;) {
        const int y = d->gap_sus_y[i];
        const int p = d->gap_sus_par[i] & 1;
        if (d->tf_prev && d->gap_sus_hist_ok[i]) {
            uint32_t *prev = d->tf_prev + (p * CVBS_OUT_H_MAX + y) * CVBS_OUT_W;
            const uint32_t *save = d->gap_sus_hist[i];
            for (int x = 0; x < CVBS_OUT_W; x++) prev[x] = save[x];
            d->tf_valid[p][y] = d->gap_sus_valid[i];
            d->tf_held[p][y] = d->gap_sus_held[i];
        }
        {
            /* The picture row as it was: the hole fill may fall back to it. */
            uint32_t *row = &d->fb[y * CVBS_OUT_W];
            const uint32_t *save = d->gap_sus_fb[i];
            for (int x = 0; x < CVBS_OUT_W; x++) row[x] = save[x];
        }
        d->row_written[y] = d->row_blank[y] = d->row_interp[y] = 0;
    }
    d->gap_sus_n = 0;
}

/* Decode a line that ended on a missed H-sync.  Its row stays provisional
 * (not counted as written, so rolling publication skips it) until the next
 * accepted edge shows whether the edge was merely missed or samples were
 * deleted.  The history row is saved first: the pixel worker has no pending
 * work on it at this point. */
static void gap_suspect_decode(fm_cvbs_demod_t *d)
{
    const int h = (d->detected_std == CVBS_STD_PAL) ? 288 : 240;
    const int y = d->cur_line - d->first_active;
    int slot = -1;
    if (y >= 0 && y < h && !d->row_written[y] &&
        d->gap_sus_n < CVBS_GAP_SUSPECT_MAX) {
        const int p = d->field_parity & 1;
        slot = d->gap_sus_n;
        d->gap_sus_y[slot] = (int16_t)y;
        d->gap_sus_par[slot] = (uint8_t)p;
        d->gap_sus_valid[slot] = d->tf_valid[p][y];
        d->gap_sus_held[slot] = d->tf_held[p][y];
        d->gap_sus_hist_ok[slot] = d->tf_prev ? 1 : 0;
        if (d->tf_prev) {
            const uint32_t *prev = d->tf_prev + (p * CVBS_OUT_H_MAX + y) * CVBS_OUT_W;
            uint32_t *save = d->gap_sus_hist[slot];
            for (int x = 0; x < CVBS_OUT_W; x++) save[x] = prev[x];
        }
        {
            const uint32_t *row = &d->fb[y * CVBS_OUT_W];
            uint32_t *save = d->gap_sus_fb[slot];
            for (int x = 0; x < CVBS_OUT_W; x++) save[x] = row[x];
        }
    }
    decode_scanline(d);
    if (slot >= 0) {
        d->gap_sus_written[slot] = d->row_written[y];
        d->row_written[y] = 0;
        d->gap_sus_n++;
    }
    if (d->pub_hook) d->pub_hook(d->pub_ctx, d, FM_CVBS_PUB_ROW_DONE);
}

/* The grid a deletion is measured against, and the line in progress on it.
 * That is the flywheel, except for a few lines after an early edge: such an
 * edge re-phases the flywheel at once (a real phase step must not cost rows),
 * but it can also be the resume point of a deletion that ended inside a broad
 * pulse, and following it would lose the only grid the deletion can be read
 * on.  lag is how long after the 2.0 us run the edge is being evaluated. */
static inline float gap_ref_pos(const fm_cvbs_demod_t *d, float pos, float lag,
                                float nls, int *line)
{
    if (!d->sh_valid) {
        *line = d->cur_line;
        return pos;
    }
    float p = d->sh_pos0 + (float)(d->sample_pos - d->sh_t0);
    int l = d->sh_line;
    for (int k = 0; k < 32 && p >= d->line_limit; k++) {
        p -= nls;
        l++;
    }
    *line = l;
    return p - lag;
}

/* An edge more than ~5 % of a line early, but inside the lock window, has to
 * show the full H-sync width before it may re-phase the flywheel.  After a
 * 1.5 ms deletion the half-line equalising pulses land at 0.94 L; accepting
 * one locks the flywheel half a line off for the rest of the field. */
static inline int hsync_edge_defer(fm_cvbs_demod_t *d, int lag)
{
    if (lag != 0 || !gap_live(d)) return 0;
    int active_h = (d->detected_std == CVBS_STD_PAL) ? 288 : 240;
    int active_line = d->cur_line >= d->first_active &&
                      d->cur_line < d->first_active + active_h;
    if (d->line_pos < d->nom_line_samples * 0.95f &&
        (active_line || d->line_pos > d->nom_line_samples * 0.78f)) {
        d->edge_defer = 1;
        return 1;
    }
    return 0;
}

#ifdef ODJI_FM_CVBS_TEST
void fm_cvbs_decode_line_test(fm_cvbs_demod_t *d)
{
    decode_scanline(d);
}
void fm_cvbs_finish_test(fm_cvbs_demod_t *d) { finish_rows(d, FM_CVBS_PUB_FIELD_FINAL); }
void fm_cvbs_interp_test(fm_cvbs_demod_t *d)
{
    interpolate_missing(d);
}
void fm_cvbs_temporal_row_test(fm_cvbs_demod_t *d, uint32_t *row, int y, int parity)
{
    temporal_row_apply(d, row, y, parity);
}
float fm_cvbs_deemph_sample_test(fm_cvbs_demod_t *d, float x)
{
    return deemph_process(d, x);
}
int fm_cvbs_despike_sample_test(fm_cvbs_demod_t *d, float x, float *out)
{
    if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR)
        return despike_neighbor_step(d, x, out);
    if (out) *out = x;
    return 1;
}
int8_t fm_cvbs_phase_impulse_test(int8_t prev, int8_t cur, int8_t next)
{
    return phase_impulse_correct(prev, cur, next);
}
#endif

/* Core per-sample baseband processor shared by i16 and i8 inputs.
 * always_inline matters on the device: the freestanding AArch64 build otherwise
 * emits an out-of-line call with a 12-register prologue/epilogue on every one of
 * the 15.36 M samples per second. */
static inline __attribute__((always_inline)) int process_baseband_sample(fm_cvbs_demod_t *d, float bb_in)
{
    int field_done = 0;
    float bb;
    /* Right after the discriminator: neighbor-relative phase-impulse despiker
     * needs one sample of lookahead, so it buffers the newest sample. */
    if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR) {
        if (!despike_neighbor_step(d, bb_in, &bb)) return 0;
    } else {
        bb = bb_in;
    }
    d->sample_pos++;
    const float fs = (float)d->sample_rate_hz;   /* used only on H/V-sync edges */

    /* Legacy absolute clicker (regression path) + CCIR Rec.405-1 de-emphasis.
     * 1-pole video LPF (~5.6 MHz) + dedicated LM1881-style sync-separator LPF (~450 kHz). */
    float bb_sync = bb;
    if (d->despiker_mode == CVBS_DESPIKER_LEGACY &&
        d->pq_mode != CVBS_PQ_SHARP && d->declick_on) {
        if (bb > d->pq_click_thr || bb < -d->pq_click_thr) {
            bb_sync = d->last_good_bb;
            d->pq_line_clicks++;
        } else {
            d->last_good_bb = bb;
        }
    }
    const float bb_filt = deemph_process(d, bb_sync);
    d->lpf_y    += d->lpf_alpha      * (bb_filt - d->lpf_y);
    /* The dedicated 450 kHz sync separator stays on the raw discriminator in
     * the legacy path (holding last_good_bb erases legitimate sync-tip steps);
     * with the neighbor despiker or de-emphasis active it follows that stream. */
    const float sync_src =
        (d->despiker_mode == CVBS_DESPIKER_LEGACY && !d->deemph_active)
            ? bb : bb_filt;
    d->sync_lpf += d->sync_lpf_alpha * (sync_src - d->sync_lpf);
    float v  = d->lpf_y;
    float vs = d->sync_lpf;

    /* Adaptive envelope tracking on the clean 450 kHz sync_lpf (immune to FM noise
     * clicks!).  AGC and fading move on a ~10 ms scale, so refreshing every 8th
     * sample is still >100x faster than the signal and keeps ~12 float ops out of
     * the other 7 samples.  The slice threshold is held between refreshes. */
    if ((d->env_tick++ & 7u) == 0u) {
        if (d->level_init < 128.0f) {
            if (d->level_init == 0.0f) {
                d->sync_level  = vs;
                d->white_level = vs + 0.2f;
            } else {
                if (vs < d->sync_level)  d->sync_level  = vs;
                if (vs > d->white_level) d->white_level = vs;
            }
            d->level_init += 1.0f;
        } else {
            float ds = vs - d->sync_level;
            if (ds < -0.35f) ds = -0.35f;
            if (vs < d->sync_level)  d->sync_level  += 0.03f * ds;
            else                     d->sync_level  += 0.00003f * ds;

            float dw = vs - d->white_level;
            if (dw > 0.35f) dw = 0.35f;
            if (vs > d->white_level) d->white_level += 0.015f * dw;
            else                     d->white_level += 0.00002f * dw;
        }

        float span = d->white_level - d->sync_level;
        if (span < 0.08f) span = 0.08f;

        /* Sync slice threshold sits halfway between sync-tip (0.0) and blanking
         * (0.286) = 0.145; when locked, prefer the scene-brightness-invariant 50%
         * sync/blanking plateau midpoint. */
        d->sync_thr_cur = (d->hsync_locked && d->sync_thr_locked != 0.0f)
                              ? d->sync_thr_locked
                              : (d->sync_level + 0.145f * span);
    }
    float sync_thr = d->sync_thr_cur;

    /* Store clean video sample into current scanline buffer.  In neighbor
     * mode raw_buf holds the despiked pre-de-emphasis stream; legacy/off keep
     * the original discriminator sample for the per-line click interpolator. */
    if (d->line_len < 2048) {
        if (d->despiker_mode == CVBS_DESPIKER_LEGACY)
            d->raw_buf[d->line_len] = bb;
        d->line_buf[d->line_len++] = v;
        d->line_has_raw = 1;
    }

    /* Rate-derived run lengths are precomputed in fm_cvbs_apply_std(); they used
     * to be recomputed (with two float->int conversions) on every sample. */
    const int min_hsync_s = d->min_hsync_s;   /* >= 2.0 us -> valid H-sync */
    const int resync_run  = d->resync_run_s;  /* after V-sync: real H-sync, not a 2.3 us equalising pulse */
    const int vsync_s     = d->vsync_s;       /* >= 13.5 us -> broad V-sync pulse */

    /* Leaky sync integrator tolerates single-sample FM clicks even at 8-10 dB SNR */
    if (vs < sync_thr) {
        d->sync_int += 1.0f;
        d->sync_run = (int)d->sync_int;
        /* Falling-edge H-sync detection: reject V-sync broad pulses (< 0.55*nom) during initial lock,
         * and tighten to [0.78 .. 1.06]*nom once flywheel PLL is locked */
        /* An edge is evaluated once per sync pulse: at the 2.0 us run for a
         * normal edge, at the full H-sync run for the re-phase edge after a
         * V-sync and for an early edge that has to prove its width. */
        const int edge_need = (d->resync || d->edge_defer) ? resync_run : min_hsync_s;
        if (!d->in_sync && d->sync_run >= edge_need &&
            !hsync_edge_defer(d, edge_need - min_hsync_s)) {
            int was_deferred = d->edge_defer;
            d->in_sync = 1;
            d->edge_defer = 0;
            /* Flywheel position at which the 2.0 us run was reached. */
            const float pos = d->line_pos - (float)(edge_need - min_hsync_s);
            int active_h = (d->detected_std == CVBS_STD_PAL) ? 288 : 240;
            int active_line = d->cur_line >= d->first_active &&
                              d->cur_line < d->first_active + active_h;
            /* A deferred edge on an active line is followed only inside the
             * plausible lock window; a mid-line false edge (e.g. 0.4 L) is
             * still rejected after proving its width. */
            int extend_ok = was_deferred && active_line &&
                            pos > d->nom_line_samples * 0.55f;
            int min_phase_ok = d->resync ? 1
                              : (d->hsync_locked ? ((pos > d->nom_line_samples * 0.78f) || extend_ok)
                                                 : (pos > d->nom_line_samples * 0.55f));
            int gap_here = 0;       /* confirmed deletion: the line index moves */
            int gap_drop_line = 0;  /* the line in progress mixes two lines */
            int merge_wrap = 0;     /* this edge is the boundary the flywheel just counted */
            int gap_crossing = 0, gap_field_lines = 0, gap_new_line = 0;
            if (gap_live(d)) {
                const float nls = fm_eff_line_samples(d);
                const float tol = nls * 0.016f;
                const float lagf = (float)(edge_need - min_hsync_s);
                const float dt = (float)(d->sample_pos - d->gap_cand_pos);
                /* More than ~5 % of a line early: followed, but provisional. */
                const int early = !d->resync && min_phase_ok &&
                                  pos < d->nom_line_samples * 0.95f;
                int ref_line;
                if (d->sh_valid && d->sample_pos - d->sh_t0 > (uint64_t)(nls * 16.0f))
                    d->sh_valid = 0;
                const float rpos = gap_ref_pos(d, pos, lagf, nls, &ref_line);
                const int cls = (d->sh_valid || d->resync || !min_phase_ok)
                                    ? gap_class_rel((nls > 1.0f) ? rpos / nls : 0.0f) : 0;
                if (!cls && min_phase_ok && d->gap_cand_cls &&
                    dt > nls * 0.5f - tol && dt < nls * 0.5f + tol) {
                    /* Half a line after a pending candidate: its equalising
                     * partner.  After a 2.0 ms deletion that pulse sits a few
                     * samples past the free-run limit, so jitter alone can
                     * bring it inside the lock window. */
                    min_phase_ok = 0;
                } else if (cls) {
                    const float dp = rpos - d->gap_cand_line_pos;
                    d->gap_stat_cand++;
                    if (d->gap_cand_cls == cls && dt > nls - tol && dt < nls + tol &&
                        dp > -tol && dp < tol) {
                        /* Second edge on the shifted grid, exactly one line
                         * after the first, with no edge on the old grid in
                         * between: samples were deleted. */
                        gap_pos_note(d);
                        d->gap_cand_cls = 0;
                        gap_restore_suspects(d);
                        /* Count from the grid the deletion was read on. */
                        d->cur_line = ref_line;
                        d->line_pos = rpos + lagf;
                        d->sh_valid = 0;
                        min_phase_ok = 1;
                        gap_drop_line = 1;
                        if (d->gap_rephase) {
                            /* The V-sync that opened this field already saw
                             * the deficit; only the flywheel phase is left. */
                            d->gap_rephase = 0;
                            d->gap_stat_rephase++;
                        } else if (d->gap_events_cur == 0u) {
                            const uint32_t missing = gap_class_samples(d, cls);
                            const int miss_lines = (int)((float)missing / nls);
                            if (miss_lines >= 12 && miss_lines <= 48) {
                                const int field_lines = gap_field_lines_now(d);
                                const int new_line = d->cur_line + miss_lines;
                                gap_here = 1;
                                d->gap_events_cur = 1u;
                                d->gap_event_cls = (uint8_t)cls;
                                d->gap_lines = miss_lines;
                                d->gap_stat_confirmed++;
                                gap_field_lines = field_lines;
                                if (new_line >= field_lines) {
                                    /* The deletion swallowed the V-sync: close
                                     * the current field now (its bottom rows
                                     * are history-filled) and start the next
                                     * one at the wrapped line index. */
                                    gap_crossing = 1;
                                    gap_new_line = new_line - field_lines;
                                } else {
                                    d->cur_line = new_line;
                                }
                            }
                        } else {
                            /* A second deletion in one field: keep the field
                             * marked ambiguous so publication fails closed. */
                            if (d->gap_events_cur != 2u) d->gap_stat_ambig++;
                            d->gap_events_cur = 2u;
                        }
                    } else {
                        /* First sighting.  Do not accept it (this also holds
                         * back a V-sync re-phase edge) and wait one line. */
                        d->gap_cand_cls = (uint8_t)cls;
                        d->gap_cand_pos = d->sample_pos;
                        d->gap_cand_line_pos = rpos;
                        min_phase_ok = 0;
                    }
                } else if (d->sh_valid && rpos >= d->nom_line_samples * 0.95f &&
                           (early || !min_phase_ok)) {
                    /* An edge where the held grid expects one: the early edge
                     * was not a line start.  Go back to that grid; the rows
                     * decoded since are dropped, not painted. */
                    d->sh_valid = 0;
                    d->gap_cand_cls = 0;
                    gap_restore_suspects(d);
                    d->cur_line = ref_line;
                    d->line_pos = rpos + lagf;
                    min_phase_ok = 1;
                    gap_drop_line = 1;
                    d->gap_stat_refuted++;
                } else if (min_phase_ok && early) {
                    /* Follow it, and keep the grid it leaves behind until a
                     * later edge settles which of the two was the line grid. */
                    if (!d->sh_valid) {
                        d->sh_valid = 1u;
                        d->sh_pos0 = d->line_pos;
                        d->sh_t0 = d->sample_pos;
                        d->sh_line = d->cur_line;
                        d->gap_stat_early++;
                    }
                } else if (min_phase_ok) {
                    /* An edge on the flywheel grid, or an ordinary re-phase:
                     * the lines since the last edge were merely missed. */
                    d->gap_cand_cls = 0;
                    d->sh_valid = 0;
                    if (gap_commit_suspects(d))
                        d->gap_commit_line = (uint16_t)(d->cur_line + 1);
                }
            }
            if (min_phase_ok) {
                /* After a V-sync the flywheel free-runs through the vertical
                 * interval.  The re-phase edge is evaluated 1.5 us later than
                 * a normal edge, which puts an on-grid H-sync 37 ns past the
                 * 1.06 L free-run limit: sample jitter then decides whether
                 * the wrap or the edge comes first, and with it the line
                 * index of the whole field (a one-row vertical bounce).  An
                 * edge that follows a wrap by less than a quarter line is
                 * that same line boundary, not a new line. */
                merge_wrap = d->gap_repair_on && d->resync && !gap_drop_line &&
                             d->missed_hsync > 0 &&
                             d->line_pos < d->nom_line_samples * 0.25f;
                d->resync = 0;
                /* Correct small edge jitter only on a plausible, consecutive
                 * H interval. Keep exactly the observed tail: shifting trim
                 * alone would duplicate samples or read stale buffer data. */
                int lead = d->sync_run + (int)(fs * 0.35e-6f);
                if (d->line_avg_x100 && d->last_hsync_pos && !d->missed_hsync) {
                    float err = (float)(d->sample_pos - d->last_hsync_pos) - fm_eff_line_samples(d);
                    if (err >= -3.0f && err <= 3.0f)
                        lead += (int)(err + (err < 0 ? -0.5f : 0.5f));
                }
                int trim = d->line_len - lead;
                if (trim > 0) d->line_len = trim;
                /* Periodic watch-mode capture drops shorten one line by ~198
                 * samples.  The scalar short-line fallback in decode_scanline()
                 * runs on the sample-parser core and is too slow when one line
                 * in eleven lands short.  Conceal the missing tail up to the
                 * full pixel-grid minimum so the NEON worker handles the row;
                 * the sample position/PLL itself stays untouched. */
                if (d->hsync_locked && !d->resync && !d->skip_line &&
                    !d->line_unplaced && d->line_len > 64 &&
                    d->line_len < d->px_min_len && d->px_min_len <= 2048) {
                    float fill = d->line_buf[d->line_len - 1];
                    for (int k = d->line_len; k < d->px_min_len; k++) {
                        d->line_buf[k] = fill;
                        d->raw_buf[k] = fill;
                    }
                    d->line_len = d->px_min_len;
                }
                if (gap_drop_line) {
                    /* The line in progress is a mixture of pre- and post-gap
                     * samples; drop it instead of painting it at an unknown row. */
                    if (gap_here && gap_crossing) {
                        const int interlaced = d->par_alt_votes > d->par_const_votes;
                        d->cur_line = gap_field_lines;
                        d->lines_last_field = gap_field_lines;
                        drain_batches();
                        finish_rows(d, FM_CVBS_PUB_FIELD_FINAL);
                        if (d->rows_last_field) d->frames_completed++;
                        field_done = 1;
                        if (interlaced) d->field_parity ^= 1;
                        d->cur_line = gap_new_line;
                        /* The new field starts without its first rows: they
                         * are a bounded hole of the same deletion.  Its check
                         * is the interval from the inferred boundary below to
                         * the next real V-sync. */
                        d->gap_events_cur = 1u;
                        d->gap_event_cls = 0u;
                        d->gap_stat_cross++;
                        {
                            /* Where the swallowed V-sync would have been
                             * detected, so the next field interval is still a
                             * measurement.  The line starting here has index
                             * gap_new_line + 1 and the detection sits vph
                             * lines into line 0. */
                            const float vph = d->vph_clean[d->field_parity & 1];
                            const float back = ((float)(gap_new_line + 1) - vph) *
                                               fm_eff_line_samples(d);
                            const uint64_t b = (back > 0.0f) ? (uint64_t)back : 0u;
                            d->last_vsync_pos = (d->sample_pos > b) ? d->sample_pos - b
                                                                    : d->sample_pos;
                        }
                        d->vsync_virtual = 1u;
                        d->field_phase = 0.0f;
                        d->phase_pos = d->last_vsync_pos;
                        d->vsync_cooldown = 180;
                        d->resync = 0;
                        d->skip_line = 0;
                        d->line_unplaced = 0;
                        pub_notify(d, FM_CVBS_PUB_FIELD_START);
                    }
                } else if (d->skip_line && !d->line_unplaced) {
                    /* Locate this edge, including the partial line since restart. */
                    float at = d->field_phase + (float)(d->sample_pos - d->phase_pos) - lead;
                    float line = fm_eff_line_samples(d);
                    float period = d->field_period * line / d->nom_line_samples;
                    if (at >= period) {
                        at -= period;
                        discard_coverage(d);
                        d->field_parity ^= 1;
                    }
                    d->cur_line = (int)(at / line + 0.5f);
                    d->skip_line = 0;
                } else if (d->hsync_locked && !merge_wrap) {
                    /* A line that ends more than ~4 % early may be the one a
                     * deletion cut (its resume point can look like an H edge,
                     * above all inside a broad pulse): keep its row
                     * provisional until the next edge or the V-sync decides. */
                    if (pos < d->nom_line_samples && gap_live(d)) gap_suspect_decode(d);
                    else PROFILE_ROW(d);
                }

                /* Preserve the exact leading sync samples already in line_buf */
                int keep = lead;
                if (keep > 2048) keep = 2048;
                if (trim > 0 && trim + keep <= 2048) {
                    for (int k = 0; k < keep; k++) {
                        d->line_buf[k] = d->line_buf[trim + k];
                        d->raw_buf[k]  = d->raw_buf[trim + k];
                    }
                } else {
                    for (int k = 0; k < keep; k++) {
                        d->line_buf[k] = d->sync_level;
                        d->raw_buf[k]  = d->sync_level;
                    }
                }
                d->line_len = keep;
                d->edge_prev_pos = d->line_pos;
                d->edge_prev_inc = merge_wrap ? 0u : 1u;
                d->line_pos = (float)keep;
                d->cur_line_start_pos = d->sample_pos - (uint64_t)keep;
                d->pq_line_clicks = 0u;
                if (d->last_hsync_pos != 0u && d->sample_pos > d->last_hsync_pos) {
                    uint64_t gap = d->sample_pos - d->last_hsync_pos;
                    /* Drop a skipped line or a V-sync interval. */
                    if (gap > d->nom_line_samples * 0.95f && gap < d->nom_line_samples * 1.05f) {
                        d->line_sum += gap;
                        if (++d->line_n >= 4096u) {
                            d->line_avg_x100 = (uint32_t)((d->line_sum * 100u) / d->line_n);
                            d->line_sum = 0u;
                            d->line_n = 0u;
                        }
                    }
                }
                d->last_hsync_pos = d->sample_pos;
                if (!merge_wrap) d->cur_line++;
                d->hsync_count++;
                d->hsync_locked = 1;
                d->missed_hsync = 0;
                if (d->vsync_cooldown > 0) d->vsync_cooldown--;
            }
        }
        /* Broad V-sync pulse detection (>= 13.5 us continuous sync) */
        /* A broad interference pulse can arrive after the 180-line
         * cooldown but before either standard's vertical interval.  Keep
         * ~37 lines (NTSC) / ~62 lines (PAL) of margin for capture gaps that
         * shorten the received-sample field interval by a few lines; the old
         * 250/298 lines rejected real V-syncs whenever the G2 sender rearmed
         * between chunks, losing fields until the 350-line free-run wrap. */
        if (d->sync_run == vsync_s && d->vsync_cooldown == 0 &&
            d->last_vsync_pos && d->sample_pos - d->last_vsync_pos <
                (uint64_t)(fm_eff_line_samples(d) * (d->force_std == CVBS_STD_PAL ? 250 : 225))) {
            d->rejected_vsync++;
            d->vsync_cooldown = 3;
        }
        if (d->sync_run == vsync_s && d->vsync_cooldown == 0) {
            drain_batches();
            d->vsync_count++;
            uint64_t gap64 = 0u;
            if (d->last_vsync_pos != 0u && d->sample_pos > d->last_vsync_pos) {
                gap64 = d->sample_pos - d->last_vsync_pos;
                d->vsync_gap_samples = (gap64 > 0xffffffffu) ? 0xffffffffu : (uint32_t)gap64;
            }
            /* A partial window is not a measurement of the field period. */
            int full_interval = d->last_vsync_pos != 0 && !d->line_unplaced;
            d->last_vsync_pos = d->sample_pos;
            const int ended_parity = d->field_parity & 1;
            const int was_virtual = d->vsync_virtual;
            uint32_t late_x = 0u;   /* this V-sync was detected late_x samples late */
            int clean_field = 0;    /* interval and line count are a clean reference */
            int deficit_open = 0;   /* a deletion-sized deficit was left unexplained */
            d->vsync_virtual = 0u;
            d->gap_cand_cls = 0u;
            /* V-sync deficit repair.  A deletion that ends in the last lines
             * of a field, or inside the vertical interval, leaves no second
             * H edge to confirm it; the field interval is short by exactly
             * the deleted samples instead.  The deficit alone does not say
             * where the hole is: a deletion in the lines right after the
             * previous V-sync shortens the interval by the same amount, and
             * padding the line count then draws the whole field 31 rows too
             * high.  The flywheel settles it.  It still runs on the
             * pre-deletion grid, so it must not be on the V-sync phase of the
             * field that starts here, and advancing it by the deficit must
             * put it there and on a complete field; a flywheel that was
             * re-phased after an earlier deletion fails that test and the
             * field is left short (not published). */
            const int deficit_known = full_interval && gap64 > 0u &&
                                      gap64 <= 0xffffffffULL && !was_virtual &&
                                      d->vsync_gap_clean > 100000u;
            const int deficit = deficit_known
                                    ? (int)d->vsync_gap_clean - (int)(uint32_t)gap64 : 0;
            if (deficit_known) gap_deficit_note(d, deficit);
            if (deficit_known && d->gap_repair_on && !d->gap_suspend && !d->gap_noroom &&
                gap_std_ok(d) && d->hsync_locked && d->gap_events_cur == 0u && !d->gap_rephase) {
                uint32_t late = 0u;
                if (gap_class_deficit(d, deficit, &late)) {
                    const float nls = fm_eff_line_samples(d);
                    float lp = d->line_pos;
                    int have = d->cur_line;
                    if (d->sh_valid) {
                        /* An early edge is still unsettled: read the deficit
                         * on the grid from before it. */
                        lp = d->sh_pos0 + (float)(d->sample_pos - d->sh_t0);
                        have = d->sh_line;
                    } else if (d->last_hsync_pos != 0u && d->sample_pos > d->last_hsync_pos &&
                        (float)(d->sample_pos - d->last_hsync_pos) < nls * 0.75f) {
                        /* An H edge was accepted less than a line ago.  In a
                         * clean field that is the leading edge of the first
                         * broad pulse, on the grid; after a deletion that
                         * ends inside the broad-pulse train it is the resume
                         * point, which is on no grid at all.  Take the
                         * flywheel as it ran before that edge (the two are
                         * identical in the clean case). */
                        lp = d->edge_prev_pos + (float)(d->sample_pos - d->last_hsync_pos);
                        have -= d->edge_prev_inc ? 1 : 0;
                    }
                    /* The field that starts here: the other one of an
                     * interlaced frame, the same one otherwise. */
                    const int next_par = (d->par_alt_votes > d->par_const_votes)
                                             ? (ended_parity ^ 1) : ended_parity;
                    /* A flywheel that already sits on that V-sync phase was
                     * re-phased after the deletion (or the deletion was a
                     * whole number of lines): the hole is somewhere earlier
                     * in the field and cannot be placed from here. */
                    float lp0 = lp;
                    for (int k = 0; k < 64 && lp0 >= d->line_limit; k++) lp0 -= nls;
                    const int stale_grid = !gap_vph_legal(d, lp0 / d->nom_line_samples,
                                                          next_par);
                    /* Rows decoded on missed edges became picture rows a few
                     * lines ago, because an edge then arrived on the flywheel
                     * grid.  With a deletion in this field that edge was a
                     * half-line pulse of the vertical interval seen on the
                     * old grid, and those rows mix pre- and post-gap samples:
                     * the field cannot be shown. */
                    const int late_commit = d->gap_commit_line &&
                        d->cur_line + 1 - (int)d->gap_commit_line < 14;
                    lp += (float)deficit;
                    int adv = 0;
                    while (lp >= d->line_limit && adv < 64) { lp -= nls; adv++; }
                    const int want = gap_field_lines_now(d);
                    have += adv;
                    if (stale_grid && !late_commit &&
                        gap_vph_legal(d, lp / d->nom_line_samples, next_par) &&
                        have >= want - 1 && have <= want + 1) {
                        gap_restore_suspects(d);
                        d->gap_events_cur = 1u;
                        d->gap_lines = adv;
                        d->cur_line = have;
                        d->line_pos = lp;   /* the flywheel is on the new grid now */
                        d->gap_stat_late++;
                        late_x = late;
                    } else {
                        deficit_open = 1;
                    }
                }
            }
            gap_commit_suspects(d);
            d->sh_valid = 0u;
            /* Second witness.  A deletion read off the H edges moved this
             * field's line index; the field interval must be short by the
             * same amount.  After a field that was closed without its V-sync
             * the interval from the inferred boundary must be one field.  If
             * neither can be measured, or it does not agree, the edges were
             * something else: the field is not published. */
            if (d->gap_events_cur == 1u && (d->gap_event_cls || was_virtual)) {
                const int tol = (int)(0.5f * fm_eff_line_samples(d));
                int ok = 0;
                if (d->gap_event_cls && deficit_known) {
                    const int g = (int)gap_class_samples(d, d->gap_event_cls);
                    ok = (deficit >= g - tol && deficit <= g + tol);
                } else if (!d->gap_event_cls && full_interval && gap64 > 0u &&
                           gap64 <= 0xffffffffULL && d->vsync_gap_clean > 100000u) {
                    const int err = (int)(uint32_t)gap64 - (int)d->vsync_gap_clean;
                    ok = (err >= -tol && err <= tol);
                }
                if (!ok) {
                    d->gap_events_cur = 2u;
                    d->gap_stat_unverified++;
                    gap_fuse_hit(d);
                }
            }
            d->gap_event_cls = 0u;
            if (d->gap_fuse) d->gap_fuse--;
            if (d->gap_suspend) d->gap_suspend--;
            if (d->gap_repair_on) {
                /* A camera whose line length leaves a class window no room
                 * gets the legacy path, where a deletion costs one field and
                 * nothing is moved.  Two samples of hysteresis: the line
                 * length is re-measured every 4096 lines. */
                const int r2 = fm_cvbs_gap_room(d, 1), r15 = fm_cvbs_gap_room(d, 0);
                const int room = r2 < r15 ? r2 : r15;
                if (room < FM_GAP_ROOM_MIN) {
                    if (!d->gap_noroom) {
                        d->gap_noroom = 1u;
                        gap_pending_clear(d);
                    }
                } else if (room >= FM_GAP_ROOM_MIN + 2) {
                    d->gap_noroom = 0u;
                }
            }
            /* Field length check (repair on).  A field in which no deletion
             * was placed has the line count of the clean fields of its
             * parity, give or take one.  One that is two or more lines off
             * began or ended on a mistimed V-sync (what a deletion close to
             * n + 1/2 lines leaves in the field after it: 266 lines, every
             * row four lines off) or lost a whole number of lines, and its
             * rows sit that many lines off.  It is not published and is no
             * reference for the interval, the line count or the V-sync
             * phase.  A count that the next field of the same parity repeats
             * is the source's own and becomes the reference. */
            const uint16_t len_cand = d->field_lines_cand[ended_parity];
            int len_off = 0;
            d->field_lines_cand[ended_parity] = 0u;
            if (d->gap_repair_on && gap_std_ok(d) && d->hsync_locked && full_interval &&
                d->gap_events_cur == 0u && !was_virtual && d->cur_line >= 250 &&
                d->cur_line < 350) {
                const int ref = d->field_lines_par[ended_parity]
                                    ? (int)d->field_lines_par[ended_parity]
                                    : (int)d->field_lines_par[ended_parity ^ 1];
                len_off = ref && (d->cur_line < ref - FM_GAP_LEN_TOL ||
                                  d->cur_line > ref + FM_GAP_LEN_TOL) &&
                          len_cand != (uint16_t)d->cur_line;
            }
            if (full_interval && gap64 > 0u && gap64 <= 0xffffffffULL &&
                d->gap_events_cur == 0u && !was_virtual && d->cur_line >= 250 &&
                d->cur_line < 350) {
                uint32_t gap32 = (uint32_t)gap64;
                float fp = d->field_period;
                if (fp > 0.0f && (float)gap32 > fp * 0.98f &&
                    (float)gap32 < fp * 1.02f) {
                    if (len_off) {
                        d->field_lines_cand[ended_parity] = (uint16_t)d->cur_line;
                    } else {
                        d->vsync_gap_clean = gap32;
                        clean_field = d->hsync_locked;
                    }
                }
            }
            if (clean_field) d->field_lines_par[ended_parity] = (uint16_t)d->cur_line;
            if (len_off) {
                d->gap_events_cur = 2u;
                d->gap_stat_len++;
            }
            if (d->line_unplaced) {
                /* A window boundary left the row unknown: place the staged tail of the
                 * field that just ended, backwards from this V-sync. */
                place_staged(d);
            } else if (full_interval && d->cur_line >= 250 && d->cur_line < 350) {
                d->field_len_hint = d->cur_line;
            }
            /* Rebuild rows this field never produced, then start a fresh map.
             * The line count is set first so a publication hook can gate on it. */
            d->lines_last_field = d->cur_line;
            finish_rows(d, FM_CVBS_PUB_FIELD_FINAL);
            {
                const float fsf = (float)d->sample_rate_hz;
                const cvbs_std_t was = d->detected_std;
                if (d->force_std != CVBS_STD_AUTO) {
                    /* A forced standard must drive geometry too, not just disable
                     * auto-detect; otherwise a caller that sets force_std after
                     * fm_cvbs_init() decodes PAL with NTSC line rate and LO. */
                    d->detected_std = d->force_std;
                    d->nom_line_samples = (d->force_std == CVBS_STD_PAL)
                                              ? fsf / 15625.0f : fsf / 15734.2657f;
                    d->out_h = (d->force_std == CVBS_STD_PAL) ? 288 : 240;
                } else if (full_interval && d->cur_line > 200 && d->cur_line < 350) {
                    if (d->cur_line > 285) {
                        d->detected_std = CVBS_STD_PAL;
                        d->nom_line_samples = fsf / 15625.0f;
                        d->out_h = 288;
                    } else {
                        d->detected_std = CVBS_STD_NTSC;
                        d->nom_line_samples = fsf / 15734.2657f;
                        d->out_h = 240;
                    }
                }
                /* Geometry and the chroma LO table are per-standard; refresh only
                 * when the decision actually changes (once per standard switch). */
                if (d->detected_std != was) {
                    fm_cvbs_apply_std(d);
                    pq_reset_burst_and_hist(d);
                    d->field_lines_par[0] = d->field_lines_par[1] = 0u;
                    d->field_lines_cand[0] = d->field_lines_cand[1] = 0u;
                    d->vph_clean[0] = d->vph_clean[1] = 0.0f;
                    clean_field = 0;
                }
            }
            if (d->cur_line > 100 && d->rows_last_field) {
                d->frames_completed++;
                field_done = 1;
            }
            d->cur_line = 0;
            d->gap_commit_line = 0u;
            d->vsync_cooldown = 180;
            /* The second field of an interlaced source starts half a line later, so its
             * first H-sync lands near half a line in the PLL grid.  Detect that here and
             * let that one edge re-phase; a line-aligned field keeps the strict gate. */
            {
                float vph = d->line_pos / d->nom_line_samples;
                d->resync = (vph > 0.35f && vph < 0.75f) ? 1 : 0;
                if (clean_field) d->vph_clean[d->resync] = vph;
                /* Parity is *measured*, not toggled: the sub-line phase of the
                 * V-sync edge says which field of the frame this is.  A field that
                 * starts half a line into the PLL grid is the second one. */
                d->field_parity = d->resync;
                /* Stabilized interlaced field-parity votes for sub-line vertical blit. */
                if (d->par_prev >= 0) {
                    if (d->field_parity != d->par_prev) {
                        if (d->par_alt_votes < 16) d->par_alt_votes++;
                        if (d->par_const_votes > 0) d->par_const_votes--;
                    } else {
                        if (d->par_const_votes < 16) d->par_const_votes++;
                        if (d->par_alt_votes > 0) d->par_alt_votes--;
                    }
                    d->par_vshift = (d->par_alt_votes > d->par_const_votes + 2)
                                        ? (d->field_parity ? 1 : -1) : 0;
                }
                d->par_prev = d->field_parity;
            }
            d->field_phase = 0.0f;
            d->phase_pos = d->sample_pos - (uint32_t)vsync_s;
            if (late_x) {
                /* The deletion ended inside the broad-pulse train, so this
                 * field began late_x samples before the detection.  Replay
                 * the flywheel across them: the line index and the phase are
                 * then what an on-time detection would have left. */
                const float nls = fm_eff_line_samples(d);
                float lp = d->line_pos + (float)late_x;
                while (lp >= d->line_limit) {
                    lp -= nls;
                    d->cur_line++;
                    d->missed_hsync++;
                    if (d->vsync_cooldown > 0) d->vsync_cooldown--;
                }
                d->line_pos = lp;
                d->last_vsync_pos = d->sample_pos - late_x;
                d->phase_pos -= late_x;
            }
            if (deficit_open) {
                /* The interval is short by one deletion and the flywheel does
                 * not say where it went.  The row index of the field that
                 * starts here cannot be trusted either: mark it ambiguous,
                 * and let the first shifted H edge re-phase the flywheel
                 * without moving the line index a second time. */
                d->gap_events_cur = 2u;
                d->gap_rephase = 1u;
                d->gap_stat_ambig++;
                gap_fuse_hit(d);
            } else {
                d->gap_rephase = 0u;
            }
            pub_notify(d, FM_CVBS_PUB_FIELD_START);
        }
    } else {
        d->sync_int -= 2.0f;
        if (d->sync_int <= 0.0f) {
            d->sync_int = 0.0f;
            d->in_sync = 0;
            d->sync_run = 0;
            d->edge_defer = 0;
        }
    }

    /* Flywheel free-run if an H-sync pulse was lost in heavy FPV noise */
    d->line_pos += 1.0f;
    if (d->line_pos >= d->line_limit) {
        if (d->missed_hsync < 10 || d->line_unplaced) {
            if (gap_live(d)) gap_suspect_decode(d);
            else PROFILE_ROW(d);
        }
        d->line_len = 0;
        d->line_pos -= fm_eff_line_samples(d);
        d->cur_line_start_pos = d->sample_pos;
        d->line_has_raw = 0;
        d->pq_line_clicks = 0u;
        d->cur_line++;
        d->missed_hsync++;
        /* Reset from missed line edges, not per-sample sync level. This also
         * works for a stuck low input and for the NEON seven-sample fast path. */
        if (d->missed_hsync >= 10) {
            if (d->missed_hsync == 32 && d->frames_completed) {
                d->level_init = 0.0f;
                d->sync_height_avg = 0;
                d->chroma_hist = 0;
                d->resync = 1;
                d->reacquired_levels++;
            }
            d->hsync_locked = 0;
            d->sync_thr_locked = 0.0f;
            d->color_locked = 0;
            d->colour_hold = 0;
        }
        if (d->vsync_cooldown > 0) d->vsync_cooldown--;
        /* Free-run field wrap.  Keep it above both field lengths (262 NTSC, 312 PAL)
         * so the V-sync still sees the real count and auto-detect can tell them apart;
         * the old 263 reset fired before a PAL field could ever reach 285. */
        if (d->cur_line >= 350) {
            drain_batches();
            if (d->line_unplaced) place_staged(d);
            gap_commit_suspects(d);
            d->gap_cand_cls = 0u;
            d->gap_rephase = 0u;
            d->sh_valid = 0u;
            finish_rows(d, FM_CVBS_PUB_ABORT);
            d->cur_line = 0;
            d->gap_commit_line = 0u;
            d->free_wraps++;
            d->last_vsync_pos = 0;
            /* No source V-sync. A free-running wrap is not a new field. */
        }
    }

    return field_done;
}

int fm_cvbs_process_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count)
{
    int fields = 0;
    int32_t pi = d->prev_i;
    int32_t pq = d->prev_q;
    const float sign = d->invert_fm ? -1.0f : 1.0f;

    for (uint32_t n = 0; n < count; n++) {
        int32_t ci = iq[2u * n];
        int32_t cq = iq[2u * n + 1u];
        float cross = (float)(pi * cq - pq * ci);
        float dot   = (float)(pi * ci + pq * cq);
        pi = ci;
        pq = cq;
        float df = disc_df(d, cross, dot, sign);
        fields += process_baseband_sample(d, df);
    }
    d->prev_i = pi;
    d->prev_q = pq;
    return fields;
}

int fm_cvbs_process_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count)
{
    int fields = 0;
    int32_t pi = d->prev_i;
    int32_t pq = d->prev_q;
    const float sign = d->invert_fm ? -1.0f : 1.0f;

    for (uint32_t n = 0; n < count; n++) {
        int32_t ci = iq[2u * n];
        int32_t cq = iq[2u * n + 1u];
        float cross = (float)(pi * cq - pq * ci);
        float dot   = (float)(pi * ci + pq * cq);
        pi = ci;
        pq = cq;
        float df = disc_df(d, cross, dot, sign);
        fields += process_baseband_sample(d, df);
    }
    d->prev_i = pi;
    d->prev_q = pq;
    return fields;
}

static int fm_cvbs_process_phase_i8_impl(fm_cvbs_demod_t *d, const int8_t *phase,
                                         uint32_t count, int stop_on_field,
                                         uint32_t *used_out)
{
    int fields = 0;
    uint32_t used = 0;
    const float sign = d->invert_fm ? -1.0f : 1.0f;
    const float scale = PI_F / 127.0f;

#ifdef ODJI_CVBS_NEON
    batching = 1;
#endif
    for (uint32_t n = 0; n < count; n++) {
        used = n + 1u;
#ifdef ODJI_CVBS_NEON
        /* Between two envelope refreshes the threshold is constant. Speculate
         * only over the seven following samples. If even one crosses sync, trips
         * a legacy click, or is a neighbor-despiker impulse, retry in the ordinary
         * state machine. De-emphasis and neighbor lookahead are simulated on local
         * state and committed only when the whole block is safe. */
        const int impulse = (d->despiker_mode == CVBS_DESPIKER_IMPULSE);
        const uint32_t need = impulse ? 8u : 7u;
        if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR && !d->deemph_active &&
            d->desp_count >= 2 && count - n >= 8u && d->line_len <= 2040 &&
            d->line_pos + 8 < d->line_limit &&
            d->sync_int == 0.0f && d->in_sync == 0 && d->sync_run == 0 &&
            d->edge_defer == 0) {
            /* Active-state fast path.  Validate all 8 neighbor-despiker
             * samples with one int16x8 pass, convert the eight selected
             * phase values to float in one vector multiply, then run the
             * sequential y/s envelopes.  Same arithmetic and commit
             * conditions as the generic 8-sample path; falls back on any
             * event. */
            const float lpf_a = d->lpf_alpha, sync_a = d->sync_lpf_alpha;
            const int sgn = (sign > 0.0f) ? 1 : -1;
            const int tc = (int)(despike_thr_for(d) / scale);
            float qf0 = d->desp_p0 * (1.0f / scale) * (float)sgn;
            float qf1 = d->desp_p1 * (1.0f / scale) * (float)sgn;
            int p0q = (int)(qf0 + (qf0 >= 0.0f ? 0.5f : -0.5f));
            int p1q = (int)(qf1 + (qf1 >= 0.0f ? 0.5f : -0.5f));
            int8x8_t bytes = vld1_s8(phase + n);
            int16x8_t qv = vmovl_s8(bytes);
            if (sgn < 0) qv = vnegq_s16(qv);
            int16x8_t centers = vextq_s16(vdupq_n_s16((int16_t)p1q), qv, 7);
            int16x8_t left = vextq_s16(vdupq_n_s16((int16_t)p0q), centers, 7);
            int16x8_t right = qv;
            int16x8_t hi = vmaxq_s16(left, right);
            int16x8_t lo = vminq_s16(left, right);
            int16x8_t tc_v = vdupq_n_s16((int16_t)tc);
            uint16x8_t ok = vandq_u16(
                vreinterpretq_u16_s16(vcleq_s16(centers, vaddq_s16(hi, tc_v))),
                vreinterpretq_u16_s16(vcleq_s16(vsubq_s16(lo, tc_v), centers)));
            int safe = (vminvq_u16(ok) == 0xffffu);
            if (safe) {
                int32x4_t c_lo = vmovl_s16(vget_low_s16(centers));
                int32x4_t c_hi = vmovl_high_s16(centers);
                float bbv[8] __attribute__((aligned(16)));
                vst1q_f32(bbv, vmulq_n_f32(vcvtq_f32_s32(c_lo), scale));
                vst1q_f32(bbv + 4, vmulq_n_f32(vcvtq_f32_s32(c_hi), scale));
                float y = d->lpf_y, s = d->sync_lpf;
                float *__restrict lb = &d->line_buf[d->line_len];
                const uint32_t t0 = d->env_tick;
                const int jref = (int)((8u - (t0 & 7u)) & 7u);
                float sv[8];
#pragma clang loop unroll(full)
                for (int j = 0; j < 8; ++j) {
                    float bb = bbv[j];
                    y += lpf_a * (bb - y);
                    s += sync_a * (bb - s);
                    lb[j] = y;
                    sv[j] = s;
                }
                const float sref = sv[jref];
                float le = d->level_init, sl = d->sync_level, wl = d->white_level;
                if (le < 128.0f) {
                    if (le == 0.0f) { sl = sref; wl = sref + 0.2f; }
                    else {
                        if (sref < sl) sl = sref;
                        if (sref > wl) wl = sref;
                    }
                    le += 1.0f;
                } else {
                    float ds = sref - sl;
                    if (ds < -0.35f) ds = -0.35f;
                    if (sref < sl) sl += 0.03f * ds;
                    else           sl += 0.00003f * ds;
                    float dw = sref - wl;
                    if (dw > 0.35f) dw = 0.35f;
                    if (sref > wl) wl += 0.015f * dw;
                    else           wl += 0.00002f * dw;
                }
                float span = wl - sl;
                if (span < 0.08f) span = 0.08f;
                const float low_old = d->sync_thr_cur;
                const float low_new = (d->hsync_locked && d->sync_thr_locked != 0.0f)
                                          ? d->sync_thr_locked : (sl + 0.145f * span);
                float min_all = sv[0], min_pre = sv[0];
#pragma clang loop unroll(full)
                for (int j = 1; j < 8; ++j) {
                    if (sv[j] < min_all) min_all = sv[j];
                    if (j < jref && sv[j] < min_pre) min_pre = sv[j];
                }
                int abort = (min_all < low_new) | (jref > 0 && min_pre < low_old);
                if (!abort) {
                    d->line_has_raw = 1;
                    d->lpf_y = y;
                    d->sync_lpf = s;
                    d->desp_p0 = (float)((int)phase[n + 6] * sgn) * scale;
                    d->desp_p1 = (float)((int)phase[n + 7] * sgn) * scale;
                    d->level_init = le;
                    d->sync_level = sl;
                    d->white_level = wl;
                    d->sync_thr_cur = low_new;
                    d->line_len += 8;
                    d->line_pos += 8;
                    d->sample_pos += 8;
                    d->env_tick += 8;
                    used = n + 8u;
                    n += 7;
                    continue;
                }
            }
        }
        if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR && !d->deemph_active &&
            d->desp_count >= 2 && count - n >= 8u && d->line_len <= 2040 &&
            d->line_pos + 8 < d->line_limit) {
            /* General 8-sample neighbor fast path: phase-independent envelope
             * refresh, sync run/decay, and integer despike validation, commit
             * only when the whole block stays away from edge/vsync events. */
            float y = d->lpf_y, s = d->sync_lpf;
            const float lpf_a = d->lpf_alpha, sync_a = d->sync_lpf_alpha;
            const int sgn = (sign > 0.0f) ? 1 : -1;
            const float inv_scale = 1.0f / scale;
            const int tc = (int)(despike_thr_for(d) / scale);
            const int hsync_locked = d->hsync_locked;
            const float sync_thr_locked = d->sync_thr_locked;
            const int resync = d->resync;
            const int resync_run = d->resync_run_s;
            const int min_hsync = d->min_hsync_s;
            const int vsync_s = d->vsync_s;
            float qf0 = d->desp_p0 * inv_scale * (float)sgn;
            float qf1 = d->desp_p1 * inv_scale * (float)sgn;
            int p0q = (int)(qf0 + (qf0 >= 0.0f ? 0.5f : -0.5f));
            int p1q = (int)(qf1 + (qf1 >= 0.0f ? 0.5f : -0.5f));
            float *__restrict lb = &d->line_buf[d->line_len];
            const uint32_t t0 = d->env_tick;
            const int jref = (int)((8u - (t0 & 7u)) & 7u);
            float le = d->level_init, sl = d->sync_level, wl = d->white_level;
            float low = d->sync_thr_cur;
            float si = d->sync_int;
            int ins = d->in_sync, srun = d->sync_run, edef = d->edge_defer;
            int safe = 1, abort = 0;
            const int active = (si == 0.0f && ins == 0 && srun == 0 && edef == 0);
#pragma clang loop unroll(full)
            for (int j = 0; j < 8; ++j) {
                int qz = (int)phase[n+j] * sgn;
                int hi = p0q > qz ? p0q : qz;
                int lo = p0q < qz ? p0q : qz;
                safe &= (int)(p1q <= hi + tc) & (int)(p1q >= lo - tc);
                int qb = p1q;
                p0q = p1q;
                p1q = qz;
                float bb = (float)qb * scale;
                y += lpf_a * (bb - y);
                s += sync_a * (bb - s);
                lb[j] = y;
                if (j == jref) {
                    if (le < 128.0f) {
                        if (le == 0.0f) { sl = s; wl = s + 0.2f; }
                        else {
                            if (s < sl) sl = s;
                            if (s > wl) wl = s;
                        }
                        le += 1.0f;
                    } else {
                        float ds = s - sl;
                        if (ds < -0.35f) ds = -0.35f;
                        if (s < sl) sl += 0.03f * ds;
                        else        sl += 0.00003f * ds;
                        float dw = s - wl;
                        if (dw > 0.35f) dw = 0.35f;
                        if (s > wl) wl += 0.015f * dw;
                        else        wl += 0.00002f * dw;
                    }
                    float span = wl - sl;
                    if (span < 0.08f) span = 0.08f;
                    low = (hsync_locked && sync_thr_locked != 0.0f)
                              ? sync_thr_locked : (sl + 0.145f * span);
                }
                if (active) {
                    if (s < low) { abort = 1; break; }
                } else if (s < low) {
                    si += 1.0f;
                    srun = (int)si;
                    if (!ins) {
                        int need_e = (resync || edef) ? resync_run : min_hsync;
                        if (srun >= need_e) { abort = 1; break; }
                    }
                    if (srun == vsync_s) { abort = 1; break; }
                } else {
                    si -= 2.0f;
                    if (si <= 0.0f) { si = 0.0f; ins = 0; srun = 0; edef = 0; }
                }
            }
            if (safe && !abort) {
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->desp_p0 = (float)p0q * scale;
                d->desp_p1 = (float)p1q * scale;
                d->level_init = le;
                d->sync_level = sl;
                d->white_level = wl;
                d->sync_thr_cur = low;
                d->sync_int = si;
                d->in_sync = ins;
                d->sync_run = srun;
                d->edge_defer = (uint8_t)edef;
                d->line_len += 8;
                d->line_pos += 8;
                d->sample_pos += 8;
                d->env_tick += 8;
                used = n + 8u;
                n += 7;
                continue;
            }
        }
        if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR && !d->deemph_active &&
            d->desp_count >= 2 && (d->env_tick & 7u) == 1u && count - n >= 7u &&
            d->line_len <= 2041 && d->line_pos + 7 < d->line_limit &&
            d->sync_int > 0) {
            float y = d->lpf_y, s = d->sync_lpf;
            const float low = d->sync_thr_cur;
            const int sgn = (sign > 0.0f) ? 1 : -1;
            const float inv_scale = 1.0f / scale;
            float qf0 = d->desp_p0 * inv_scale * (float)sgn;
            float qf1 = d->desp_p1 * inv_scale * (float)sgn;
            int p0q = (int)(qf0 + (qf0 >= 0.0f ? 0.5f : -0.5f));
            int p1q = (int)(qf1 + (qf1 >= 0.0f ? 0.5f : -0.5f));
            const int tc = (int)(despike_thr_for(d) / scale);
            float *lb = &d->line_buf[d->line_len];
            int all_low = 1, all_high = 1, safe = 1;
#pragma clang loop unroll(full)
            for (int j = 0; j < 7; ++j) {
                int qz = (int)phase[n+j] * sgn;
                int hi = p0q > qz ? p0q : qz;
                int lo = p0q < qz ? p0q : qz;
                safe &= (int)(p1q <= hi + tc) & (int)(p1q >= lo - tc);
                int qb = p1q;
                p0q = p1q;
                p1q = qz;
                float bb = (float)qb * scale;
                y += d->lpf_alpha * (bb - y);
                s += d->sync_lpf_alpha * (bb - s);
                lb[j] = y;
                all_low &= s < low;
                all_high &= s >= low;
            }
            if (safe && all_low && (d->in_sync ||
                ((float)d->sync_run + 7.0f <
                 (float)((d->resync || d->edge_defer) ? d->resync_run_s
                                                      : d->min_hsync_s))) &&
                d->sync_run + 7 < d->vsync_s) {
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->desp_p0 = (float)p0q * scale;
                d->desp_p1 = (float)p1q * scale;
                d->sync_int += 7.0f;
                d->sync_run = (int)d->sync_int;
                d->line_len += 7;
                d->line_pos += 7;
                d->sample_pos += 7;
                d->env_tick += 7;
                used = n + 7u;
                n += 6;
                continue;
            }
            if (safe && all_high) {
                float si = d->sync_int;
                int ins = d->in_sync, srun = d->sync_run, edef = d->edge_defer;
                for (int j = 0; j < 7; ++j) {
                    si -= 2.0f;
                    if (si <= 0.0f) { si = 0.0f; ins = 0; srun = 0; edef = 0; }
                }
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->desp_p0 = (float)p0q * scale;
                d->desp_p1 = (float)p1q * scale;
                d->sync_int = si;
                d->in_sync = ins;
                d->sync_run = srun;
                d->edge_defer = (uint8_t)edef;
                d->line_len += 7;
                d->line_pos += 7;
                d->sample_pos += 7;
                d->env_tick += 7;
                used = n + 7u;
                n += 6;
                continue;
            }
        }
        if (d->despiker_mode == CVBS_DESPIKER_OFF && !d->deemph_active &&
            (d->env_tick & 7u) == 1u && count - n >= 8u && d->sync_int == 0 &&
            d->line_len <= 2040 && d->line_pos + 8 < d->line_limit) {
            float y = d->lpf_y, s = d->sync_lpf;
            const float low = d->sync_thr_cur;
            float *lb = &d->line_buf[d->line_len];
            int safe = 1;
#pragma clang loop unroll(full)
            for (int j = 0; j < 7; ++j) {
                float z = sign * (float)phase[n+j] * scale;
                y += d->lpf_alpha * (z - y);
                s += d->sync_lpf_alpha * (z - s);
                lb[j] = y;
                safe &= s >= low;
            }
            {
                float z = sign * (float)phase[n+7] * scale;
                y += d->lpf_alpha * (z - y);
                s += d->sync_lpf_alpha * (z - s);
                lb[7] = y;
            }
            float le = d->level_init;
            float sl = d->sync_level, wl = d->white_level;
            if (le < 128.0f) {
                if (le == 0.0f) {
                    sl = s;
                    wl = s + 0.2f;
                } else {
                    if (s < sl) sl = s;
                    if (s > wl) wl = s;
                }
                le += 1.0f;
            } else {
                float ds = s - sl;
                if (ds < -0.35f) ds = -0.35f;
                if (s < sl) sl += 0.03f * ds;
                else        sl += 0.00003f * ds;
                float dw = s - wl;
                if (dw > 0.35f) dw = 0.35f;
                if (s > wl) wl += 0.015f * dw;
                else        wl += 0.00002f * dw;
            }
            float span = wl - sl;
            if (span < 0.08f) span = 0.08f;
            const float nstc = (d->hsync_locked && d->sync_thr_locked != 0.0f)
                                   ? d->sync_thr_locked
                                   : (sl + 0.145f * span);
            if (s < nstc) safe = 0;
            if (safe) {
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->level_init = le;
                d->sync_level = sl;
                d->white_level = wl;
                d->sync_thr_cur = nstc;
                d->line_len += 8;
                d->line_pos += 8;
                d->sample_pos += 8;
                d->env_tick += 8;
                used = n + 8u;
                n += 7;
                continue;
            }
        }
        if (d->despiker_mode == CVBS_DESPIKER_OFF && !d->deemph_active &&
            (d->env_tick & 7u) == 1u && count - n >= 7u &&
            d->line_len <= 2041 && d->line_pos + 7 < d->line_limit &&
            d->sync_int > 0) {
            float y = d->lpf_y, s = d->sync_lpf, low = d->sync_thr_cur;
            float *lb = &d->line_buf[d->line_len];
            int all_low = 1, all_high = 1;
#pragma clang loop unroll(full)
            for (int j = 0; j < 7; ++j) {
                float z = sign * (float)phase[n+j] * scale;
                y += d->lpf_alpha * (z - y);
                s += d->sync_lpf_alpha * (z - s);
                lb[j] = y;
                all_low &= (s < low);
                all_high &= (s >= low);
            }
            if (all_low && (d->in_sync ||
                ((float)d->sync_run + 7.0f <
                 (float)((d->resync || d->edge_defer) ? d->resync_run_s
                                                      : d->min_hsync_s))) &&
                d->sync_run + 7 < d->vsync_s) {
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->sync_int += 7.0f;
                d->sync_run = (int)d->sync_int;
                d->line_len += 7;
                d->line_pos += 7;
                d->sample_pos += 7;
                d->env_tick += 7;
                used = n + 7u;
                n += 6;
                continue;
            }
            if (all_high) {
                float si = d->sync_int;
                int ins = d->in_sync, srun = d->sync_run, edef = d->edge_defer;
                for (int j = 0; j < 7; ++j) {
                    si -= 2.0f;
                    if (si <= 0.0f) { si = 0.0f; ins = 0; srun = 0; edef = 0; }
                }
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->sync_int = si;
                d->in_sync = ins;
                d->sync_run = srun;
                d->edge_defer = (uint8_t)edef;
                d->line_len += 7;
                d->line_pos += 7;
                d->sample_pos += 7;
                d->env_tick += 7;
                used = n + 7u;
                n += 6;
                continue;
            }
        }
        if ((d->env_tick & 7u) == 1u && count - n >= need && d->sync_int == 0 &&
            d->line_len <= 2041 && d->line_pos+7 < d->line_limit &&
            (d->despiker_mode != CVBS_DESPIKER_NEIGHBOR || d->desp_count >= 2)) {
            if (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR &&
                !d->deemph_active) {
                /* Fast clean-block path for the one-sample-delay neighbor
                 * despiker: unrolled 7 samples, fall back on any spike. */
                float y = d->lpf_y, s = d->sync_lpf, low = d->sync_thr_cur;
                const int sgn = (sign > 0.0f) ? 1 : -1;
                const float inv_scale = 1.0f / scale;
                float qf0 = d->desp_p0 * inv_scale * (float)sgn;
                float qf1 = d->desp_p1 * inv_scale * (float)sgn;
                int p0q = (int)(qf0 + (qf0 >= 0.0f ? 0.5f : -0.5f));
                int p1q = (int)(qf1 + (qf1 >= 0.0f ? 0.5f : -0.5f));
                const int tc = (int)(despike_thr_for(d) / scale);
                float *lb = &d->line_buf[d->line_len];
                int safe = 1;
#pragma clang loop unroll(full)
                for (int j = 0; j < 7; ++j) {
                    int qz = (int)phase[n+j] * sgn;
                    int hi = p0q > qz ? p0q : qz;
                    int lo = p0q < qz ? p0q : qz;
                    safe &= (int)(p1q <= hi + tc) & (int)(p1q >= lo - tc);
                    int qb = p1q;
                    p0q = p1q;
                    p1q = qz;
                    float bb = (float)qb * scale;
                    y += d->lpf_alpha * (bb - y);
                    s += d->sync_lpf_alpha * (bb - s);
                    lb[j] = y;
                    safe &= s >= low;
                }
                if (safe) {
                    d->line_has_raw = 1;
                    d->lpf_y = y;
                    d->sync_lpf = s;
                    d->desp_p0 = (float)p0q * scale;
                    d->desp_p1 = (float)p1q * scale;
                    d->line_len += 7;
                    d->line_pos += 7;
                    d->sample_pos += 7;
                    d->env_tick += 7;
                    used = n + 7u;
                    n += 6;
                    continue;
                }
            }
            if ((d->despiker_mode == CVBS_DESPIKER_OFF || impulse) &&
                !d->deemph_active) {
                /* Live Pigeon watch path: no legacy click/burst/raw scratch
                 * work is needed on clean non-sync samples; write the filtered
                 * line directly.  IMPULSE corrects adjacent opposite phase
                 * steps with one-byte lookahead on the same fast path. */
                float y = d->lpf_y, s = d->sync_lpf, low = d->sync_thr_cur;
                float *lb = &d->line_buf[d->line_len];
                int safe = 1;
                int8_t eprev = 0;
                if (impulse) {
                    int8_t prev = (n > 0u) ? phase[n-1] : phase[n];
                    eprev = phase_impulse_e(prev, phase[n]);
                }
#pragma clang loop unroll(full)
                for (int j = 0; j < 7; ++j) {
                    float z;
                    if (impulse) {
                        int8_t cur = phase[n+j];
                        int8_t nxt = phase[n+j+1];
                        int8_t enext = phase_impulse_e(cur, nxt);
                        int8_t corr = (int8_t)(uint8_t)((int)cur + (int)enext -
                                                       (int)eprev);
                        eprev = enext;
                        z = sign * (float)corr * scale;
                    } else {
                        z = sign * (float)phase[n+j] * scale;
                    }
                    y += d->lpf_alpha * (z - y);
                    s += d->sync_lpf_alpha * (z - s);
                    lb[j] = y;
                    safe &= s >= low;
                }
                if (safe) {
                    d->line_has_raw = 1;
                    d->lpf_y = y;
                    d->sync_lpf = s;
                    d->line_len += 7;
                    d->line_pos += 7;
                    d->sample_pos += 7;
                    d->env_tick += 7;
                    used = n + 7u;
                    n += 6;
                    continue;
                }
            }
            float y = d->lpf_y, s = d->sync_lpf, low = d->sync_thr_cur;
            const int neighbor = (d->despiker_mode == CVBS_DESPIKER_NEIGHBOR);
            const float dthr = despike_thr_for(d);
            const int check_clk = (d->despiker_mode == CVBS_DESPIKER_LEGACY &&
                                   d->pq_mode != CVBS_PQ_SHARP && d->declick_on);
            const int deemph_on = d->deemph_active;
            const float cthr = d->pq_click_thr;
            const float b0 = d->deemph_b0, b1 = d->deemph_b1, a1 = d->deemph_a1;
            float x1 = d->deemph_x1, y1 = d->deemph_y1;
            float p0 = d->desp_p0, p1 = d->desp_p1;
            float raws[7], values[7];
            int safe = 1;
            int8_t eprev = 0;
            if (impulse) {
                int8_t prev = (n > 0u) ? phase[n-1] : phase[n];
                eprev = phase_impulse_e(prev, phase[n]);
            }
#pragma clang loop unroll(full)
            for (int j = 0; j < 7; ++j) {
                float z;
                if (impulse) {
                    int8_t cur = phase[n+j];
                    int8_t nxt = phase[n+j+1];
                    int8_t enext = phase_impulse_e(cur, nxt);
                    int8_t corr = (int8_t)(uint8_t)((int)cur + (int)enext -
                                                   (int)eprev);
                    eprev = enext;
                    z = sign * (float)corr * scale;
                } else {
                    z = sign * (float)phase[n+j] * scale;
                }
                float bb;
                if (neighbor) {
                    float hi = p0 > z ? p0 : z;
                    float lo = p0 < z ? p0 : z;
                    if (p1 > hi + dthr || p1 < lo - dthr) {
                        safe = 0;
                        break;
                    }
                    bb = p1;
                    p0 = p1;
                    p1 = z;
                } else {
                    if (check_clk && (z > cthr || z < -cthr)) {
                        safe = 0;
                        break;
                    }
                    bb = z;
                }
                float bd = bb;
                if (deemph_on) {
                    float xc = deemph_clamp(bb);
                    bd = b0 * xc + b1 * x1 - a1 * y1;
                    bd = deemph_clamp(bd);
                    x1 = xc;
                    y1 = bd;
                }
                y += d->lpf_alpha * (bd-y);
                s += d->sync_lpf_alpha * (bd-s);
                raws[j] = bb;
                values[j] = y;
                safe &= s >= low;
            }
            if (safe) {
                for (int j = 0; j < 7; ++j) {
                    d->raw_buf[d->line_len+j] = raws[j];
                    d->line_buf[d->line_len+j] = values[j];
                }
                if (!neighbor) d->last_good_bb = raws[6];
                if (neighbor) { d->desp_p0 = p0; d->desp_p1 = p1; }
                if (deemph_on) { d->deemph_x1 = x1; d->deemph_y1 = y1; }
                d->line_has_raw = 1;
                d->lpf_y = y;
                d->sync_lpf = s;
                d->line_len += 7;
                d->line_pos += 7;
                d->sample_pos += 7;
                d->env_tick += 7;
                used = n + 7u;
                n += 6;
                continue;
            }
        }
#endif
        int8_t phase_val = phase[n];
        if (d->despiker_mode == CVBS_DESPIKER_IMPULSE) {
            int8_t prev = (n > 0u) ? phase[n-1] : phase_val;
            int8_t next = (n + 1u < count) ? phase[n+1] : phase_val;
            phase_val = phase_impulse_correct(prev, phase_val, next);
        }
        float df = sign * (float)phase_val * scale;
        int fd = process_baseband_sample(d, df);
        if (fd) {
            fields += fd;
            if (stop_on_field) break;
        }
    }
#ifdef ODJI_CVBS_NEON
    if (stop_on_field) {
        /* Streaming callers feed 1-3 ms chunks and stop at field boundaries.
         * Keep pixel batching enabled across chunks; rows are drained at V-sync
         * (inside process_baseband_sample) and by fm_cvbs_flush_fb() before a
         * partial-field reader touches d->fb.  Draining every chunk stalled the
         * demod thread on the pixel worker and burned CPU in its wait loop. */
        batching = 1;
    } else {
        drain_batches();
        batching = 0;
    }
#endif
    if (used_out) *used_out = used;
    return fields;
}

int fm_cvbs_process_phase_i8(fm_cvbs_demod_t *d, const int8_t *phase, uint32_t count)
{
    return fm_cvbs_process_phase_i8_impl(d, phase, count, 0, 0);
}

/* Shared continuity gate for the push_* wrappers.
 *
 * A pending gap counts as a discontinuity on its own: `fm_cvbs_set_gap(n)` with
 * n > 0 means "n samples are missing", so the caller does not also have to fake a
 * broken sequence number.  (The first version only honoured the gap when `seq`
 * broke contiguity, so a caller that kept `seq` monotonic silently got the reset
 * path — which is why the first gap-aware harness measured no difference at all.) */
static void fm_cvbs_push_gap(fm_cvbs_demod_t *d, uint32_t seq)
{
    if (!d->seq_valid || seq != d->last_seq + 1u || d->gap_missing_samples > 0u) {
        fm_cvbs_gap(d);
    }
    d->last_seq = seq;
    d->seq_valid = 1;
}

int fm_cvbs_push_i16(fm_cvbs_demod_t *d, const int16_t *iq, uint32_t count, uint32_t seq)
{
    fm_cvbs_push_gap(d, seq);
    return fm_cvbs_process_i16(d, iq, count);
}

int fm_cvbs_push_i8(fm_cvbs_demod_t *d, const int8_t *iq, uint32_t count, uint32_t seq)
{
    fm_cvbs_push_gap(d, seq);
    return fm_cvbs_process_i8(d, iq, count);
}

int fm_cvbs_push_phase_i8(fm_cvbs_demod_t *d, const int8_t *phase, uint32_t count, uint32_t seq)
{
    fm_cvbs_push_gap(d, seq);
    return fm_cvbs_process_phase_i8(d, phase, count);
}

int fm_cvbs_push_phase_i8_until_field(fm_cvbs_demod_t *d, const int8_t *phase,
                                      uint32_t count, uint32_t seq,
                                      uint32_t *used)
{
    fm_cvbs_push_gap(d, seq);
    return fm_cvbs_process_phase_i8_impl(d, phase, count, 1, used);
}

void fm_cvbs_blit_src_row_span(int src_h, int pq_mode, int par_vshift, int y,
                               int *lo, int *hi)
{
    if (src_h <= 0 || src_h > CVBS_OUT_H_MAX) src_h = 240;
    if (y < 0) y = 0;
    if (y > 359) y = 359;
    const float vshift = (pq_mode != (int)CVBS_PQ_SHARP) ? (0.25f * (float)par_vshift) : 0.0f;
    const float scale = (float)src_h / 360.0f;
    float sy_f = ((float)y + 0.5f) * scale - 0.5f + vshift;
    int iy = (int)sy_f;
    if (sy_f < (float)iy) iy--;
    int a = iy - 1, b = iy + 2;
    if (a < 0) a = 0; else if (a >= src_h) a = src_h - 1;
    if (b < 0) b = 0; else if (b >= src_h) b = src_h - 1;
    if (lo) *lo = a;
    if (hi) *hi = b;
}

int fm_cvbs_blit_src_max_row(int src_h, int pq_mode, int par_vshift,
                             int row0, int row1)
{
    if (src_h <= 0 || src_h > CVBS_OUT_H_MAX) src_h = 240;
    if (row0 < 0) row0 = 0;
    if (row1 > 360) row1 = 360;
    if (row1 <= row0) return -1;
    int lo = 0, hi = 0;
    fm_cvbs_blit_src_row_span(src_h, pq_mode, par_vshift, row1 - 1, &lo, &hi);
    return hi;
}

void fm_cvbs_blit_fb_640x360_rows(const uint32_t *fb, int src_h, int pq_mode,
                                  int par_vshift, uint32_t *dst_argb,
                                  int dst_stride_px, int row0, int row1)
{
    if (src_h <= 0 || src_h > CVBS_OUT_H_MAX) src_h = 240;
    if (row0 < 0) row0 = 0;
    if (row1 > 360) row1 = 360;
    if (row1 <= row0) return;
    const float vshift = (pq_mode != (int)CVBS_PQ_SHARP) ? (0.25f * (float)par_vshift) : 0.0f;
    const float scale = (float)src_h / 360.0f;

    for (int y = row0; y < row1; y++) {
        float sy_f = ((float)y + 0.5f) * scale - 0.5f + vshift;
        int iy = (int)sy_f;
        if (sy_f < (float)iy) iy--;
        float t = sy_f - (float)iy;
        float t2 = t * t;
        float t3 = t2 * t;
        float fw0 = -0.5f * t + t2 - 0.5f * t3;
        float fw1 = 1.0f - 2.5f * t2 + 1.5f * t3;
        float fw2 = 0.5f * t + 2.0f * t2 - 1.5f * t3;

        int w0 = (int)(fw0 * 128.0f + (fw0 < 0.0f ? -0.5f : 0.5f));
        int w1 = (int)(fw1 * 128.0f + (fw1 < 0.0f ? -0.5f : 0.5f));
        int w2 = (int)(fw2 * 128.0f + (fw2 < 0.0f ? -0.5f : 0.5f));
        int w3 = 128 - (w0 + w1 + w2);

        int y0 = iy - 1, y1 = iy, y2 = iy + 1, y3 = iy + 2;
        if (y0 < 0) y0 = 0; else if (y0 >= src_h) y0 = src_h - 1;
        if (y1 < 0) y1 = 0; else if (y1 >= src_h) y1 = src_h - 1;
        if (y2 < 0) y2 = 0; else if (y2 >= src_h) y2 = src_h - 1;
        if (y3 < 0) y3 = 0; else if (y3 >= src_h) y3 = src_h - 1;

        const uint32_t *s0 = &fb[y0 * CVBS_OUT_W];
        const uint32_t *s1 = &fb[y1 * CVBS_OUT_W];
        const uint32_t *s2 = &fb[y2 * CVBS_OUT_W];
        const uint32_t *s3 = &fb[y3 * CVBS_OUT_W];
        uint32_t *dst = &dst_argb[y * dst_stride_px];

        int x = 0;
#if defined(__aarch64__) && defined(ODJI_CVBS_NEON)
#if defined(ODJI_G2_FAST_BLIT) && ODJI_G2_FAST_BLIT
        /* For 0 <= t <= 1 each outer tap has magnitude <= 128*2/27
         * before rounding. Allow 10 for -w0 and 11 for -w3 (residual
         * of three rounded taps). With the 8192 bias all partial sums
         * fit in [8192 - 21*255, 8192 + 149*255]. Rounding can make w3
         * positive. Use a signed first multiply with (b3 - 128) and
         * compensate in the seed, leaving 8192 + b3*w3 in each lane. */
        const uint8x16_t vw0 = vdupq_n_u8((uint8_t)-w0);
        const uint8x16_t vw1 = vdupq_n_u8((uint8_t)w1);
        const uint8x16_t vw2 = vdupq_n_u8((uint8_t)w2);
        const int8x16_t vw3 = vdupq_n_s8((int8_t)w3);
        const int16x8_t seed = vdupq_n_s16((int16_t)(8192 + 128 * w3));
        const uint16x8_t bias = vdupq_n_u16(8192);
#define G2_BLIT4(OFF) do { \
            uint8x16_t b0 = vreinterpretq_u8_u32(vld1q_u32(s0 + x + (OFF))); \
            uint8x16_t b1 = vreinterpretq_u8_u32(vld1q_u32(s1 + x + (OFF))); \
            uint8x16_t b2 = vreinterpretq_u8_u32(vld1q_u32(s2 + x + (OFF))); \
            uint8x16_t b3 = vreinterpretq_u8_u32(vld1q_u32(s3 + x + (OFF))); \
            int8x16_t centered = vreinterpretq_s8_u8(veorq_u8(b3, vdupq_n_u8(128))); \
            uint16x8_t lo = vreinterpretq_u16_s16( \
                vmlal_s8(seed, vget_low_s8(centered), vget_low_s8(vw3))); \
            uint16x8_t hi = vreinterpretq_u16_s16( \
                vmlal_high_s8(seed, centered, vw3)); \
            lo = vmlal_u8(lo, vget_low_u8(b1), vget_low_u8(vw1)); \
            hi = vmlal_high_u8(hi, b1, vw1); \
            lo = vmlal_u8(lo, vget_low_u8(b2), vget_low_u8(vw2)); \
            hi = vmlal_high_u8(hi, b2, vw2); \
            lo = vmlsl_u8(lo, vget_low_u8(b0), vget_low_u8(vw0)); \
            hi = vmlsl_high_u8(hi, b0, vw0); \
            uint8x8_t a = vqrshrn_n_u16(vqsubq_u16(lo, bias), 7); \
            uint8x16_t packed = vqrshrn_high_n_u16(a, vqsubq_u16(hi, bias), 7); \
            packed = vminq_u8(vmaxq_u8(packed, vminq_u8(b1, b2)), vmaxq_u8(b1, b2)); \
            vst1q_u32(dst + x + (OFF), vorrq_u32(vreinterpretq_u32_u8(packed), \
                                                  vdupq_n_u32(0xff000000u))); \
        } while (0)
        for (; x + 16 <= CVBS_OUT_W; x += 16) {
            G2_BLIT4(0);
            G2_BLIT4(4);
            G2_BLIT4(8);
            G2_BLIT4(12);
        }
        for (; x + 4 <= CVBS_OUT_W; x += 4) {
            G2_BLIT4(0);
        }
#undef G2_BLIT4
#else
        const int16x8_t vw0 = vdupq_n_s16((int16_t)w0);
        const int16x8_t vw1 = vdupq_n_s16((int16_t)w1);
        const int16x8_t vw2 = vdupq_n_s16((int16_t)w2);
        const int16x8_t vw3 = vdupq_n_s16((int16_t)w3);
        const int32x4_t vhalf = vdupq_n_s32(64);
        const int32x4_t vzero = vdupq_n_s32(0);
        const int32x4_t v255 = vdupq_n_s32(255);
        for (; x + 4 <= CVBS_OUT_W; x += 4) {
            uint8x16_t b0 = vreinterpretq_u8_u32(vld1q_u32(s0 + x));
            uint8x16_t b1 = vreinterpretq_u8_u32(vld1q_u32(s1 + x));
            uint8x16_t b2 = vreinterpretq_u8_u32(vld1q_u32(s2 + x));
            uint8x16_t b3 = vreinterpretq_u8_u32(vld1q_u32(s3 + x));
            int16x8_t c0l = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(b0)));
            int16x8_t c1l = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(b1)));
            int16x8_t c2l = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(b2)));
            int16x8_t c3l = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(b3)));
            int16x8_t c0h = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(b0)));
            int16x8_t c1h = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(b1)));
            int16x8_t c2h = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(b2)));
            int16x8_t c3h = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(b3)));
            int32x4_t a0 = vmlal_s16(vmlal_s16(vmlal_s16(vmlal_s16(vhalf, vget_low_s16(c0l), vget_low_s16(vw0)), vget_low_s16(c1l), vget_low_s16(vw1)), vget_low_s16(c2l), vget_low_s16(vw2)), vget_low_s16(c3l), vget_low_s16(vw3));
            int32x4_t a1 = vmlal_s16(vmlal_s16(vmlal_s16(vmlal_s16(vhalf, vget_high_s16(c0l), vget_high_s16(vw0)), vget_high_s16(c1l), vget_high_s16(vw1)), vget_high_s16(c2l), vget_high_s16(vw2)), vget_high_s16(c3l), vget_high_s16(vw3));
            int32x4_t a2 = vmlal_s16(vmlal_s16(vmlal_s16(vmlal_s16(vhalf, vget_low_s16(c0h), vget_low_s16(vw0)), vget_low_s16(c1h), vget_low_s16(vw1)), vget_low_s16(c2h), vget_low_s16(vw2)), vget_low_s16(c3h), vget_low_s16(vw3));
            int32x4_t a3 = vmlal_s16(vmlal_s16(vmlal_s16(vmlal_s16(vhalf, vget_high_s16(c0h), vget_high_s16(vw0)), vget_high_s16(c1h), vget_high_s16(vw1)), vget_high_s16(c2h), vget_high_s16(vw2)), vget_high_s16(c3h), vget_high_s16(vw3));
            a0 = vminq_s32(v255, vmaxq_s32(vzero, vshrq_n_s32(a0, 7)));
            a1 = vminq_s32(v255, vmaxq_s32(vzero, vshrq_n_s32(a1, 7)));
            a2 = vminq_s32(v255, vmaxq_s32(vzero, vshrq_n_s32(a2, 7)));
            a3 = vminq_s32(v255, vmaxq_s32(vzero, vshrq_n_s32(a3, 7)));
            uint16x8_t lo = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(a0)), vmovn_u32(vreinterpretq_u32_s32(a1)));
            uint16x8_t hi = vcombine_u16(vmovn_u32(vreinterpretq_u32_s32(a2)), vmovn_u32(vreinterpretq_u32_s32(a3)));
            uint32x4_t packed = vreinterpretq_u32_u8(vcombine_u8(vmovn_u16(lo), vmovn_u16(hi)));
            uint8x16_t bp = vreinterpretq_u8_u32(packed);
            bp = vminq_u8(vmaxq_u8(bp, vminq_u8(b1, b2)), vmaxq_u8(b1, b2));
            vst1q_u32(dst + x, vorrq_u32(vreinterpretq_u32_u8(bp), vdupq_n_u32(0xff000000u)));
        }
#endif
#endif
        for (; x < CVBS_OUT_W; x++) {
            uint32_t p0 = s0[x], p1 = s1[x], p2 = s2[x], p3 = s3[x];
            int r = (w0 * (int)((p0 >> 16) & 0xff) + w1 * (int)((p1 >> 16) & 0xff) +
                     w2 * (int)((p2 >> 16) & 0xff) + w3 * (int)((p3 >> 16) & 0xff) + 64) >> 7;
            int g = (w0 * (int)((p0 >>  8) & 0xff) + w1 * (int)((p1 >>  8) & 0xff) +
                     w2 * (int)((p2 >>  8) & 0xff) + w3 * (int)((p3 >>  8) & 0xff) + 64) >> 7;
            int b = (w0 * (int)( p0        & 0xff) + w1 * (int)( p1        & 0xff) +
                     w2 * (int)( p2        & 0xff) + w3 * (int)( p3        & 0xff) + 64) >> 7;
            int r1 = (int)((p1 >> 16) & 0xff), r2 = (int)((p2 >> 16) & 0xff);
            int g1 = (int)((p1 >>  8) & 0xff), g2 = (int)((p2 >>  8) & 0xff);
            int b1 = (int)( p1        & 0xff), b2 = (int)( p2        & 0xff);
            int rlo = r1 < r2 ? r1 : r2, rhi = r1 > r2 ? r1 : r2;
            int glo = g1 < g2 ? g1 : g2, ghi = g1 > g2 ? g1 : g2;
            int blo = b1 < b2 ? b1 : b2, bhi = b1 > b2 ? b1 : b2;
            if (r < rlo) r = rlo; else if (r > rhi) r = rhi;
            if (g < glo) g = glo; else if (g > ghi) g = ghi;
            if (b < blo) b = blo; else if (b > bhi) b = bhi;
            dst[x] = 0xff000000u | ((uint32_t)r << 16) | ((uint32_t)g << 8) | (uint32_t)b;
        }
    }
}

void fm_cvbs_blit_fb_640x360(const uint32_t *fb, int src_h, int pq_mode,
                             int par_vshift, uint32_t *dst_argb, int dst_stride_px)
{
    fm_cvbs_blit_fb_640x360_rows(fb, src_h, pq_mode, par_vshift, dst_argb,
                                 dst_stride_px, 0, 360);
}

void fm_cvbs_blit_640x360(const fm_cvbs_demod_t *d, uint32_t *dst_argb, int dst_stride_px)
{
    fm_cvbs_blit_fb_640x360(d->fb, d->out_h > 0 ? d->out_h : 240,
                            (int)d->pq_mode, d->par_vshift, dst_argb, dst_stride_px);
}
