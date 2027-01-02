/* Four independent rows in the SIMD lanes for the AArch64 NEON + worker path.
 * CVBS_PQ_SHARP: half-period luma comb, raw subcarrier demodulation, NTSC line
 * comb, 17-tap symmetric boxcar chroma LPF, neutral-only full-band luma detail
 * recovery, brightness-adaptive luma coring, 9-tap equaliser, dark flat-field
 * hatch filter and plateau de-ringing clamp. Sharp source samples use
 * precomputed 4-point cubic interpolation.  CVBS_PQ_AUTO / CVBS_PQ_RESCUE keep the zero-phase
 * forward/backward chroma LPF, edge-aware vertical chroma blend, detail
 * recovery, adaptive Gaussian luma LPF and edge-preserving vertical denoise.
 * Two pixel workers split a batch's width with a halo on CPU1/CPU3.
 * Clean-room MIT implementation. */
#include <arm_neon.h>

enum { CVBS_BATCH_MAX = 1024 };
#define CVBS_BATCH_ROWS 8

typedef struct {
    fm_cvbs_demod_t *grid;
    unsigned count;
    int pq_mode;
    int pq_level;
    float pq_snr_db;
    uint32_t *dst[CVBS_BATCH_ROWS];
    float blank[CVBS_BATCH_ROWS], scale[CVBS_BATCH_ROWS], bc[CVBS_BATCH_ROWS], bs[CVBS_BATCH_ROWS];
    float gain[CVBS_BATCH_ROWS], flip[CVBS_BATCH_ROWS];
    uint8_t use_chroma[CVBS_BATCH_ROWS];
    int row_y[CVBS_BATCH_ROWS];
    int parity[CVBS_BATCH_ROWS];
    uint32_t field_id[CVBS_BATCH_ROWS];
    int parallel;
    unsigned rem __attribute__((aligned(64)));
    float samples[CVBS_BATCH_ROWS][CVBS_BATCH_MAX];
} cvbs_batch;

static inline float32x4_t sample4(const float32x4_t *s, int i, float t)
{
    return vfmaq_n_f32(s[i], s[i + 1] - s[i], t);
}

/* 4-point Catmull-Rom cubic interpolation (weights precomputed per pixel in
 * fm_cvbs_demod.c) keeps the passband flat to ~4.2 MHz instead of the linear
 * interpolator's -2.5 dB droop, without changing subcarrier phase (symmetric
 * kernel). */
static inline float32x4_t sample4c(const float32x4_t *s, int i, const float *w)
{
    float32x4_t r = s[i - 1] * w[0];
    r = vfmaq_n_f32(r, s[i], w[1]);
    r = vfmaq_n_f32(r, s[i + 1], w[2]);
    r = vfmaq_n_f32(r, s[i + 2], w[3]);
    return r;
}

static inline uint32x4_t byte4(float32x4_t v)
{
    return vminq_u32(vcvtnq_u32_f32(v * 255.0f), vdupq_n_u32(255));
}

#define CVBS_SPLIT_X 360
#define CVBS_HALO_X  52
#define CVBS_NWORKERS 2

/* Per-worker scratch context (two pixel workers process left/right halves). */
typedef struct {
    float32x4_t s[CVBS_BATCH_MAX];
    float32x4_t yv[CVBS_OUT_W];
    float32x4_t ytmp[CVBS_OUT_W];
    float32x4_t csig[CVBS_OUT_W];
    float32x4_t ru[CVBS_OUT_W];
    float32x4_t rv[CVBS_OUT_W];
    float32x4_t ua[CVBS_OUT_W];
    float32x4_t va[CVBS_OUT_W];
    float32x4_t cs[CVBS_OUT_W];
    float32x4_t dgate[CVBS_OUT_W];
    uint32x4_t  rgba[CVBS_OUT_W];
    float    prev_u[CVBS_OUT_W], prev_v[CVBS_OUT_W];
    int      prev_c_row;
    uint32_t prev_c_field;
    float    prev_y[CVBS_OUT_W];
    int      prev_y_row;
    uint32_t prev_y_field;
    unsigned reset_gen;
} nb_ctx;

static nb_ctx g_nb_ctx[CVBS_NWORKERS];
static unsigned g_nb_reset_gen;
static unsigned g_nb_worker_count = 1;
static int g_nb_ctx_inited;

static void nb_ctx_init_all(void)
{
    if (g_nb_ctx_inited) return;
    for (int k = 0; k < CVBS_NWORKERS; ++k) {
        g_nb_ctx[k].prev_c_row = -9;
        g_nb_ctx[k].prev_c_field = 0;
        g_nb_ctx[k].prev_y_row = -9;
        g_nb_ctx[k].prev_y_field = 0;
        g_nb_ctx[k].reset_gen = 0;
    }
    g_nb_reset_gen = 0;
    g_nb_ctx_inited = 1;
}

static void neon_reset_vert_hist(void)
{
    __atomic_add_fetch(&g_nb_reset_gen, 1u, __ATOMIC_RELEASE);
}

static inline float32x4_t vrec_nr(float32x4_t x)
{
    float32x4_t e = vrecpeq_f32(x);
    e = e * (vdupq_n_f32(2.0f) - x * e);
    return e;
}

/* Hue- and luma-preserving Rec.601 gamut compression plus saturation ceiling:
 * if any RGB channel is outside [0,1] or the RGB spread exceeds the 1.05x
 * 75%-bar limit (1.05 * 191/255 in normalised units), scale the chroma
 * tristimulus (U,V) toward the pixel's luma so all channels stay legal and
 * saturation is bounded. Luma and hue are preserved. Pixels already legal and
 * within the ceiling skip the reciprocal work entirely. */
static inline void gamut_rgb(float32x4_t y, float32x4_t u, float32x4_t v,
                             float32x4_t *pr, float32x4_t *pg, float32x4_t *pb)
{
    const float sat_max = 1.05f * (191.0f / 255.0f); /* 1.05x 75% bar spread */
    float32x4_t r = vfmaq_n_f32(y, v, 1.140f);
    float32x4_t g = vfmsq_n_f32(vfmsq_n_f32(y, u, 0.395f), v, 0.581f);
    float32x4_t b = vfmaq_n_f32(y, u, 2.032f);
    const float32x4_t zero = vdupq_n_f32(0.0f), one = vdupq_n_f32(1.0f);
    float32x4_t hi = vmaxq_f32(vmaxq_f32(r, g), b);
    float32x4_t lo = vminq_f32(vminq_f32(r, g), b);
    float32x4_t spread = vsubq_f32(hi, lo);
    float32x4_t bad = vmaxq_f32(vsubq_f32(hi, one), vsubq_f32(zero, lo));
    bad = vmaxq_f32(bad, vsubq_f32(spread, vdupq_n_f32(sat_max)));
    if (vmaxvq_f32(bad) <= 0.0f) {
        *pr = r; *pg = g; *pb = b;
        return;
    }
    float32x4_t eps = vdupq_n_f32(1e-6f);
    float32x4_t cr = r - y, cg = g - y, cb = b - y;
    float32x4_t maxpos = vmaxq_f32(vmaxq_f32(cr, cg), vmaxq_f32(cb, zero));
    float32x4_t maxneg = vmaxq_f32(vmaxq_f32(-cr, -cg), vmaxq_f32(-cb, zero));
    maxpos = vmaxq_f32(maxpos, eps);
    maxneg = vmaxq_f32(maxneg, eps);
    float32x4_t sp = (one - y) * vrec_nr(maxpos);
    float32x4_t sn = y * vrec_nr(maxneg);
    float32x4_t ss = vdupq_n_f32(sat_max) * vrec_nr(vmaxq_f32(spread, eps));
    float32x4_t sc = vminq_f32(one, vminq_f32(vminq_f32(sp, sn), ss));
    sc = vmaxq_f32(sc, zero);
    *pr = y + cr * sc;
    *pg = y + cg * sc;
    *pb = y + cb * sc;
}

static __attribute__((noinline)) void pixel_batch(const cvbs_batch *job, nb_ctx *C,
                                                  int x0, int x1, int wx0, int wx1,
                                                  int off, int cnt)
{
    if (C->reset_gen != __atomic_load_n(&g_nb_reset_gen, __ATOMIC_ACQUIRE)) {
        C->prev_c_row = -9; C->prev_c_field = 0;
        C->prev_y_row = -9; C->prev_y_field = 0;
        C->reset_gen = g_nb_reset_gen;
    }
    fm_cvbs_demod_t *d = job->grid;
    const unsigned uc = (unsigned)cnt;
    const int pq_mode = job->pq_mode;
    const int pq_level = job->pq_level;
    const int sharp = (pq_mode == (int)CVBS_PQ_SHARP);
    const int rescue = (pq_mode == (int)CVBS_PQ_RESCUE);

    /* Transpose only the source samples this worker's pixel range reads. */
    /* Cubic stencil needs one sample left of px_ip and two right of px_in. */
    int smin = d->px_ip[x0] - 1;
    if (smin < 0) smin = 0;
    int smax = d->px_in[x1 - 1] + 3;
    if (smax > d->px_min_len) smax = d->px_min_len;
    smin &= ~3;
    smax = (smax + 3) & ~3;
    if (smax > CVBS_BATCH_MAX) smax = CVBS_BATCH_MAX;
    const float32x4_t blank = vld1q_f32(job->blank + off);
    const float32x4_t scale = vld1q_f32(job->scale + off);
    const float32x4_t blank_scaled = blank * scale;
    for (int i = smin; i < smax; i += 4) {
        float32x4_t r0 = vld1q_f32(job->samples[off + 0] + i);
        float32x4_t r1 = vld1q_f32(job->samples[off + 1] + i);
        float32x4_t r2 = vld1q_f32(job->samples[off + 2] + i);
        float32x4_t r3 = vld1q_f32(job->samples[off + 3] + i);
        float32x4x2_t t01 = vtrnq_f32(r0, r1);
        float32x4x2_t t23 = vtrnq_f32(r2, r3);
        uint64x2_t a0 = vreinterpretq_u64_f32(t01.val[0]);
        uint64x2_t b0 = vreinterpretq_u64_f32(t23.val[0]);
        uint64x2_t a1 = vreinterpretq_u64_f32(t01.val[1]);
        uint64x2_t b1 = vreinterpretq_u64_f32(t23.val[1]);
        C->s[i + 0] = vmulq_f32(vreinterpretq_f32_u64(vtrn1q_u64(a0, b0)), scale);
        C->s[i + 1] = vmulq_f32(vreinterpretq_f32_u64(vtrn1q_u64(a1, b1)), scale);
        C->s[i + 2] = vmulq_f32(vreinterpretq_f32_u64(vtrn2q_u64(a0, b0)), scale);
        C->s[i + 3] = vmulq_f32(vreinterpretq_f32_u64(vtrn2q_u64(a1, b1)), scale);
    }

    const float32x4_t bc = vld1q_f32(job->bc + off);
    const float32x4_t bs = vld1q_f32(job->bs + off);
    const float32x4_t gain = vld1q_f32(job->gain + off);
    const float32x4_t flip = vld1q_f32(job->flip + off);
    const float32x4_t bs_f = -bs * flip;
    const float32x4_t bc_f = bc * flip;
    const float32x4_t zero = vdupq_n_f32(0.0f);

    const float uc_f[4] = {
        job->use_chroma[off+0] ? 1.0f : 0.0f,
        job->use_chroma[off+1] ? 1.0f : 0.0f,
        job->use_chroma[off+2] ? 1.0f : 0.0f,
        job->use_chroma[off+3] ? 1.0f : 0.0f
    };
    const float32x4_t uc_mask = vld1q_f32(uc_f);
    const float32x4_t eff_gain = gain * uc_mask;
    const float32x4_t bs_g = bs * eff_gain;
    const float32x4_t bc_g = bc * eff_gain;
    const float32x4_t bs_g_f = -bs_g * flip;
    const float32x4_t bc_g_f = bc_g * flip;

    if (sharp) {
        const int pal = (d->detected_std == CVBS_STD_PAL) ||
                        (d->force_std == CVBS_STD_PAL);
        /* 1. Horizontal half-period comb + raw subcarrier demodulation.
         * 2. NTSC line comb: average raw demodulated chroma with the previous
         * line.  The common consecutive-row paths are fused with step 1 so
         * csig/rv never round-trip through memory between the two passes. */
        int consecutive = cnt == 4;
        for (unsigned k = 1; k < cnt; ++k)
            if (job->row_y[off+k] != job->row_y[off] + (int)k ||
                job->field_id[off+k] != job->field_id[off])
                consecutive = 0;
        if (consecutive) {
            if (!pal) {
                const int first_follows =
                    job->row_y[off] == C->prev_c_row + 1 &&
                    job->field_id[off] == C->prev_c_field;
                float32x4_t mask = vdupq_n_f32(1.0f);
                if (!first_follows) mask = vsetq_lane_f32(0.0f, mask, 0);
                const float32x4_t halfmask = mask * 0.5f;
                for (int x = x0; x < x1; ++x) {
                    float32x4_t c = sample4c(C->s, d->px_idx[x], d->px_wc[x]);
                    float32x4_t a = sample4(C->s, d->px_ip[x], d->px_fpf[x]);
                    float32x4_t b = sample4(C->s, d->px_in[x], d->px_fnf[x]);
                    float32x4_t y_raw = 0.5f * c + 0.25f * (a + b);
                    float32x4_t cs = c - y_raw;
                    float32x4_t y = y_raw - blank_scaled;
                    float32x4_t ru = vfmaq_n_f32(bs_g * d->lo_sin[x], bc_g, d->lo_cos[x]);
                    float32x4_t rv = vfmaq_n_f32(bs_g_f * d->lo_cos[x], bc_g_f, d->lo_sin[x]);
                    float32x4_t cu = cs * ru;
                    float32x4_t cv = vfmsq_f32(zero, cs, rv);
                    C->yv[x] = y;
                    C->ru[x] = cs;
                    C->cs[x] = ru;
                    C->ua[x] = rv;
                    float32x4_t prev_u = vextq_f32(vdupq_n_f32(C->prev_u[x]), cu, 3);
                    float32x4_t prev_v = vextq_f32(vdupq_n_f32(C->prev_v[x]), cv, 3);
                    C->prev_u[x] = vgetq_lane_f32(cu, 3);
                    C->prev_v[x] = vgetq_lane_f32(cv, 3);
                    C->csig[x] = vfmaq_f32(cu, vsubq_f32(prev_u, cu), halfmask);
                    C->rv[x] = vfmaq_f32(cv, vsubq_f32(prev_v, cv), halfmask);
                }
            } else {
                for (int x = x0; x < x1; ++x) {
                    float32x4_t c = sample4c(C->s, d->px_idx[x], d->px_wc[x]);
                    float32x4_t a = sample4(C->s, d->px_ip[x], d->px_fpf[x]);
                    float32x4_t b = sample4(C->s, d->px_in[x], d->px_fnf[x]);
                    float32x4_t y_raw = 0.5f * c + 0.25f * (a + b);
                    float32x4_t cs = c - y_raw;
                    float32x4_t y = y_raw - blank_scaled;
                    float32x4_t ru = vfmaq_n_f32(bs_g * d->lo_sin[x], bc_g, d->lo_cos[x]);
                    float32x4_t rv = vfmaq_n_f32(bs_g_f * d->lo_cos[x], bc_g_f, d->lo_sin[x]);
                    float32x4_t cu = cs * ru;
                    float32x4_t cv = vfmsq_f32(zero, cs, rv);
                    C->yv[x] = y;
                    C->ru[x] = cs;
                    C->cs[x] = ru;
                    C->ua[x] = rv;
                    C->csig[x] = cu;
                    C->rv[x] = cv;
                    C->prev_u[x] = vgetq_lane_f32(cu, 3);
                    C->prev_v[x] = vgetq_lane_f32(cv, 3);
                }
            }
            C->prev_c_row = job->row_y[off + 3];
            C->prev_c_field = job->field_id[off + 3];
        } else {
            for (int x = x0; x < x1; ++x) {
                float32x4_t c = sample4c(C->s, d->px_idx[x], d->px_wc[x]);
                float32x4_t a = sample4(C->s, d->px_ip[x], d->px_fpf[x]);
                float32x4_t b = sample4(C->s, d->px_in[x], d->px_fnf[x]);
                float32x4_t y_raw = 0.5f * c + 0.25f * (a + b);
                float32x4_t cs = c - y_raw;
                float32x4_t y = y_raw - blank_scaled;
                float32x4_t ru = vfmaq_n_f32(bs_g * d->lo_sin[x], bc_g, d->lo_cos[x]);
                float32x4_t rv = vfmaq_n_f32(bs_g_f * d->lo_cos[x], bc_g_f, d->lo_sin[x]);
                float32x4_t chroma = cs;
                C->yv[x] = y;
                C->ru[x] = cs;
                C->cs[x] = ru;
                C->ua[x] = rv;
                C->csig[x] = chroma * ru;
                C->rv[x] = -(chroma * rv);
            }
            float *ua_f = (float *)C->csig;
            float *va_f = (float *)C->rv;
            for (unsigned k = 0; k < cnt; ++k) {
                const int follows = (job->row_y[off+k] == C->prev_c_row + 1 &&
                                     job->field_id[off+k] == C->prev_c_field);
                for (int x = x0; x < x1; ++x) {
                    float cu = ua_f[x * 4 + k], cv = va_f[x * 4 + k];
                    if (!pal && 1 && follows) {
                        ua_f[x * 4 + k] = 0.5f * (cu + C->prev_u[x]);
                        va_f[x * 4 + k] = 0.5f * (cv + C->prev_v[x]);
                    }
                    C->prev_u[x] = cu;
                    C->prev_v[x] = cv;
                }
                C->prev_c_row = job->row_y[off+k];
                C->prev_c_field = job->field_id[off+k];
            }
        }
        {
#pragma clang fp reassociate(off)
            /* Detail-recovery gate from the pre-suppression 17-tap chroma
             * low-pass magnitude. */
            const float dlo = 0.02f * 0.02f, dhi = 0.08f * 0.08f;
            const float dinv = 1.0f / (dhi - dlo);
            const float dk1 = (1.0f / 17.0f) * (1.0f / 17.0f) * dinv;
            const float dk0 = -dlo * dinv;
            const float32x4_t vdk1 = vdupq_n_f32(dk1), vdk0 = vdupq_n_f32(dk0);
            const float32x4_t vone_dg = vdupq_n_f32(1.0f);
            float32x4_t su = zero, sv = zero;
            for (int k = -8; k <= 8; ++k) {
                int xi = x0 + k;
                if (xi < x0) xi = x0;
                if (xi >= x1) xi = x1 - 1;
                su += C->csig[xi];
                sv += C->rv[xi];
            }
            #define DG_PUT(X) do { \
                float32x4_t m2_ = vfmaq_f32(su * su, sv, sv); \
                float32x4_t cw_ = vmaxq_f32(vminq_f32(vfmaq_f32(vdk0, m2_, vdk1), vone_dg), zero); \
                C->dgate[X] = cw_ * cw_ * vfmsq_f32(vdupq_n_f32(3.0f), cw_, vdupq_n_f32(2.0f)); \
            } while (0)
            DG_PUT(x0);
            int x = x0 + 1;
            int b = (x1 < x0 + 9) ? x1 : x0 + 9;
            for (; x < b; ++x) {
                int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                su += C->csig[ai] - C->csig[x0];
                sv += C->rv[ai] - C->rv[x0];
                DG_PUT(x);
            }
            int c = x1 - 8;
            if (c < x) c = x;
            for (; x + 4 <= c; x += 4) {
                float32x4x2_t a01 = vld1q_f32_x2((const float *)(C->csig + x + 8));
                float32x4x2_t a23 = vld1q_f32_x2((const float *)(C->csig + x + 10));
                float32x4x2_t r01 = vld1q_f32_x2((const float *)(C->csig + x - 9));
                float32x4x2_t r23 = vld1q_f32_x2((const float *)(C->csig + x - 7));
                float32x4x2_t va01 = vld1q_f32_x2((const float *)(C->rv + x + 8));
                float32x4x2_t va23 = vld1q_f32_x2((const float *)(C->rv + x + 10));
                float32x4x2_t vr01 = vld1q_f32_x2((const float *)(C->rv + x - 9));
                float32x4x2_t vr23 = vld1q_f32_x2((const float *)(C->rv + x - 7));
                su += a01.val[0] - r01.val[0]; sv += va01.val[0] - vr01.val[0]; DG_PUT(x);
                su += a01.val[1] - r01.val[1]; sv += va01.val[1] - vr01.val[1]; DG_PUT(x + 1);
                su += a23.val[0] - r23.val[0]; sv += va23.val[0] - vr23.val[0]; DG_PUT(x + 2);
                su += a23.val[1] - r23.val[1]; sv += va23.val[1] - vr23.val[1]; DG_PUT(x + 3);
            }
            for (; x < c; ++x) {
                su += C->csig[x + 8] - C->csig[x - 9];
                sv += C->rv[x + 8] - C->rv[x - 9];
                DG_PUT(x);
            }
            for (; x < x1; ++x) {
                int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                int ri = x - 9; if (ri < x0) ri = x0;
                su += C->csig[ai] - C->csig[ri];
                sv += C->rv[ai] - C->rv[ri];
                DG_PUT(x);
            }
            #undef DG_PUT
        }
        {
            /* Horizontal luma-edge cross-colour suppression on raw chroma,
             * before the low-pass can spread the fringe.  Where horizontally
             * smoothed luma changes sharply, blend raw chroma toward 5-tap
             * averaged raw colours 16 pixels either side (neutral across grey
             * edges, average colour across colour edges).  Replacement samples
             * that land on another luma edge or have low chroma magnitude are
             * faded to neutral. */
            const float32x4_t vone_xc = vdupq_n_f32(1.0f);
            const float32x4_t vlo_xc = vdupq_n_f32(0.020f);
            const float32x4_t vinv_xc = vdupq_n_f32(1.0f / 0.060f);
            {
                int x = x0;
                const int edge1 = x0 > 2 ? x0 : 2;
                const int stop1 = edge1 < x1 ? edge1 : x1;
                for (; x < stop1; ++x) {
                    if (((x - x0) & 1) != 0) continue;
                    int xm2 = x > 1 ? x - 2 : 0, xm1 = x > 0 ? x - 1 : 0;
                    int xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
                    int xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
                    C->ytmp[x] = C->yv[xm2] + C->yv[xm1] + C->yv[x] + C->yv[xp1] + C->yv[xp2];
                }
                int slide_end = x1 < CVBS_OUT_W - 2 ? x1 : CVBS_OUT_W - 2;
                if (x + 10 < slide_end) {
                    float32x4_t v0 = C->yv[x - 2], v1 = C->yv[x - 1];
                    float32x4_t v2 = C->yv[x], v3 = C->yv[x + 1], v4 = C->yv[x + 2];
                    for (; x + 10 < slide_end; x += 10) {
                        C->ytmp[x] = v0 + v1 + v2 + v3 + v4;
                        v0 = C->yv[x + 3]; v1 = C->yv[x + 4];
                        C->ytmp[x + 2] = v2 + v3 + v4 + v0 + v1;
                        v2 = C->yv[x + 5]; v3 = C->yv[x + 6];
                        C->ytmp[x + 4] = v4 + v0 + v1 + v2 + v3;
                        v4 = C->yv[x + 7]; v0 = C->yv[x + 8];
                        C->ytmp[x + 6] = v1 + v2 + v3 + v4 + v0;
                        v1 = C->yv[x + 9]; v2 = C->yv[x + 10];
                        C->ytmp[x + 8] = v3 + v4 + v0 + v1 + v2;
                        v3 = C->yv[x + 11]; v4 = C->yv[x + 12];
                    }
                }
                if (x < slide_end) {
                    float32x4_t ym2 = C->yv[x - 2], ym1 = C->yv[x - 1];
                    float32x4_t y0 = C->yv[x], yp1 = C->yv[x + 1], yp2 = C->yv[x + 2];
                    for (; x < slide_end; x += 2) {
                        C->ytmp[x] = ym2 + ym1 + y0 + yp1 + yp2;
                        if (x + 2 < slide_end) {
                            ym2 = y0; ym1 = yp1; y0 = yp2;
                            yp1 = C->yv[x + 3]; yp2 = C->yv[x + 4];
                        }
                    }
                }
                for (; x < x1; ++x) {
                    if (((x - x0) & 1) != 0) continue;
                    int xm2 = x > 1 ? x - 2 : 0, xm1 = x > 0 ? x - 1 : 0;
                    int xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
                    int xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
                    C->ytmp[x] = C->yv[xm2] + C->yv[xm1] + C->yv[x] + C->yv[xp1] + C->yv[xp2];
                }
            }
            /* 5-tap average of raw chroma every 8 pixels (cancels the ~1.7 px
             * demodulation ripple).  avg_u/avg_v use the first 160 lanes of
             * C->rgba, which is not needed until the dark boxcar pass. */
            const int navg = CVBS_OUT_W / 8;
            float32x4_t *avg_u = (float32x4_t *)(void *)C->rgba;
            float32x4_t *avg_v = avg_u + navg;
            const float32x4_t inv5 = vdupq_n_f32(0.2f);
            const float tlo = 0.045f * 0.045f, thi = 0.120f * 0.120f;
            const float32x4_t vtlo = vdupq_n_f32(tlo);
            const float32x4_t vtinv = vdupq_n_f32(1.0f / (thi - tlo));
            const int xlast = x0 + (((x1 - 1 - x0) & ~1));
            int il0 = ((x0 >= 16 ? x0 - 16 : 0) + 4) >> 3;
            if (il0 >= navg) il0 = navg - 1;
            int ir0 = ((xlast + 16 < CVBS_OUT_W ? xlast + 16 : CVBS_OUT_W - 1) + 4) >> 3;
            if (ir0 >= navg) ir0 = navg - 1;
            {
            const int i_in0_base = (x0 + 9) >> 3;
            int i_in0 = i_in0_base < 1 ? 1 : i_in0_base;
            if (i_in0 < il0) i_in0 = il0;
            int i_in1 = x1 >= 3 ? ((x1 - 3) >> 3) : -1;
            if (i_in1 > ir0) i_in1 = ir0;
            int i = il0;
            for (; i < i_in0 && i <= ir0; ++i) {
                const int xc = i * 8;
                if (xc - 2 < x0 || xc + 2 >= x1) {
                    avg_u[i] = zero;
                    avg_v[i] = zero;
                    continue;
                }
                float32x4_t su, sv;
                if (i == 0) {
                    su = C->csig[0] * 3.0f + C->csig[1] + C->csig[2];
                    sv = C->rv[0] * 3.0f + C->rv[1] + C->rv[2];
                } else {
                    su = C->csig[xc - 2] + C->csig[xc - 1] + C->csig[xc] +
                         C->csig[xc + 1] + C->csig[xc + 2];
                    sv = C->rv[xc - 2] + C->rv[xc - 1] + C->rv[xc] +
                         C->rv[xc + 1] + C->rv[xc + 2];
                }
                su *= inv5;
                sv *= inv5;
                float32x4_t tm2 = vfmaq_f32(su * su, sv, sv);
                float32x4_t tc = vmaxq_f32(vminq_f32((tm2 - vtlo) * vtinv, vone_xc), zero);
                tc = tc * tc * vfmsq_f32(vdupq_n_f32(3.0f), tc, vdupq_n_f32(2.0f));
                const int xa = xc >= 2 ? xc - 2 : 0;
                const int xb = xc + 2 < CVBS_OUT_W ? xc + 2 : CVBS_OUT_W - 1;
                float32x4_t lg = vabsq_f32(C->yv[xb] - C->yv[xa]);
                float32x4_t cw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.10f) - lg) *
                                                      vdupq_n_f32(1.0f / 0.06f), vone_xc), zero);
                tc *= cw * cw * vfmsq_f32(vdupq_n_f32(3.0f), cw, vdupq_n_f32(2.0f));
                avg_u[i] = su * tc;
                avg_v[i] = sv * tc;
            }
            for (; i <= i_in1; ++i) {
                const int xc = i * 8;
                float32x4_t su = C->csig[xc - 2] + C->csig[xc - 1] + C->csig[xc] +
                                 C->csig[xc + 1] + C->csig[xc + 2];
                float32x4_t sv = C->rv[xc - 2] + C->rv[xc - 1] + C->rv[xc] +
                                 C->rv[xc + 1] + C->rv[xc + 2];
                su *= inv5;
                sv *= inv5;
                float32x4_t tm2 = vfmaq_f32(su * su, sv, sv);
                float32x4_t tc = vmaxq_f32(vminq_f32((tm2 - vtlo) * vtinv, vone_xc), zero);
                tc = tc * tc * vfmsq_f32(vdupq_n_f32(3.0f), tc, vdupq_n_f32(2.0f));
                float32x4_t lg = vabsq_f32(C->yv[xc + 2] - C->yv[xc - 2]);
                float32x4_t cw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.10f) - lg) *
                                                      vdupq_n_f32(1.0f / 0.06f), vone_xc), zero);
                tc *= cw * cw * vfmsq_f32(vdupq_n_f32(3.0f), cw, vdupq_n_f32(2.0f));
                avg_u[i] = su * tc;
                avg_v[i] = sv * tc;
            }
            for (; i <= ir0; ++i) {
                const int xc = i * 8;
                if (xc - 2 < x0 || xc + 2 >= x1) {
                    avg_u[i] = zero;
                    avg_v[i] = zero;
                    continue;
                }
                float32x4_t su, sv;
                if (i == 0) {
                    su = C->csig[0] * 3.0f + C->csig[1] + C->csig[2];
                    sv = C->rv[0] * 3.0f + C->rv[1] + C->rv[2];
                } else {
                    su = C->csig[xc - 2] + C->csig[xc - 1] + C->csig[xc] +
                         C->csig[xc + 1] + C->csig[xc + 2];
                    sv = C->rv[xc - 2] + C->rv[xc - 1] + C->rv[xc] +
                         C->rv[xc + 1] + C->rv[xc + 2];
                }
                su *= inv5;
                sv *= inv5;
                float32x4_t tm2 = vfmaq_f32(su * su, sv, sv);
                float32x4_t tc = vmaxq_f32(vminq_f32((tm2 - vtlo) * vtinv, vone_xc), zero);
                tc = tc * tc * vfmsq_f32(vdupq_n_f32(3.0f), tc, vdupq_n_f32(2.0f));
                const int xa = xc >= 2 ? xc - 2 : 0;
                const int xb = xc + 2 < CVBS_OUT_W ? xc + 2 : CVBS_OUT_W - 1;
                float32x4_t lg = vabsq_f32(C->yv[xb] - C->yv[xa]);
                float32x4_t cw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.10f) - lg) *
                                                      vdupq_n_f32(1.0f / 0.06f), vone_xc), zero);
                tc *= cw * cw * vfmsq_f32(vdupq_n_f32(3.0f), cw, vdupq_n_f32(2.0f));
                avg_u[i] = su * tc;
                avg_v[i] = sv * tc;
            }
            }
            int x = x0;
            const int l_end = x0 < 16 ? (16 < x1 ? 16 : x1) : x0;
            for (; x + 1 < l_end; x += 2) {
                const int xl = x >= 8 ? x - 8 : 0;
                const int xr = x + 8 < CVBS_OUT_W ? x + 8 : CVBS_OUT_W - 2;
                float32x4_t e = vabsq_f32(C->ytmp[xr] - C->ytmp[xl]) * vdupq_n_f32(0.2f);
                if (vmaxvq_f32(e) <= 0.020f) continue;
                float32x4_t w = vmaxq_f32(vminq_f32((e - vlo_xc) * vinv_xc, vone_xc), zero);
                w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f));
                const int xl16 = x >= 16 ? x - 16 : 0;
                const int xr16 = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                int il = (xl16 + 4) >> 3, ir = (xr16 + 4) >> 3;
                if (il >= navg) il = navg - 1;
                if (ir >= navg) ir = navg - 1;
                float32x4_t lu = 0.5f * (avg_u[il] + avg_u[ir]);
                float32x4_t lv = 0.5f * (avg_v[il] + avg_v[ir]);
                float32x4_t tm2 = vfmaq_f32(lu * lu, lv, lv);
                float32x4_t nw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.0196f) - tm2) *
                                                      vdupq_n_f32(1.0f / 0.0132f), vone_xc), zero);
                nw = nw * nw * vfmsq_f32(vdupq_n_f32(3.0f), nw, vdupq_n_f32(2.0f));
                w = w * nw;
                float32x4_t u0 = C->csig[x], v0 = C->rv[x];
                C->csig[x] = u0 + w * (lu - u0);
                C->rv[x] = v0 + w * (lv - v0);
                float32x4_t u1 = C->csig[x + 1], v1 = C->rv[x + 1];
                C->csig[x + 1] = u1 + w * (lu - u1);
                C->rv[x + 1] = v1 + w * (lv - v1);
                        }
            /* Interior: index clamps are inactive and neighbour offsets are
             * constant, removing per-pair scalar range checks. */
            for (; x + 1 < x1 && x <= 618; x += 2) {
                float32x4_t e = vabsq_f32(C->ytmp[x + 8] - C->ytmp[x - 8]) * vdupq_n_f32(0.2f);
                if (vmaxvq_f32(e) <= 0.020f) continue;
                float32x4_t w = vmaxq_f32(vminq_f32((e - vlo_xc) * vinv_xc, vone_xc), zero);
                w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f));
                const int il = (x - 12) >> 3;
                const int ir = (x + 20) >> 3;
                float32x4_t lu = 0.5f * (avg_u[il] + avg_u[ir]);
                float32x4_t lv = 0.5f * (avg_v[il] + avg_v[ir]);
                float32x4_t tm2 = vfmaq_f32(lu * lu, lv, lv);
                float32x4_t nw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.0196f) - tm2) *
                                                      vdupq_n_f32(1.0f / 0.0132f), vone_xc), zero);
                nw = nw * nw * vfmsq_f32(vdupq_n_f32(3.0f), nw, vdupq_n_f32(2.0f));
                w = w * nw;
                float32x4_t u0 = C->csig[x], v0 = C->rv[x];
                C->csig[x] = u0 + w * (lu - u0);
                C->rv[x] = v0 + w * (lv - v0);
                float32x4_t u1 = C->csig[x + 1], v1 = C->rv[x + 1];
                C->csig[x + 1] = u1 + w * (lu - u1);
                C->rv[x + 1] = v1 + w * (lv - v1);
            }
            for (; x + 1 < x1; x += 2) {
                const int xl = x >= 8 ? x - 8 : 0;
                const int xr = x + 8 < CVBS_OUT_W ? x + 8 : CVBS_OUT_W - 2;
                float32x4_t e = vabsq_f32(C->ytmp[xr] - C->ytmp[xl]) * vdupq_n_f32(0.2f);
                if (vmaxvq_f32(e) <= 0.020f) continue;
                float32x4_t w = vmaxq_f32(vminq_f32((e - vlo_xc) * vinv_xc, vone_xc), zero);
                w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f));
                const int xl16 = x >= 16 ? x - 16 : 0;
                const int xr16 = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                int il = (xl16 + 4) >> 3, ir = (xr16 + 4) >> 3;
                if (il >= navg) il = navg - 1;
                if (ir >= navg) ir = navg - 1;
                float32x4_t lu = 0.5f * (avg_u[il] + avg_u[ir]);
                float32x4_t lv = 0.5f * (avg_v[il] + avg_v[ir]);
                float32x4_t tm2 = vfmaq_f32(lu * lu, lv, lv);
                float32x4_t nw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.0196f) - tm2) *
                                                      vdupq_n_f32(1.0f / 0.0132f), vone_xc), zero);
                nw = nw * nw * vfmsq_f32(vdupq_n_f32(3.0f), nw, vdupq_n_f32(2.0f));
                w = w * nw;
                float32x4_t u0 = C->csig[x], v0 = C->rv[x];
                C->csig[x] = u0 + w * (lu - u0);
                C->rv[x] = v0 + w * (lv - v0);
                float32x4_t u1 = C->csig[x + 1], v1 = C->rv[x + 1];
                C->csig[x + 1] = u1 + w * (lu - u1);
                C->rv[x + 1] = v1 + w * (lv - v1);
                        }
            if (x < x1) {
                const int xl = x >= 8 ? x - 8 : 0;
                const int xr = x + 8 < CVBS_OUT_W ? x + 8 : CVBS_OUT_W - 2;
                float32x4_t e = vabsq_f32(C->ytmp[xr] - C->ytmp[xl]) * vdupq_n_f32(0.2f);
                if (vmaxvq_f32(e) > 0.020f) {
                    float32x4_t w = vmaxq_f32(vminq_f32((e - vlo_xc) * vinv_xc, vone_xc), zero);
                    w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f));
                    const int xl16 = x >= 16 ? x - 16 : 0;
                    const int xr16 = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                    int il = (xl16 + 4) >> 3, ir = (xr16 + 4) >> 3;
                    if (il >= navg) il = navg - 1;
                    if (ir >= navg) ir = navg - 1;
                    float32x4_t lu = 0.5f * (avg_u[il] + avg_u[ir]);
                    float32x4_t lv = 0.5f * (avg_v[il] + avg_v[ir]);
                    float32x4_t tm2 = vfmaq_f32(lu * lu, lv, lv);
                    float32x4_t nw = vmaxq_f32(vminq_f32((vdupq_n_f32(0.0196f) - tm2) *
                                                          vdupq_n_f32(1.0f / 0.0132f), vone_xc), zero);
                    nw = nw * nw * vfmsq_f32(vdupq_n_f32(3.0f), nw, vdupq_n_f32(2.0f));
                    w = w * nw;
                    float32x4_t u0 = C->csig[x], v0 = C->rv[x];
                    C->csig[x] = u0 + w * (lu - u0);
                    C->rv[x] = v0 + w * (lv - v0);
                }
            }
        }
        {
            const float32x4_t vone = vdupq_n_f32(1.0f);
            float32x4_t *ua_arr = &C->s[0];
            {
#pragma clang fp reassociate(off)
                /* 17-tap symmetric boxcar chroma LPF (~0.72 MHz first null), running sum. */
                float32x4_t su = zero, sv = zero;
                for (int k = -8; k <= 8; ++k) {
                    int xi = x0 + k;
                    if (xi < x0) xi = x0;
                    if (xi >= x1) xi = x1 - 1;
                    su += C->csig[xi];
                    sv += C->rv[xi];
                }
                const float inv17 = 1.0f / 17.0f;
                ua_arr[x0] = su * inv17;
                C->va[x0] = sv * inv17;
                int x = x0 + 1;
                int b = (x1 < x0 + 9) ? x1 : x0 + 9;
                for (; x < b; ++x) {
                    int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                    su += C->csig[ai] - C->csig[x0];
                    sv += C->rv[ai] - C->rv[x0];
                    ua_arr[x] = su * inv17;
                    C->va[x] = sv * inv17;
                }
                int c = x1 - 8;
                if (c < x) c = x;
                for (; x + 4 <= c; x += 4) {
                    float32x4x2_t a01 = vld1q_f32_x2((const float *)(C->csig + x + 8));
                    float32x4x2_t a23 = vld1q_f32_x2((const float *)(C->csig + x + 10));
                    float32x4x2_t r01 = vld1q_f32_x2((const float *)(C->csig + x - 9));
                    float32x4x2_t r23 = vld1q_f32_x2((const float *)(C->csig + x - 7));
                    float32x4x2_t va01 = vld1q_f32_x2((const float *)(C->rv + x + 8));
                    float32x4x2_t va23 = vld1q_f32_x2((const float *)(C->rv + x + 10));
                    float32x4x2_t vr01 = vld1q_f32_x2((const float *)(C->rv + x - 9));
                    float32x4x2_t vr23 = vld1q_f32_x2((const float *)(C->rv + x - 7));
                    su += a01.val[0] - r01.val[0]; sv += va01.val[0] - vr01.val[0]; ua_arr[x] = su * inv17; C->va[x] = sv * inv17;
                    su += a01.val[1] - r01.val[1]; sv += va01.val[1] - vr01.val[1]; ua_arr[x + 1] = su * inv17; C->va[x + 1] = sv * inv17;
                    su += a23.val[0] - r23.val[0]; sv += va23.val[0] - vr23.val[0]; ua_arr[x + 2] = su * inv17; C->va[x + 2] = sv * inv17;
                    su += a23.val[1] - r23.val[1]; sv += va23.val[1] - vr23.val[1]; ua_arr[x + 3] = su * inv17; C->va[x + 3] = sv * inv17;
                }
                for (; x < c; ++x) {
                    su += C->csig[x + 8] - C->csig[x - 9];
                    sv += C->rv[x + 8] - C->rv[x - 9];
                    ua_arr[x] = su * inv17;
                    C->va[x] = sv * inv17;
                }
                for (; x < x1; ++x) {
                    int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                    int ri = x - 9; if (ri < x0) ri = x0;
                    su += C->csig[ai] - C->csig[ri];
                    sv += C->rv[ai] - C->rv[ri];
                    ua_arr[x] = su * inv17;
                    C->va[x] = sv * inv17;
                }
            }
            {
                /* Reconstruct sharp chroma transitions from the clean plateaus
                 * either side of a strong colour edge, guided by the filtered
                 * chroma ramp; flat fields keep the 17-tap low-pass result.
                 * Fold the luma detail recovery into the same pass. */
                const float32x4_t vk = vdupq_n_f32(5.0f);
                const float32x4_t vhalf = vdupq_n_f32(0.5f);
                const float32x4_t vlo = vdupq_n_f32(0.03f);
                const float32x4_t vinv = vdupq_n_f32(1.0f / 0.04f);
                float inv2[4];
                for (unsigned k = 0; k < 4; ++k)
                    inv2[k] = (job->use_chroma[off+k] && job->gain[off+k] > 0.25f)
                                  ? (2.0f / (job->gain[off+k] * job->gain[off+k])) : 0.0f;
                const float32x4_t inv2_v = vld1q_f32(inv2);
                #define RECON_PUT(X, XM, XP) do { \
                    float32x4_t lu = ua_arr[XM], lv = C->va[XM]; \
                    float32x4_t ru = ua_arr[XP], rv = C->va[XP]; \
                    float32x4_t du = ru - lu, dv = rv - lv; \
                    float32x4_t m = vmaxq_f32(vabsq_f32(du), vabsq_f32(dv)); \
                    float32x4_t u = ua_arr[X], v = C->va[X]; \
                    if (vmaxvq_f32(m) > 0.03f) { \
                        float32x4_t w = vmaxq_f32(vminq_f32((m - vlo) * vinv, vone), zero); \
                        w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f)); \
                        float32x4_t m2 = vfmaq_f32(du * du, dv, dv); \
                        m2 = vmaxq_f32(m2, vdupq_n_f32(1e-8f)); \
                        float32x4_t cu = vfmsq_f32(vsubq_f32(u, lu), vhalf, du); \
                        float32x4_t cv = vfmsq_f32(vsubq_f32(v, lv), vhalf, dv); \
                        float32x4_t rcp = vrecpeq_f32(m2); \
                        rcp = vmulq_f32(rcp, vrecpsq_f32(m2, rcp)); \
                        rcp = vmulq_f32(rcp, vrecpsq_f32(m2, rcp)); \
                        float32x4_t s = vmulq_f32(vfmaq_f32(cu * du, cv, dv), rcp); \
                        float32x4_t t = vmaxq_f32(vminq_f32(vhalf + s * vk, vone), zero); \
                        float32x4_t nu = lu + t * du; \
                        float32x4_t nv = lv + t * dv; \
                        u = u + w * (nu - u); \
                        v = v + w * (nv - v); \
                    } \
                    C->csig[X] = u; \
                    C->rv[X] = v; \
                    float32x4_t ru_lo = C->cs[X]; \
                    float32x4_t rv_lo = C->ua[X]; \
                    float32x4_t crem = inv2_v * (u * ru_lo - v * rv_lo); \
                    float32x4_t cs = C->ru[X]; \
                    float32x4_t lo = vminq_f32(cs, zero); \
                    float32x4_t hi = vmaxq_f32(cs, zero); \
                    float32x4_t delta = vminq_f32(vmaxq_f32(cs - crem, lo), hi); \
                    /* Keep full-band luma detail only in neutral areas; saturated \
                     * colour areas use the half-period comb luma (no chroma leak). \
                     * The gate comes from the pre-suppression low-pass chroma. */ \
                    float32x4_t ny = C->yv[X] + delta * (vone - C->dgate[X]); \
                    C->ytmp[X] = ny; \
                } while (0)
                int x = x0;
                const int rec_xa = x0 < 17 ? 17 : x0;
                const int rec_xb = x1 > CVBS_OUT_W - 16 ? CVBS_OUT_W - 16 : x1;
                const int rec_pre = rec_xa < x1 ? rec_xa : x1;
                for (; x < rec_pre; ++x) {
                    int xm = x > 16 ? x - 16 : 0;
                    int xp = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                    RECON_PUT(x, xm, xp);
                }
                if (x < rec_xb) {
                    for (; x < rec_xb; ++x) RECON_PUT(x, x - 16, x + 16);
                }
                for (; x < x1; ++x) {
                    int xm = x > 16 ? x - 16 : 0;
                    int xp = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                    RECON_PUT(x, xm, xp);
                }
                #undef RECON_PUT
            }
            {
                /* Clamp isolated dark luma impulses (raw phase glitches at
                 * dark steps) to the neighbouring sample interval; gated to
                 * dark regions so neutral high-frequency detail is kept. */
                const float32x4_t vthr = vdupq_n_f32(36.0f / 255.0f);
                const float32x4_t vcut2 = vdupq_n_f32(200.0f / 255.0f);
                #define DCLAMP_PUT(X, DM16, LL, RR, YY) do { \
                    float32x4_t dm = (DM16); \
                    uint32x4_t dark = vcltq_f32(dm, vcut2); \
                    float32x4_t lo = vminq_f32(LL, RR), hi = vmaxq_f32(LL, RR); \
                    float32x4_t ex = vmaxq_f32(vsubq_f32(YY, hi), vsubq_f32(lo, YY)); \
                    uint32x4_t m = vandq_u32(vcgtq_f32(ex, vthr), dark); \
                    float32x4_t cl = vminq_f32(vmaxq_f32(YY, lo), hi); \
                    C->yv[X] = vbslq_f32(m, cl, YY); \
                } while (0)
                int x = x0;
                const int dc_ie0 = (x0 + 1 > 17) ? x0 + 1 : 17;
                const int dc_ie1 = (x1 - 1 < CVBS_OUT_W - 16) ? x1 - 1 : CVBS_OUT_W - 16;
                const int dc_pre = dc_ie0 < x1 ? dc_ie0 : x1;
                for (; x < dc_pre; ++x) {
                    const int xm16 = x > 16 ? x - 16 : 0;
                    const int xp16 = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                    const int xm = x > x0 ? x - 1 : x0;
                    const int xp = x < x1 - 1 ? x + 1 : x1 - 1;
                    DCLAMP_PUT(x, C->ytmp[xm16] + C->ytmp[xp16],
                               C->ytmp[xm], C->ytmp[xp], C->ytmp[x]);
                }
                if (dc_ie1 > dc_pre) {
                    float32x4_t l = C->ytmp[x - 1], y = C->ytmp[x], r = C->ytmp[x + 1];
                    for (; x < dc_ie1; ++x) {
                        DCLAMP_PUT(x, C->ytmp[x - 16] + C->ytmp[x + 16], l, r, y);
                        l = y; y = r;
                        if (x + 1 < dc_ie1) r = C->ytmp[x + 2];
                    }
                }
                for (; x < x1; ++x) {
                    const int xm16 = x > 16 ? x - 16 : 0;
                    const int xp16 = x + 16 < CVBS_OUT_W ? x + 16 : CVBS_OUT_W - 1;
                    const int xm = x > x0 ? x - 1 : x0;
                    const int xp = x < x1 - 1 ? x + 1 : x1 - 1;
                    DCLAMP_PUT(x, C->ytmp[xm16] + C->ytmp[xp16],
                               C->ytmp[xm], C->ytmp[xp], C->ytmp[x]);
                }
                #undef DCLAMP_PUT
            }
            {
                const float clo_d = 6 / 255.0f;
                const float chi_d = 18 / 255.0f;
                const float32x4_t vclo_d = vdupq_n_f32(clo_d);
                const float32x4_t vcinv_d = vdupq_n_f32(1.0f / (chi_d - clo_d));
                /* Mid/bright neutral fields (>= ~96 codes) use the smaller
                 * 4..12 code coring deadzone so low-amplitude high-frequency
                 * luma (4.2 MHz multiburst around 50% luma) is not split across
                 * the deadzone discontinuity; dark steps keep 6..18 codes. */
                const float clo_b = 4 / 255.0f;
                const float chi_b = 12 / 255.0f;
                const float32x4_t vclo_b = vdupq_n_f32(clo_b);
                const float32x4_t vcinv_b = vdupq_n_f32(1.0f / (chi_b - clo_b));
                const float32x4_t vcut_c = vdupq_n_f32(0.375f);
                const float c_1_16 = 1.0f / 16.0f, c_4_16 = 4.0f / 16.0f, c_6_16 = 6.0f / 16.0f;
                int im2 = x0 > 1 ? x0 - 2 : 0, im1 = x0 > 0 ? x0 - 1 : 0;
                int ip1 = x0 < CVBS_OUT_W - 1 ? x0 + 1 : CVBS_OUT_W - 1;
                int ip2 = x0 < CVBS_OUT_W - 2 ? x0 + 2 : CVBS_OUT_W - 1;
                float32x4_t ym2 = C->yv[im2], ym1 = C->yv[im1];
                float32x4_t y0 = C->yv[x0], yp1 = C->yv[ip1], yp2 = C->yv[ip2];
                #define CORING_PUT(X) do { \
                    float32x4_t lo = ym2 * c_1_16 + ym1 * c_4_16 + y0 * c_6_16 + \
                                     yp1 * c_4_16 + yp2 * c_1_16; \
                    float32x4_t hi = y0 - lo; \
                    float32x4_t a = vabsq_f32(hi); \
                    uint32x4_t bright = vcgtq_f32(lo, vcut_c); \
                    float32x4_t vclo = vbslq_f32(bright, vclo_b, vclo_d); \
                    float32x4_t vcinv_c = vbslq_f32(bright, vcinv_b, vcinv_d); \
                    float32x4_t w = vmaxq_f32(vminq_f32((a - vclo) * vcinv_c, vone), zero); \
                    w = w * w * vfmsq_f32(vdupq_n_f32(3.0f), w, vdupq_n_f32(2.0f)); \
                    C->yv[X] = lo + hi * w; \
                } while (0)
                const int cor_xe = x1 < CVBS_OUT_W - 3 ? x1 : CVBS_OUT_W - 3;
                int x = x0;
                for (; x < cor_xe; ++x) {
                    CORING_PUT(x);
                    ym2 = ym1; ym1 = y0; y0 = yp1; yp1 = yp2;
                    yp2 = C->yv[x + 3];
                }
                for (; x < x1; ++x) {
                    CORING_PUT(x);
                    ym2 = ym1; ym1 = y0; y0 = yp1; yp1 = yp2;
                    int xn = x + 3;
                    if (xn >= CVBS_OUT_W) xn = CVBS_OUT_W - 1;
                    yp2 = C->yv[xn];
                }
                #undef CORING_PUT
            }
                        {
                /* 13-tap symmetric equaliser.  The extra tap lifts 0.6 MHz
                 * (+3.1 % vs the previous 11-tap filter) while holding the
                 * 1.2 MHz mid band (+1.5 %), 4.21 MHz (+0.2 %) and the
                 * 4.35-6.05 MHz response (within +/-0.4 % of the previous
                 * filter for OSD/text ringing).  DC gain stays 0.996. */
                const float eqc0 = 1.672873f, eqc1 = -0.225362f;
                const float eqc2 = -0.246532f, eqc3 = 0.210170f;
                const float eqc4 = -0.064841f, eqc5 = 0.003190f;
                const float eqc6 = -0.015061f;
                int xa = x0 < 6 ? 6 : x0;
                if (xa > x1) xa = x1;
                int xb = x1 > CVBS_OUT_W - 6 ? CVBS_OUT_W - 6 : x1;
                if (xb < xa) xb = xa;
                for (int x = x0; x < xa; ++x) {
                    int xm1 = x > 0 ? x - 1 : 0, xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
                    int xm2 = x > 1 ? x - 2 : 0, xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
                    int xm3 = x > 2 ? x - 3 : 0, xp3 = x < CVBS_OUT_W - 3 ? x + 3 : CVBS_OUT_W - 1;
                    int xm4 = x > 3 ? x - 4 : 0, xp4 = x < CVBS_OUT_W - 4 ? x + 4 : CVBS_OUT_W - 1;
                    int xm5 = x > 4 ? x - 5 : 0, xp5 = x < CVBS_OUT_W - 5 ? x + 5 : CVBS_OUT_W - 1;
                    int xm6 = x > 5 ? x - 6 : 0, xp6 = x < CVBS_OUT_W - 6 ? x + 6 : CVBS_OUT_W - 1;
                    float32x4_t acc = C->yv[x] * eqc0;
                    acc = vfmaq_n_f32(acc, C->yv[xm1] + C->yv[xp1], eqc1);
                    acc = vfmaq_n_f32(acc, C->yv[xm2] + C->yv[xp2], eqc2);
                    acc = vfmaq_n_f32(acc, C->yv[xm3] + C->yv[xp3], eqc3);
                    acc = vfmaq_n_f32(acc, C->yv[xm4] + C->yv[xp4], eqc4);
                    acc = vfmaq_n_f32(acc, C->yv[xm5] + C->yv[xp5], eqc5);
                    acc = vfmaq_n_f32(acc, C->yv[xm6] + C->yv[xp6], eqc6);
                    C->ytmp[x] = acc;
                }
                if (xa < xb) {
                    float32x4_t v0 = C->yv[xa - 6], v1 = C->yv[xa - 5], v2 = C->yv[xa - 4], v3 = C->yv[xa - 3];
                    float32x4_t v4 = C->yv[xa - 2], v5 = C->yv[xa - 1], v6 = C->yv[xa], v7 = C->yv[xa + 1];
                    float32x4_t v8 = C->yv[xa + 2], v9 = C->yv[xa + 3], v10 = C->yv[xa + 4], v11 = C->yv[xa + 5];
                    float32x4_t v12 = C->yv[xa + 6];
                    #define EQ_STEP(A, B, Cc, D, E, F, G, H, I, J, K, L, M, X) do { \
                        float32x4_t acc_ = (G) * eqc0; \
                        acc_ = vfmaq_n_f32(acc_, (F) + (H), eqc1); \
                        acc_ = vfmaq_n_f32(acc_, (E) + (I), eqc2); \
                        acc_ = vfmaq_n_f32(acc_, (D) + (J), eqc3); \
                        acc_ = vfmaq_n_f32(acc_, (Cc) + (K), eqc4); \
                        acc_ = vfmaq_n_f32(acc_, (B) + (L), eqc5); \
                        acc_ = vfmaq_n_f32(acc_, (A) + (M), eqc6); \
                        C->ytmp[(X)] = acc_; \
                        (A) = C->yv[(X) + 7]; \
                    } while (0)
                    int x = xa;
                    for (; x + 13 < xb; x += 13) {
                        EQ_STEP(v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,v12,x);
                        EQ_STEP(v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,v12,v0,x+1);
                        EQ_STEP(v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,v12,v0,v1,x+2);
                        EQ_STEP(v3,v4,v5,v6,v7,v8,v9,v10,v11,v12,v0,v1,v2,x+3);
                        EQ_STEP(v4,v5,v6,v7,v8,v9,v10,v11,v12,v0,v1,v2,v3,x+4);
                        EQ_STEP(v5,v6,v7,v8,v9,v10,v11,v12,v0,v1,v2,v3,v4,x+5);
                        EQ_STEP(v6,v7,v8,v9,v10,v11,v12,v0,v1,v2,v3,v4,v5,x+6);
                        EQ_STEP(v7,v8,v9,v10,v11,v12,v0,v1,v2,v3,v4,v5,v6,x+7);
                        EQ_STEP(v8,v9,v10,v11,v12,v0,v1,v2,v3,v4,v5,v6,v7,x+8);
                        EQ_STEP(v9,v10,v11,v12,v0,v1,v2,v3,v4,v5,v6,v7,v8,x+9);
                        EQ_STEP(v10,v11,v12,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,x+10);
                        EQ_STEP(v11,v12,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,x+11);
                        EQ_STEP(v12,v0,v1,v2,v3,v4,v5,v6,v7,v8,v9,v10,v11,x+12);
                    }
                    #undef EQ_STEP
                    for (; x < xb; ++x) {
                        float32x4_t acc = v6 * eqc0;
                        acc = vfmaq_n_f32(acc, v5 + v7, eqc1);
                        acc = vfmaq_n_f32(acc, v4 + v8, eqc2);
                        acc = vfmaq_n_f32(acc, v3 + v9, eqc3);
                        acc = vfmaq_n_f32(acc, v2 + v10, eqc4);
                        acc = vfmaq_n_f32(acc, v1 + v11, eqc5);
                        acc = vfmaq_n_f32(acc, v0 + v12, eqc6);
                        C->ytmp[x] = acc;
                        if (x + 1 < xb) {
                            v0 = v1; v1 = v2; v2 = v3; v3 = v4; v4 = v5; v5 = v6;
                            v6 = v7; v7 = v8; v8 = v9; v9 = v10; v10 = v11; v11 = v12;
                            v12 = C->yv[x + 7];
                        }
                    }
                }
                for (int x = xb; x < x1; ++x) {
                    int xm1 = x > 0 ? x - 1 : 0, xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
                    int xm2 = x > 1 ? x - 2 : 0, xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
                    int xm3 = x > 2 ? x - 3 : 0, xp3 = x < CVBS_OUT_W - 3 ? x + 3 : CVBS_OUT_W - 1;
                    int xm4 = x > 3 ? x - 4 : 0, xp4 = x < CVBS_OUT_W - 4 ? x + 4 : CVBS_OUT_W - 1;
                    int xm5 = x > 4 ? x - 5 : 0, xp5 = x < CVBS_OUT_W - 5 ? x + 5 : CVBS_OUT_W - 1;
                    int xm6 = x > 5 ? x - 6 : 0, xp6 = x < CVBS_OUT_W - 6 ? x + 6 : CVBS_OUT_W - 1;
                    float32x4_t acc = C->yv[x] * eqc0;
                    acc = vfmaq_n_f32(acc, C->yv[xm1] + C->yv[xp1], eqc1);
                    acc = vfmaq_n_f32(acc, C->yv[xm2] + C->yv[xp2], eqc2);
                    acc = vfmaq_n_f32(acc, C->yv[xm3] + C->yv[xp3], eqc3);
                    acc = vfmaq_n_f32(acc, C->yv[xm4] + C->yv[xp4], eqc4);
                    acc = vfmaq_n_f32(acc, C->yv[xm5] + C->yv[xp5], eqc5);
                    acc = vfmaq_n_f32(acc, C->yv[xm6] + C->yv[xp6], eqc6);
                    C->ytmp[x] = acc;
                }
            }
            {
#pragma clang fp reassociate(off)
                /* 17-tap dark flat-field luma boxcar: suppresses the source
                 * dither / ~2.25 MHz hatch while preserving edges. */
                float32x4_t *mean = (float32x4_t *)(void *)C->rgba;
                const float inv17 = 1.0f / 17.0f;
                float32x4_t sum = zero;
                for (int k = -8; k <= 8; ++k) {
                    int xi = x0 + k;
                    if (xi < x0) xi = x0;
                    if (xi >= x1) xi = x1 - 1;
                    sum += C->ytmp[xi];
                }
                mean[x0] = sum * inv17;
                int x = x0 + 1;
                int b = (x1 < x0 + 9) ? x1 : x0 + 9;
                for (; x < b; ++x) {
                    int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                    sum += C->ytmp[ai] - C->ytmp[x0];
                    mean[x] = sum * inv17;
                }
                int c = x1 - 8;
                if (c < x) c = x;
                for (; x + 4 <= c; x += 4) {
                    float32x4x2_t a01 = vld1q_f32_x2((const float *)(C->ytmp + x + 8));
                    float32x4x2_t a23 = vld1q_f32_x2((const float *)(C->ytmp + x + 10));
                    float32x4x2_t r01 = vld1q_f32_x2((const float *)(C->ytmp + x - 9));
                    float32x4x2_t r23 = vld1q_f32_x2((const float *)(C->ytmp + x - 7));
                    sum += a01.val[0] - r01.val[0]; mean[x] = sum * inv17;
                    sum += a01.val[1] - r01.val[1]; mean[x + 1] = sum * inv17;
                    sum += a23.val[0] - r23.val[0]; mean[x + 2] = sum * inv17;
                    sum += a23.val[1] - r23.val[1]; mean[x + 3] = sum * inv17;
                }
                for (; x < c; ++x) {
                    sum += C->ytmp[x + 8] - C->ytmp[x - 9];
                    mean[x] = sum * inv17;
                }
                for (; x < x1; ++x) {
                    int ai = x + 8; if (ai >= x1) ai = x1 - 1;
                    int ri = x - 9; if (ri < x0) ri = x0;
                    sum += C->ytmp[ai] - C->ytmp[ri];
                    mean[x] = sum * inv17;
                }
                const float32x4_t vcut = vdupq_n_f32(122.0f / 255.0f);
                const float32x4_t vsoftd = vdupq_n_f32(255.0f / 8.0f);
                const float32x4_t vemax = vdupq_n_f32(28.0f / 255.0f);
                const float32x4_t vesoft = vdupq_n_f32(255.0f / 8.0f);
                const float32x4_t vnsoft = vdupq_n_f32(-255.0f / 8.0f);
                const float32x4_t vwd_bias = vdupq_n_f32((122.0f / 255.0f) * (255.0f / 8.0f));
                const float32x4_t vwe_bias = vdupq_n_f32((28.0f / 255.0f) * (255.0f / 8.0f));
                const float32x4_t vwrd_bias = vdupq_n_f32((150.0f / 255.0f) * (255.0f / 8.0f));
                {
                int x = x0;
                int in0 = x0 + 2;
                if (in0 < 10) in0 = 10;
                if (in0 > x1) in0 = x1;
                int in1 = x1 - 3;
                if (in1 > 630) in1 = 630;
                for (; x < in0; ++x) {
                    float32x4_t m = mean[x];
                    if (vminvq_f32(m) >= 122.0f / 255.0f) {
                        C->yv[x] = C->ytmp[x];
                        continue;
                    }
                    const int xm9 = x > 9 ? x - 9 : 0, xm8 = x > 8 ? x - 8 : 0;
                    const int xp8 = x < CVBS_OUT_W - 8 ? x + 8 : CVBS_OUT_W - 1;
                    const int xp9 = x < CVBS_OUT_W - 9 ? x + 9 : CVBS_OUT_W - 1;
                    float32x4_t wd = vmaxq_f32(vminq_f32((vcut - m) * vsoftd, vone), zero);
                    wd = wd * wd * vfmsq_f32(vdupq_n_f32(3.0f), wd, vdupq_n_f32(2.0f));
                    float32x4_t l = (C->ytmp[xm9] + C->ytmp[xm8]) * 0.5f;
                    float32x4_t r = (C->ytmp[xp8] + C->ytmp[xp9]) * 0.5f;
                    float32x4_t we = vmaxq_f32(vminq_f32((vemax - vabsq_f32(l - r)) * vesoft, vone), zero);
                    we = we * we * vfmsq_f32(vdupq_n_f32(3.0f), we, vdupq_n_f32(2.0f));
                    /* Hybrid hatch gate: keep the original raw-sample edge
                     * gate wherever it already enables the boxcar (preserves
                     * OSD/text detail) and additionally enable it for
                     * zero-mean high-frequency hatch whose 17-tap side means
                     * agree and whose raw local peak-to-peak range is small. */
                    float32x4_t ml = mean[xm8], mr = mean[xp8];
                    float32x4_t r0 = C->ytmp[xm9], r1 = C->ytmp[xm8], r2 = C->ytmp[x];
                    float32x4_t r3 = C->ytmp[xp8], r4 = C->ytmp[xp9];
                    float32x4_t rhi = vmaxq_f32(vmaxq_f32(vmaxq_f32(r0, r1), vmaxq_f32(r2, r3)), r4);
                    float32x4_t rlo = vminq_f32(vminq_f32(vminq_f32(r0, r1), vminq_f32(r2, r3)), r4);
                    float32x4_t wex = vmaxq_f32(vminq_f32((vemax - vabsq_f32(ml - mr)) * vesoft, vone), zero);
                    float32x4_t wrd = vmaxq_f32(vminq_f32((vdupq_n_f32(150.0f / 255.0f) - (rhi - rlo)) * vesoft, vone), zero);
                    float32x4_t we2 = wex * wrd;
                    we2 = we2 * we2 * vfmsq_f32(vdupq_n_f32(3.0f), we2, vdupq_n_f32(2.0f));
                    we = vmaxq_f32(we, we2);
                    float32x4_t w = wd * we;
                    float32x4_t y = C->ytmp[x];
                    /* Clamp 2-pixel dark notch undershoots (the single-pixel
                     * clamp above misses them at the 1->2 seam); dark-only and
                     * gated to dark boxcar means so bright OSD strokes and
                     * neutral multiburst are untouched. */
                    uint32x4_t dk2 = vcltq_f32(m, vdupq_n_f32(110.0f / 255.0f));
                    if (vmaxvq_u32(dk2) != 0u) {
                        const int xm2 = x > x0 + 1 ? x - 2 : x0;
                        const int xp2 = x < x1 - 2 ? x + 2 : x1 - 1;
                        float32x4_t l2 = C->ytmp[xm2], r2 = C->ytmp[xp2];
                        float32x4_t lo2 = vminq_f32(l2, r2), hi2 = vmaxq_f32(l2, r2);
                        float32x4_t ex2 = vsubq_f32(lo2, y);
                        uint32x4_t m2 = vandq_u32(vcgtq_f32(ex2, vdupq_n_f32(36.0f / 255.0f)), dk2);
                        float32x4_t cl2 = vminq_f32(vmaxq_f32(y, lo2), hi2);
                        y = vbslq_f32(m2, cl2, y);
                    }
                    C->yv[x] = y + w * (m - y);
                }
                const float32x4_t *pm = mean + x;
                const float32x4_t *pyt = C->ytmp + x;
                float32x4_t *pyv = C->yv + x;
                while (x <= in1) {
                    if (x + 3 <= in1) {
                        float32x4_t mb0 = pm[0], mb1 = pm[1];
                        float32x4_t mb2 = pm[2], mb3 = pm[3];
                        float32x4_t mmin = vminq_f32(vminq_f32(mb0, mb1), vminq_f32(mb2, mb3));
                        if (vminvq_f32(mmin) >= 122.0f / 255.0f) {
                            float32x4_t t0 = pyt[0], t1 = pyt[1];
                            float32x4_t t2 = pyt[2], t3 = pyt[3];
                            pyv[0] = t0; pyv[1] = t1; pyv[2] = t2; pyv[3] = t3;
                            x += 4; pm += 4; pyt += 4; pyv += 4;
                            continue;
                        }
                    }
                    int stop = x + 4;
                    if (stop > in1 + 1) stop = in1 + 1;
                    for (; x < stop; ++x, ++pm, ++pyt, ++pyv) {
                        float32x4_t m = pm[0];
                        if (vminvq_f32(m) >= 122.0f / 255.0f) {
                            pyv[0] = pyt[0];
                            continue;
                        }
                        float32x4_t wd = vmaxq_f32(vminq_f32(vfmaq_f32(vwd_bias, m, vnsoft), vone), zero);
                        wd = wd * wd * vfmsq_f32(vdupq_n_f32(3.0f), wd, vdupq_n_f32(2.0f));
                        float32x4_t r0 = pyt[-9], r1 = pyt[-8];
                        float32x4_t r2 = pyt[0];
                        float32x4_t r3 = pyt[8], r4 = pyt[9];
                        float32x4_t l = (r0 + r1) * 0.5f;
                        float32x4_t r = (r3 + r4) * 0.5f;
                        float32x4_t we = vmaxq_f32(vminq_f32(vfmaq_f32(vwe_bias, vabsq_f32(l - r), vnsoft), vone), zero);
                        we = we * we * vfmsq_f32(vdupq_n_f32(3.0f), we, vdupq_n_f32(2.0f));
                        float32x4_t ml = pm[-8], mr = pm[8];
                        float32x4_t rhi = vmaxq_f32(vmaxq_f32(vmaxq_f32(r0, r1), vmaxq_f32(r2, r3)), r4);
                        float32x4_t rlo = vminq_f32(vminq_f32(vminq_f32(r0, r1), vminq_f32(r2, r3)), r4);
                        float32x4_t wex = vmaxq_f32(vminq_f32(vfmaq_f32(vwe_bias, vabsq_f32(ml - mr), vnsoft), vone), zero);
                        float32x4_t wrd = vmaxq_f32(vminq_f32(vfmaq_f32(vwrd_bias, vsubq_f32(rhi, rlo), vnsoft), vone), zero);
                        float32x4_t we2 = wex * wrd;
                        we2 = we2 * we2 * vfmsq_f32(vdupq_n_f32(3.0f), we2, vdupq_n_f32(2.0f));
                        we = vmaxq_f32(we, we2);
                        float32x4_t w = wd * we;
                        float32x4_t y = r2;
                        uint32x4_t dk2 = vcltq_f32(m, vdupq_n_f32(110.0f / 255.0f));
                        float32x4_t l2 = pyt[-2], r2b = pyt[2];
                        float32x4_t lo2 = vminq_f32(l2, r2b), hi2 = vmaxq_f32(l2, r2b);
                        float32x4_t ex2 = vsubq_f32(lo2, y);
                        uint32x4_t m2 = vandq_u32(vcgtq_f32(ex2, vdupq_n_f32(36.0f / 255.0f)), dk2);
                        float32x4_t cl2 = vminq_f32(vmaxq_f32(y, lo2), hi2);
                        y = vbslq_f32(m2, cl2, y);
                        pyv[0] = y + w * (m - y);
                    }
                }
                for (; x < x1; ++x) {
                    float32x4_t m = mean[x];
                    if (vminvq_f32(m) >= 122.0f / 255.0f) {
                        C->yv[x] = C->ytmp[x];
                        continue;
                    }
                    const int xm9 = x > 9 ? x - 9 : 0, xm8 = x > 8 ? x - 8 : 0;
                    const int xp8 = x < CVBS_OUT_W - 8 ? x + 8 : CVBS_OUT_W - 1;
                    const int xp9 = x < CVBS_OUT_W - 9 ? x + 9 : CVBS_OUT_W - 1;
                    float32x4_t wd = vmaxq_f32(vminq_f32((vcut - m) * vsoftd, vone), zero);
                    wd = wd * wd * vfmsq_f32(vdupq_n_f32(3.0f), wd, vdupq_n_f32(2.0f));
                    float32x4_t l = (C->ytmp[xm9] + C->ytmp[xm8]) * 0.5f;
                    float32x4_t r = (C->ytmp[xp8] + C->ytmp[xp9]) * 0.5f;
                    float32x4_t we = vmaxq_f32(vminq_f32((vemax - vabsq_f32(l - r)) * vesoft, vone), zero);
                    we = we * we * vfmsq_f32(vdupq_n_f32(3.0f), we, vdupq_n_f32(2.0f));
                    /* Hybrid hatch gate: keep the original raw-sample edge
                     * gate wherever it already enables the boxcar (preserves
                     * OSD/text detail) and additionally enable it for
                     * zero-mean high-frequency hatch whose 17-tap side means
                     * agree and whose raw local peak-to-peak range is small. */
                    float32x4_t ml = mean[xm8], mr = mean[xp8];
                    float32x4_t r0 = C->ytmp[xm9], r1 = C->ytmp[xm8], r2 = C->ytmp[x];
                    float32x4_t r3 = C->ytmp[xp8], r4 = C->ytmp[xp9];
                    float32x4_t rhi = vmaxq_f32(vmaxq_f32(vmaxq_f32(r0, r1), vmaxq_f32(r2, r3)), r4);
                    float32x4_t rlo = vminq_f32(vminq_f32(vminq_f32(r0, r1), vminq_f32(r2, r3)), r4);
                    float32x4_t wex = vmaxq_f32(vminq_f32((vemax - vabsq_f32(ml - mr)) * vesoft, vone), zero);
                    float32x4_t wrd = vmaxq_f32(vminq_f32((vdupq_n_f32(150.0f / 255.0f) - (rhi - rlo)) * vesoft, vone), zero);
                    float32x4_t we2 = wex * wrd;
                    we2 = we2 * we2 * vfmsq_f32(vdupq_n_f32(3.0f), we2, vdupq_n_f32(2.0f));
                    we = vmaxq_f32(we, we2);
                    float32x4_t w = wd * we;
                    float32x4_t y = C->ytmp[x];
                    /* Clamp 2-pixel dark notch undershoots (the single-pixel
                     * clamp above misses them at the 1->2 seam); dark-only and
                     * gated to dark boxcar means so bright OSD strokes and
                     * neutral multiburst are untouched. */
                    uint32x4_t dk2 = vcltq_f32(m, vdupq_n_f32(110.0f / 255.0f));
                    if (vmaxvq_u32(dk2) != 0u) {
                        const int xm2 = x > x0 + 1 ? x - 2 : x0;
                        const int xp2 = x < x1 - 2 ? x + 2 : x1 - 1;
                        float32x4_t l2 = C->ytmp[xm2], r2 = C->ytmp[xp2];
                        float32x4_t lo2 = vminq_f32(l2, r2), hi2 = vmaxq_f32(l2, r2);
                        float32x4_t ex2 = vsubq_f32(lo2, y);
                        uint32x4_t m2 = vandq_u32(vcgtq_f32(ex2, vdupq_n_f32(36.0f / 255.0f)), dk2);
                        float32x4_t cl2 = vminq_f32(vmaxq_f32(y, lo2), hi2);
                        y = vbslq_f32(m2, cl2, y);
                    }
                    C->yv[x] = y + w * (m - y);
                }
                }
            }
            if (uc != 4) {
                const float inv3 = 1.0f / 3.0f;
                const float32x4_t vside = vdupq_n_f32(12 / 255.0f);
                const float32x4_t vflat = vdupq_n_f32(45 / 255.0f);
                const float32x4_t vemax = vdupq_n_f32(250 / 255.0f);
                const int clx0 = wx0 > 16 ? wx0 : 16;
                const int clx1 = wx1 < CVBS_OUT_W - 16 ? wx1 : CVBS_OUT_W - 16;
                for (int x = clx0; x < clx1; x += 4) {
                    const int xc = x + 2;
                    const float32x4_t l0 = C->yv[xc - 7];
                    const float32x4_t l1 = C->yv[xc - 11];
                    const float32x4_t l2 = C->yv[xc - 16];
                    const float32x4_t r0 = C->yv[xc + 7];
                    const float32x4_t r1 = C->yv[xc + 11];
                    const float32x4_t r2 = C->yv[xc + 16];
                    const float32x4_t L = (l0 + l1 + l2) * inv3;
                    const float32x4_t R = (r0 + r1 + r2) * inv3;
                    const float32x4_t lmax = vmaxq_f32(vmaxq_f32(l0, l1), l2);
                    const float32x4_t lmin = vminq_f32(vminq_f32(l0, l1), l2);
                    const float32x4_t rmax = vmaxq_f32(vmaxq_f32(r0, r1), r2);
                    const float32x4_t rmin = vminq_f32(vminq_f32(r0, r1), r2);
                    const float32x4_t lo = vminq_f32(L, R);
                    const float32x4_t hi = vmaxq_f32(L, R);
                    uint32x4_t gate = vcgtq_f32(vsubq_f32(hi, lo), vside);
                    float32x4_t vflat_d = vdupq_n_f32(90 / 255.0f);
                    float32x4_t bm = ((float32x4_t *)(void *)C->rgba)[xc];
                    uint32x4_t darkm = vcltq_f32(bm, vdupq_n_f32(110 / 255.0f));
                    float32x4_t veff = vbslq_f32(darkm, vflat_d, vflat);
                    gate = vandq_u32(gate, vcltq_f32(vsubq_f32(lmax, lmin), veff));
                    gate = vandq_u32(gate, vcltq_f32(vsubq_f32(rmax, rmin), veff));
                    if (vmaxvq_u32(gate) != 0u) {
                        for (int k = 0; k < 4; ++k) {
                            float32x4_t y = C->yv[x + k];
                            float32x4_t ex = vmaxq_f32(vsubq_f32(y, hi), vsubq_f32(lo, y));
                            uint32x4_t mask = vandq_u32(gate, vcleq_f32(ex, vemax));
                            float32x4_t cl = vminq_f32(vmaxq_f32(y, lo), hi);
                            C->ytmp[x + k] = vbslq_f32(mask, cl, y);
                        }
                    } else {
                        for (int k = 0; k < 4; ++k) C->ytmp[x + k] = C->yv[x + k];
                    }
                }
            }
            /* Chroma coring deadzone 0.176..0.231 (scaled with the 2.33 ACC):
             * step-1 hatch cross-talk stays <=0.115 pre-gain while the
             * least-saturated 75% bar is >=0.19, so neutral blotches are zeroed
             * without dulling the bars. */
            const float lo2 = 0.176f * 0.176f, hi2 = 0.231f * 0.231f;
            const float cinv = 1.0f / (hi2 - lo2);
            const float32x4_t vlo2 = vdupq_n_f32(lo2), vcinv = vdupq_n_f32(cinv);
            const uint32x4_t vopaque = vdupq_n_u32(0xff000000u);
            /* Symmetric trapezoid upper-luma trim: -1 code over ~162..241
             * code with 8-code ramps (zero below 154 and above 249).  Trims
             * the G2 upper-mid/high levels toward N3/G3 (grey75 and stair
             * steps 3/4) while leaving step 0-3 black..152 and white/step 5
             * untouched, so the clean --ntsc-setup fixture stays within 1
             * code.  Six NEON ops per 4-row luma vector, branchless. */
            const float32x4_t vtone_mid = vdupq_n_f32(201.5f / 255.0f);
            const float32x4_t vtone_half = vdupq_n_f32(47.5f / 255.0f);
            const float32x4_t vtone_ramp = vdupq_n_f32(8.0f / 255.0f);
            const float32x4_t vtone_slope = vdupq_n_f32(-0.125f);
            const int fclx0 = wx0 > 16 ? wx0 : 16;
            const int fclx1 = wx1 < CVBS_OUT_W - 16 ? wx1 : CVBS_OUT_W - 16;
            #define RGBA_PAIR(XK, YA, YB, P0, P1) do { \
                float32x4_t rp_u0 = C->csig[(XK)], rp_v0 = C->rv[(XK)]; \
                float32x4_t rp_u1 = C->csig[(XK) + 1], rp_v1 = C->rv[(XK) + 1]; \
                float32x4_t rp_m0 = vfmaq_f32(rp_u0 * rp_u0, rp_v0, rp_v0); \
                float32x4_t rp_m1 = vfmaq_f32(rp_u1 * rp_u1, rp_v1, rp_v1); \
                float32x4_t rp_mm = vmaxq_f32(rp_m0, rp_m1); \
                float32x4_t rp_y0 = (YA), rp_y1 = (YB); \
                { \
                    float32x4_t w0 = vsubq_f32(vtone_half, vabsq_f32(vsubq_f32(rp_y0, vtone_mid))); \
                    w0 = vmaxq_f32(vminq_f32(w0, vtone_ramp), zero); \
                    rp_y0 = vfmaq_f32(rp_y0, w0, vtone_slope); \
                    float32x4_t w1 = vsubq_f32(vtone_half, vabsq_f32(vsubq_f32(rp_y1, vtone_mid))); \
                    w1 = vmaxq_f32(vminq_f32(w1, vtone_ramp), zero); \
                    rp_y1 = vfmaq_f32(rp_y1, w1, vtone_slope); \
                } \
                if (vmaxvq_f32(rp_mm) <= lo2) { \
                    uint32x4_t rp_gr = byte4(rp_y0), rp_gr1 = byte4(rp_y1); \
                    (P0) = vopaque | vmulq_n_u32(rp_gr, 0x010101u); \
                    (P1) = vopaque | vmulq_n_u32(rp_gr1, 0x010101u); \
                } else { \
                    float32x4_t rp_sc = vmaxq_f32(vminq_f32((rp_mm - vlo2) * vcinv, vone), zero); \
                    rp_sc = rp_sc * rp_sc * vfmsq_f32(vdupq_n_f32(3.0f), rp_sc, vdupq_n_f32(2.0f)); \
                    rp_u0 *= rp_sc; rp_v0 *= rp_sc; rp_u1 *= rp_sc; rp_v1 *= rp_sc; \
                    float32x4_t rp_r0f, rp_g0f, rp_b0f, rp_r1f, rp_g1f, rp_b1f; \
                    gamut_rgb(rp_y0, rp_u0, rp_v0, &rp_r0f, &rp_g0f, &rp_b0f); \
                    gamut_rgb(rp_y1, rp_u1, rp_v1, &rp_r1f, &rp_g1f, &rp_b1f); \
                    uint32x4_t rp_red = byte4(rp_r0f), rp_green = byte4(rp_g0f), rp_blue = byte4(rp_b0f); \
                    (P0) = vopaque | (rp_red << 16) | (rp_green << 8) | rp_blue; \
                    rp_red = byte4(rp_r1f); rp_green = byte4(rp_g1f); rp_blue = byte4(rp_b1f); \
                    (P1) = vopaque | (rp_red << 16) | (rp_green << 8) | rp_blue; \
                } \
            } while (0)
            #define RGBA_GROUP4(X, YA, YB, YC, YD) do { \
                uint32x4_t p0, p1, p2, p3; \
                RGBA_PAIR((X), (YA), (YB), p0, p1); \
                RGBA_PAIR((X) + 2, (YC), (YD), p2, p3); \
                uint32x4x2_t t01 = vtrnq_u32(p0, p1); \
                uint32x4x2_t t23 = vtrnq_u32(p2, p3); \
                uint64x2_t a0 = vreinterpretq_u64_u32(t01.val[0]); \
                uint64x2_t b0 = vreinterpretq_u64_u32(t23.val[0]); \
                uint64x2_t a1 = vreinterpretq_u64_u32(t01.val[1]); \
                uint64x2_t b1 = vreinterpretq_u64_u32(t23.val[1]); \
                rgba_o0 = vreinterpretq_u32_u64(vtrn1q_u64(a0, b0)); \
                rgba_o2 = vreinterpretq_u32_u64(vtrn2q_u64(a0, b0)); \
                rgba_o1 = vreinterpretq_u32_u64(vtrn1q_u64(a1, b1)); \
                rgba_o3 = vreinterpretq_u32_u64(vtrn2q_u64(a1, b1)); \
            } while (0)
            if (uc == 4) {
                uint32_t *d0 = job->dst[off + 0] + wx0;
                uint32_t *d1 = job->dst[off + 1] + wx0;
                uint32_t *d2 = job->dst[off + 2] + wx0;
                uint32_t *d3 = job->dst[off + 3] + wx0;
                uint32x4_t rgba_o0, rgba_o1, rgba_o2, rgba_o3;
                int e0 = fclx0 < wx1 ? fclx0 : wx1;
                for (int x = wx0; x < e0; x += 4) {
                    RGBA_GROUP4(x, C->yv[x], C->yv[x + 1], C->yv[x + 2], C->yv[x + 3]);
                    vst1q_u32(d0, rgba_o0); vst1q_u32(d1, rgba_o1);
                    vst1q_u32(d2, rgba_o2); vst1q_u32(d3, rgba_o3);
                    d0 += 4; d1 += 4; d2 += 4; d3 += 4;
                }
                const float inv3 = 1.0f / 3.0f;
                const float32x4_t vside = vdupq_n_f32(12 / 255.0f);
                const float32x4_t vflat = vdupq_n_f32(45 / 255.0f);
                const float32x4_t vemax = vdupq_n_f32(250 / 255.0f);
                int i1 = fclx1 > e0 ? fclx1 : e0;
                if (i1 > wx1) i1 = wx1;
                for (int x = e0; x < i1; x += 4) {
                    const int xc = x + 2;
                    const float32x4_t l0 = C->yv[xc - 7];
                    const float32x4_t l1 = C->yv[xc - 11];
                    const float32x4_t l2 = C->yv[xc - 16];
                    const float32x4_t r0 = C->yv[xc + 7];
                    const float32x4_t r1 = C->yv[xc + 11];
                    const float32x4_t r2 = C->yv[xc + 16];
                    const float32x4_t L = (l0 + l1 + l2) * inv3;
                    const float32x4_t R = (r0 + r1 + r2) * inv3;
                    const float32x4_t lo = vminq_f32(L, R);
                    const float32x4_t hi = vmaxq_f32(L, R);
                    const float32x4_t difflo = vsubq_f32(hi, lo);
                    float32x4x2_t y01 = vld1q_f32_x2((const float *)(C->yv + x));
                    float32x4x2_t y23 = vld1q_f32_x2((const float *)(C->yv + x + 2));
                    float32x4_t y0 = y01.val[0], y1 = y01.val[1];
                    float32x4_t y2 = y23.val[0], y3 = y23.val[1];
                    if (vmaxvq_f32(difflo) > 12.0f / 255.0f) {
                        uint32x4_t gate = vcgtq_f32(difflo, vside);
                        const float32x4_t lmax = vmaxq_f32(vmaxq_f32(l0, l1), l2);
                        const float32x4_t lmin = vminq_f32(vminq_f32(l0, l1), l2);
                        const float32x4_t rmax = vmaxq_f32(vmaxq_f32(r0, r1), r2);
                        const float32x4_t rmin = vminq_f32(vminq_f32(r0, r1), r2);
                        float32x4_t vflat_d = vdupq_n_f32(90 / 255.0f);
                        float32x4_t bm = ((float32x4_t *)(void *)C->rgba)[xc];
                        uint32x4_t darkm = vcltq_f32(bm, vdupq_n_f32(110 / 255.0f));
                        float32x4_t veff = vbslq_f32(darkm, vflat_d, vflat);
                        gate = vandq_u32(gate, vcltq_f32(vsubq_f32(lmax, lmin), veff));
                        gate = vandq_u32(gate, vcltq_f32(vsubq_f32(rmax, rmin), veff));
                        if (vmaxvq_u32(gate) != 0u) {
                            float32x4_t ex, cl;
                            uint32x4_t mask;
                            ex = vmaxq_f32(vsubq_f32(y0, hi), vsubq_f32(lo, y0));
                            mask = vandq_u32(gate, vcleq_f32(ex, vemax));
                            cl = vminq_f32(vmaxq_f32(y0, lo), hi);
                            y0 = vbslq_f32(mask, cl, y0);
                            ex = vmaxq_f32(vsubq_f32(y1, hi), vsubq_f32(lo, y1));
                            mask = vandq_u32(gate, vcleq_f32(ex, vemax));
                            cl = vminq_f32(vmaxq_f32(y1, lo), hi);
                            y1 = vbslq_f32(mask, cl, y1);
                            ex = vmaxq_f32(vsubq_f32(y2, hi), vsubq_f32(lo, y2));
                            mask = vandq_u32(gate, vcleq_f32(ex, vemax));
                            cl = vminq_f32(vmaxq_f32(y2, lo), hi);
                            y2 = vbslq_f32(mask, cl, y2);
                            ex = vmaxq_f32(vsubq_f32(y3, hi), vsubq_f32(lo, y3));
                            mask = vandq_u32(gate, vcleq_f32(ex, vemax));
                            cl = vminq_f32(vmaxq_f32(y3, lo), hi);
                            y3 = vbslq_f32(mask, cl, y3);
                        }
                    }
                    RGBA_GROUP4(x, y0, y1, y2, y3);
                    vst1q_u32(d0, rgba_o0); vst1q_u32(d1, rgba_o1);
                    vst1q_u32(d2, rgba_o2); vst1q_u32(d3, rgba_o3);
                    d0 += 4; d1 += 4; d2 += 4; d3 += 4;
                }
                for (int x = i1; x < wx1; x += 4) {
                    RGBA_GROUP4(x, C->yv[x], C->yv[x + 1], C->yv[x + 2], C->yv[x + 3]);
                    vst1q_u32(d0, rgba_o0); vst1q_u32(d1, rgba_o1);
                    vst1q_u32(d2, rgba_o2); vst1q_u32(d3, rgba_o3);
                    d0 += 4; d1 += 4; d2 += 4; d3 += 4;
                }
            } else {
                uint32x4_t rgba_o0, rgba_o1, rgba_o2, rgba_o3;
                for (int x = wx0; x < wx1; x += 4) {
                    const float32x4_t *ysrc = (x >= fclx0 && x < fclx1) ? C->ytmp : C->yv;
                    RGBA_GROUP4(x, ysrc[x], ysrc[x + 1], ysrc[x + 2], ysrc[x + 3]);
                    if (uc > 0) vst1q_u32(job->dst[off + 0] + x, rgba_o0);
                    if (uc > 1) vst1q_u32(job->dst[off + 1] + x, rgba_o1);
                    if (uc > 2) vst1q_u32(job->dst[off + 2] + x, rgba_o2);
                    if (uc > 3) vst1q_u32(job->dst[off + 3] + x, rgba_o3);
                }
            }
            #undef RGBA_GROUP4
            #undef RGBA_PAIR
        }
        return;
    }

    const int any_chroma = (!rescue) && (job->use_chroma[off+0] || job->use_chroma[off+1] ||
                                         job->use_chroma[off+2] || job->use_chroma[off+3]);
    const float detail_keep = (pq_level < 128) ? (1.0f - (float)pq_level * (1.0f / 128.0f)) : 0.0f;

    /* 1. Comb separation + raw subcarrier demodulation across 4 rows in parallel. */
    for (int x = 0; x < CVBS_OUT_W; ++x) {
        float32x4_t c = sample4(C->s, d->px_idx[x], d->px_frac[x]);
        float32x4_t a = sample4(C->s, d->px_ip[x], d->px_fpf[x]);
        float32x4_t b = sample4(C->s, d->px_in[x], d->px_fnf[x]);
        float32x4_t y_raw = 0.5f * c + 0.25f * (a + b);
        float32x4_t cs = c - y_raw;
        float32x4_t y = y_raw - blank_scaled;
        C->yv[x] = y;
        C->csig[x] = cs;
        if (any_chroma) {
            float32x4_t ru = vfmaq_n_f32(bs * d->lo_sin[x], bc, d->lo_cos[x]);
            float32x4_t rv = vfmaq_n_f32(bs_f * d->lo_cos[x], bc_f, d->lo_sin[x]);
            C->ru[x] = ru;
            C->rv[x] = rv;
            float32x4_t ch = eff_gain * cs;
            C->ua[x] = ch * ru;
            C->va[x] = -(ch * rv);
        } else {
            C->ua[x] = zero;
            C->va[x] = zero;
        }
    }

    if (any_chroma) {
        /* 2. Zero-phase forward + backward chroma LPF (no rightward color shift). */
        const float alpha = (pq_level >= 128) ? 0.38f : 0.32f;
        float32x4_t uf = C->ua[0], vf = C->va[0];
        for (int x = 0; x < CVBS_OUT_W; ++x) {
            uf = vfmaq_n_f32(uf, C->ua[x] - uf, alpha);
            vf = vfmaq_n_f32(vf, C->va[x] - vf, alpha);
            C->ua[x] = uf;
            C->va[x] = vf;
        }
        uf = C->ua[CVBS_OUT_W - 1];
        vf = C->va[CVBS_OUT_W - 1];
        for (int x = CVBS_OUT_W - 1; x >= 0; --x) {
            uf = vfmaq_n_f32(uf, C->ua[x] - uf, alpha);
            vf = vfmaq_n_f32(vf, C->va[x] - vf, alpha);
            C->ua[x] = uf;
            C->va[x] = vf;
        }

        /* 3. Edge-aware vertical chroma blend (sequential over the 4 rows). */
        float *ua_f = (float *)C->ua;
        float *va_f = (float *)C->va;
        for (unsigned k = 0; k < uc; ++k) {
            if (!job->use_chroma[off+k]) continue;
            const int follows = (job->row_y[off+k] == C->prev_c_row + 1 &&
                                 job->field_id[off+k] == C->prev_c_field);
            if (follows) {
                if (pq_level < 128) {
                    const float lim = 0.12f * job->gain[off+k];
                    for (int x = 0; x < CVBS_OUT_W; ++x) {
                        float u = ua_f[x * 4 + k], v = va_f[x * 4 + k];
                        float du = C->prev_u[x] - u, dv = C->prev_v[x] - v;
                        float ad = (du < 0.0f ? -du : du) + (dv < 0.0f ? -dv : dv);
                        if (ad < lim) {
                            u += 0.25f * du;
                            v += 0.25f * dv;
                            ua_f[x * 4 + k] = u;
                            va_f[x * 4 + k] = v;
                        }
                    }
                } else {
                    const float keep = 0.78f * ((float)pq_level * (1.0f / 256.0f));
                    const float lim = 0.60f * job->gain[off+k];
                    for (int x = 0; x < CVBS_OUT_W; ++x) {
                        float u = ua_f[x * 4 + k], v = va_f[x * 4 + k];
                        float du = C->prev_u[x] - u, dv = C->prev_v[x] - v;
                        float ad = (du < 0.0f ? -du : du) + (dv < 0.0f ? -dv : dv);
                        if (ad < lim) {
                            u += keep * du;
                            v += keep * dv;
                            ua_f[x * 4 + k] = u;
                            va_f[x * 4 + k] = v;
                        }
                    }
                }
            }
            for (int x = 0; x < CVBS_OUT_W; ++x) {
                C->prev_u[x] = ua_f[x * 4 + k];
                C->prev_v[x] = va_f[x * 4 + k];
            }
            C->prev_c_row = job->row_y[off+k];
            C->prev_c_field = job->field_id[off+k];
        }

        /* 4. Luma detail recovery: subtract remodulated filtered chroma from c_sig. */
        if (detail_keep > 0.0f) {
            float inv2[4];
            for (unsigned k = 0; k < 4; ++k) {
                inv2[k] = (job->use_chroma[off+k] && job->gain[off+k] > 0.25f)
                              ? (2.0f / job->gain[off+k]) : 0.0f;
            }
            const float32x4_t inv2_v = vld1q_f32(inv2);
            for (int x = 0; x < CVBS_OUT_W; ++x) {
                float32x4_t cs = C->csig[x];
                float32x4_t crem = inv2_v * (C->ua[x] * C->ru[x] - C->va[x] * C->rv[x]);
                float32x4_t lo = vminq_f32(cs, zero);
                float32x4_t hi = vmaxq_f32(cs, zero);
                float32x4_t delta = vminq_f32(vmaxq_f32(cs - crem, lo), hi);
                C->yv[x] = vfmaq_n_f32(C->yv[x], delta, detail_keep);
            }
        }
    } else if (detail_keep > 0.0f && d->sample_rate_hz >= 10000000u) {
        /* Mono / no color subcarrier (>=10 MSPS): restore full composite sharpness when clean. */
        for (int x = 0; x < CVBS_OUT_W; ++x) {
            C->yv[x] = vfmaq_n_f32(C->yv[x], C->csig[x], detail_keep);
        }
    }

    /* 5. Adaptive 7-tap Gaussian horizontal luma LPF (skipped when clean / k == 0). */
    const int k_lpf = (pq_level * 8 + 128) / 256;
    if (k_lpf > 0) {
        const float t0 = d->pq_lpf_taps[k_lpf][0];
        const float t1 = d->pq_lpf_taps[k_lpf][1];
        const float t2 = d->pq_lpf_taps[k_lpf][2];
        const float t3 = d->pq_lpf_taps[k_lpf][3];
        for (int x = 0; x < CVBS_OUT_W; ++x) {
            int xm1 = x > 0 ? x - 1 : 0;
            int xm2 = x > 1 ? x - 2 : 0;
            int xm3 = x > 2 ? x - 3 : 0;
            int xp1 = x < CVBS_OUT_W - 1 ? x + 1 : CVBS_OUT_W - 1;
            int xp2 = x < CVBS_OUT_W - 2 ? x + 2 : CVBS_OUT_W - 1;
            int xp3 = x < CVBS_OUT_W - 3 ? x + 3 : CVBS_OUT_W - 1;
            float32x4_t acc = C->yv[x] * t0;
            acc = vfmaq_n_f32(acc, C->yv[xm1] + C->yv[xp1], t1);
            acc = vfmaq_n_f32(acc, C->yv[xm2] + C->yv[xp2], t2);
            acc = vfmaq_n_f32(acc, C->yv[xm3] + C->yv[xp3], t3);
            C->ytmp[x] = acc;
        }
        for (int x = 0; x < CVBS_OUT_W; ++x) C->yv[x] = C->ytmp[x];
    }

    /* 6. Edge-preserving vertical luma denoise when noisy (AUTO level >= 128 or RESCUE). */
    if (rescue || pq_level >= 128) {
        float t_codes = 4.0f + (26.0f - job->pq_snr_db) * 1.2f;
        if (t_codes < 4.0f) t_codes = 4.0f;
        if (t_codes > 24.0f) t_codes = 24.0f;
        const float T = t_codes * (1.0f / 255.0f);
        const float twoT = 2.0f * T;
        float *yv_f = (float *)C->yv;
        for (unsigned k = 0; k < uc; ++k) {
            const int follows = (job->row_y[off+k] == C->prev_y_row + 1 &&
                                 job->field_id[off+k] == C->prev_y_field);
            if (follows) {
                for (int x = 0; x < CVBS_OUT_W; ++x) {
                    float yv = yv_f[x * 4 + k];
                    float diff = C->prev_y[x] - yv;
                    float ad = diff < 0.0f ? -diff : diff;
                    float w = (ad < T) ? ad : (twoT - ad);
                    if (w > 0.0f) yv += (diff < 0.0f ? -0.5f * w : 0.5f * w);
                    yv_f[x * 4 + k] = yv;
                }
            }
            for (int x = 0; x < CVBS_OUT_W; ++x) C->prev_y[x] = yv_f[x * 4 + k];
            C->prev_y_row = job->row_y[off+k];
            C->prev_y_field = job->field_id[off+k];
        }
    } else {
        C->prev_y_row = -9;
    }

    /* 7. Rec.601 YUV -> ARGB8888 and transpose out to the 4 destination rows. */
    for (int x = 0; x < CVBS_OUT_W; ++x) {
        float32x4_t y = C->yv[x];
        if (any_chroma) {
            float32x4_t u = C->ua[x], v = C->va[x];
            uint32x4_t red   = byte4(vfmaq_n_f32(y, v, 1.140f));
            uint32x4_t green = byte4(vfmsq_n_f32(vfmsq_n_f32(y, u, 0.395f), v, 0.581f));
            uint32x4_t blue  = byte4(vfmaq_n_f32(y, u, 2.032f));
            C->rgba[x] = vdupq_n_u32(0xff000000u) | (red << 16) | (green << 8) | blue;
        } else {
            uint32x4_t g8 = byte4(y);
            C->rgba[x] = vdupq_n_u32(0xff000000u) | (g8 << 16) | (g8 << 8) | g8;
        }
    }
    for (int x = 0; x < CVBS_OUT_W; x += 4) {
        uint32x4x4_t out = vld4q_u32((const uint32_t *)(C->rgba + x));
        for (unsigned k = 0; k < uc; ++k)
            vst1q_u32(job->dst[off+k] + x, out.val[k]);
    }
}

#define CVBS_BATCH_SLOTS 4u
static cvbs_batch batches[CVBS_BATCH_SLOTS];
static unsigned prod_idx;
static int batching;

static inline void mark_batch_rows_done(const cvbs_batch *job)
{
    for (unsigned k = 0; k < job->count; ++k) {
        int y = job->row_y[k];
        if (y >= 0 && y < CVBS_OUT_H_MAX)
            __atomic_store_n(&job->grid->row_done_id[y], job->field_id[k],
                             __ATOMIC_RELEASE);
    }
    void (*rh)(void *, fm_cvbs_demod_t *, int) = job->grid->row_hook;
    if (rh) {
        /* The rolling-strip publisher only needs the highest row in this
         * batch: every row_done_id above is already released, so bands whose
         * source rows are complete publish in one call. */
        int max_y = -1;
        for (unsigned k = 0; k < job->count; ++k)
            if (job->row_y[k] > max_y) max_y = job->row_y[k];
        if (max_y >= 0) rh(job->grid->row_hook_ctx, job->grid, max_y);
    }
}

static void post_batch(cvbs_batch *job)
{
    for (unsigned k = 0; k < job->count; ++k)
        temporal_row_apply(job->grid, job->dst[k], job->row_y[k], job->parity[k]);
    mark_batch_rows_done(job);
}

#ifdef ODJI_CVBS_WORKER
/* One producer (the daemon) and two pixel workers splitting a batch's
 * width (left/right with a small halo) on CPU1/CPU3. Each worker owns its
 * scratch context. No worker survives the freestanding daemon's exit_group(). */
static unsigned cons_idx2[CVBS_NWORKERS];
static unsigned batch_pending2[CVBS_NWORKERS] __attribute__((aligned(64)));
static unsigned char pixel_stack2[CVBS_NWORKERS][65536] __attribute__((aligned(16)));
static int worker_enabled;
static int worker_count;

static void batch_futex(unsigned *addr, unsigned op, unsigned val)
{
    register unsigned long x0 __asm__("x0") = (unsigned long)addr;
    register unsigned long x1 __asm__("x1") = op;
    register unsigned long x2 __asm__("x2") = val;
    register unsigned long x3 __asm__("x3") = 0;
    register unsigned long x8 __asm__("x8") = 98; /* futex */
    __asm__ volatile("svc 0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x3), "r"(x8) : "memory");
}

static __attribute__((used, noreturn)) void pixel_worker_entry(int id)
{
#if defined(__aarch64__)
    {
        unsigned long mask = (id == 0) ? 2UL : 8UL; /* CPU1 / CPU3 */
        register unsigned long x0 __asm__("x0") = 0;
        register unsigned long x1 __asm__("x1") = 8;
        register unsigned long x2 __asm__("x2") = (unsigned long)&mask;
        register unsigned long x8 __asm__("x8") = 122;
        __asm__ volatile("svc 0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x8) : "memory");
    }
    {
        register long x0 __asm__("x0") = 0;
        register long x1 __asm__("x1") = 0;
        register long x2 __asm__("x2") = -15;
        register long x8 __asm__("x8") = 140;
        __asm__ volatile("svc 0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x8) : "memory");
    }
    {
        struct { int prio; } sp;
        sp.prio = 55;
        register long x0 __asm__("x0") = 0;
        register long x1 __asm__("x1") = 1; /* SCHED_FIFO */
        register long x2 __asm__("x2") = (long)&sp;
        register long x8 __asm__("x8") = 119;
        __asm__ volatile("svc #0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x8) : "memory");
    }
#endif
    nb_ctx *C = &g_nb_ctx[id];
    for (;;) {
        unsigned p = 0;
        for (int i = 0; i < 256 && !p; ++i)
            p = __atomic_load_n(&batch_pending2[id], __ATOMIC_ACQUIRE);
        if (!p) {
            batch_futex(&batch_pending2[id], 128, 0); /* FUTEX_WAIT_PRIVATE */
            continue;
        }
        cvbs_batch *job = &batches[cons_idx2[id]];
        if (job->parallel) {
            int x0, x1, wx0, wx1;
            if (id == 0) {
                x0 = 0; x1 = CVBS_SPLIT_X + CVBS_HALO_X;
                wx0 = 0; wx1 = CVBS_SPLIT_X;
            } else {
                x0 = CVBS_SPLIT_X - CVBS_HALO_X; x1 = CVBS_OUT_W;
                wx0 = CVBS_SPLIT_X; wx1 = CVBS_OUT_W;
            }
            for (int off = 0; off < (int)job->count; off += 4) {
                int cnt = (int)job->count - off;
                if (cnt > 4) cnt = 4;
                pixel_batch(job, C, x0, x1, wx0, wx1, off, cnt);
            }
            unsigned prev = __atomic_fetch_sub(&job->rem, 1u, __ATOMIC_ACQ_REL);
            if (id == 0) {
                if (prev == 1u) batch_futex(&job->rem, 129, 1); /* wake id1 */
            } else {
                while (__atomic_load_n(&job->rem, __ATOMIC_ACQUIRE) != 0u)
                    batch_futex(&job->rem, 128, 1); /* wait for id0 pixel work */
                post_batch(job);
            }
        } else {
            /* Non-parallel batches (AUTO/RESCUE) are processed by worker 0 on
             * one core; worker 1 still consumes the slot and participates in
             * the completion count so its queue stays aligned with prod_idx. */
            if (id == 0) {
                for (int off = 0; off < (int)job->count; off += 4) {
                    int cnt = (int)job->count - off;
                    if (cnt > 4) cnt = 4;
                    pixel_batch(job, C, 0, CVBS_OUT_W, 0, CVBS_OUT_W, off, cnt);
                }
            }
            unsigned prev = __atomic_fetch_sub(&job->rem, 1u, __ATOMIC_ACQ_REL);
            if (prev == 1u) post_batch(job);
        }
        cons_idx2[id] = (cons_idx2[id] + 1u) % CVBS_BATCH_SLOTS;
        __atomic_fetch_sub(&batch_pending2[id], 1u, __ATOMIC_ACQ_REL);
        batch_futex(&batch_pending2[id], 129, 1); /* FUTEX_WAKE_PRIVATE */
    }
}

static __attribute__((used, noreturn)) void pixel_worker0(void) { pixel_worker_entry(0); }
static __attribute__((used, noreturn)) void pixel_worker1(void) { pixel_worker_entry(1); }

/* No libc, TLS or heap. The child enters with a fresh aligned stack. */
static __attribute__((naked)) long spawn_worker0(unsigned long flags, void *top)
{
    __asm__ volatile("mov x8, #220\n"
                     "svc 0\n"
                     "cbz x0, pixel_worker0\n"
                     "ret\n");
}
static __attribute__((naked)) long spawn_worker1(unsigned long flags, void *top)
{
    __asm__ volatile("mov x8, #220\n"
                     "svc 0\n"
                     "cbz x0, pixel_worker1\n"
                     "ret\n");
}

#ifdef ODJI_CVBS_PIN
static int bind_cpu(unsigned long mask)
{
    register unsigned long x0 __asm__("x0") = 0;
    register unsigned long x1 __asm__("x1") = sizeof(mask);
    register unsigned long x2 __asm__("x2") = (unsigned long)&mask;
    register unsigned long x8 __asm__("x8") = 122;
    __asm__ volatile("svc 0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x8) : "memory");
    return (int)x0;
}
#endif
int cvbs_start_worker(void)
{
    if (worker_enabled) return 1;
    prod_idx = 0U;
    cons_idx2[0] = cons_idx2[1] = 0U;
    batch_pending2[0] = batch_pending2[1] = 0U;
    nb_ctx_init_all();
    worker_count = 0;
    g_nb_worker_count = 1;
#ifdef ODJI_CVBS_PIN
    if (bind_cpu(2)) return 0;
#endif
    if (spawn_worker0(0x50f00, pixel_stack2[0] + sizeof pixel_stack2[0]) > 0) {
        worker_enabled = 1;
        worker_count = 1;
    }
    if (worker_enabled) {
#ifdef ODJI_CVBS_PIN
        if (bind_cpu(8) == 0) {
            if (spawn_worker1(0x50f00, pixel_stack2[1] + sizeof pixel_stack2[1]) > 0) {
                worker_count = 2;
                g_nb_worker_count = 2;
            }
        }
        (void)bind_cpu(1);
#else
        if (spawn_worker1(0x50f00, pixel_stack2[1] + sizeof pixel_stack2[1]) > 0) {
            worker_count = 2;
            g_nb_worker_count = 2;
        }
#endif
    } else {
#ifdef ODJI_CVBS_PIN
        (void)bind_cpu(1);
#endif
    }
    return worker_enabled;
}
#endif

static void submit_batch(void)
{
    cvbs_batch *job = &batches[prod_idx];
    if (!job->count) return;
#ifdef ODJI_CVBS_WORKER
    if (worker_enabled) {
        unsigned nw = (unsigned)g_nb_worker_count;
        job->parallel = (nw >= 2u && job->pq_mode == (int)CVBS_PQ_SHARP) ? 1 : 0;
        /* Always notify every worker for every batch so cons_idx2 stays in
         * lock-step with prod_idx across SHARP and AUTO/RESCUE mode switches. */
        unsigned active = nw;
        job->rem = active;
        for (unsigned id = 0; id < active; ++id) {
            __atomic_fetch_add(&batch_pending2[id], 1u, __ATOMIC_RELEASE);
            batch_futex(&batch_pending2[id], 129, 1);
        }
        unsigned next = (prod_idx + 1u) % CVBS_BATCH_SLOTS;
        for (;;) {
            int full = -1;
            unsigned full_p = 0;
            for (unsigned id = 0; id < active; ++id) {
                unsigned p = __atomic_load_n(&batch_pending2[id], __ATOMIC_ACQUIRE);
                if (p >= CVBS_BATCH_SLOTS) { full = (int)id; full_p = p; break; }
            }
            if (full < 0) break;
            batch_futex(&batch_pending2[full], 128, full_p);
        }
        prod_idx = next;
        batches[prod_idx].count = 0;
        return;
    }
#endif
    nb_ctx_init_all();
    for (int off = 0; off < (int)job->count; off += 4) {
        int cnt = (int)job->count - off;
        if (cnt > 4) cnt = 4;
        pixel_batch(job, &g_nb_ctx[0], 0, CVBS_OUT_W, 0, CVBS_OUT_W, off, cnt);
    }
    post_batch(job);
    job->count = 0;
    prod_idx = (prod_idx + 1u) % CVBS_BATCH_SLOTS;
    batches[prod_idx].count = 0;
}

static void drain_batches(void)
{
    submit_batch();
#ifdef ODJI_CVBS_WORKER
    if (worker_enabled) {
        unsigned nw = (unsigned)g_nb_worker_count;
        for (;;) {
            int busy = -1;
            unsigned busy_p = 0;
            for (unsigned id = 0; id < nw; ++id) {
                unsigned p = __atomic_load_n(&batch_pending2[id], __ATOMIC_ACQUIRE);
                if (p) { busy = (int)id; busy_p = p; break; }
            }
            if (busy < 0) break;
            batch_futex(&batch_pending2[busy], 128, busy_p);
        }
        /* Workers decrement pending after post_batch; wait until both are idle. */
    }
#endif
}

static void queue_row(fm_cvbs_demod_t *d, uint32_t *dst, float blank,
                      float scale, float bc, float bs, float gain, int flip,
                      int use_chroma, int row_y, uint32_t field_id)
{
    cvbs_batch *job = &batches[prod_idx];
    if (job->count > 0 && (job->pq_mode != (int)d->pq_mode || job->pq_level != d->pq_level)) {
        submit_batch();
        job = &batches[prod_idx];
    }
    unsigned k = job->count++;
    job->grid = d;
    job->pq_mode = (int)d->pq_mode;
    job->pq_level = d->pq_level;
    job->pq_snr_db = d->pq_snr_db;
    job->dst[k] = dst;
    job->blank[k] = blank;
    job->scale[k] = scale;
    job->bc[k] = bc;
    job->bs[k] = bs;
    job->gain[k] = gain;
    job->flip[k] = flip ? -1.0f : 1.0f;
    job->use_chroma[k] = (uint8_t)(use_chroma ? 1 : 0);
    job->row_y[k] = row_y;
    job->parity[k] = d->field_parity & 1;
    job->field_id[k] = field_id;
    for (int i = 0; i < d->px_min_len; ++i) job->samples[k][i] = d->line_buf[i];
    if (job->count == CVBS_BATCH_ROWS) submit_batch();
}
