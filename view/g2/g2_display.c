/*
 * mod_g2_video0 — Route C direct VIDEO0 hardware plane renderer for DJI Goggles 2 (ZV900).
 *
 * Uses the Ghidra-verified G2 HAL + libduml_fb.so symbols (see
 * findings/mods-and-ui/display-compositor-and-ui.md and
 * findings/sdr/g2-pigeon-analog-rx-and-display.md):
 *   - fb_pixfmt_get_id_by_name("DUSS_PIXFMT_YUV8_SP420_YUV") (NV12, id 2)
 *   - fb_mem_alloc_with_info(0, 2048, 1080, fmt, 1, 1, 0, &fb)
 *   - duss_hal_display_aquire_plane(inst, 6 (explicit), &plane=4)
 *   - duss_hal_display_plane_blending_set(inst, 4, &disp_blend_t)
 *   - odji_display_hook_push_direct(plane, &fb)  -> real duss_hal_display_push_frame
 *
 * Buffers three 1920x1080 NV12 ION frames with a 2048-byte row stride, scales
 * the live 640x360 ARGB canvas from /data/local/tmp/odji/sdr-canvas.shm, and
 * flips VIDEO0 (plane 4).  GRAP0 transparency is handled by mod_display_hook
 * (Mode 1 fullscreen).
 *
 * Why the 2048-byte stride: the G2 kernel requires a 256-byte aligned stride
 * and rejected a 1920-byte NV12 stride ("stride not aligned to 256: 1920").
 * fb_generate_frame_info() derives NV12 stride = width, so we request width
 * 2048 (allocating the full 2048*1080*3/2 ION buffer with stride 2048) and
 * then rewrite the frame's visible width to 1920.  This writes 3.3 MB per
 * full frame instead of 8.3 MB for ARGB8_I32.
 *
 * Tries fb_mem_alloc_with_info() first; stock dji_glasses does not always
 * initialise fb_ion in the modded launch path.  If the first allocation fails,
 * retry once after an on-demand fb_mem_init() (verified live: rc=0, VIDEO0 ran
 * for >80 s and through the full soak without the earlier app-exit issue).
 *
 * License: MIT. Original code for OpenDJI.
 */
#define _GNU_SOURCE
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdarg.h>
#include <unistd.h>
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/mman.h>
#include <time.h>
#include <dlfcn.h>
#if defined(__aarch64__)
#include <arm_neon.h>
#endif

#include "canvas_shm.h"
#include "tg_contract.h"
#include <sys/file.h>
#include <signal.h>
#include <linux/input.h>
#include <dirent.h>
#include <errno.h>
#include <poll.h>
#include <sys/wait.h>

#define G2V_OUT_W         1920u
#define G2V_OUT_H         1080u
#define G2V_OUT_STRIDE    ((G2V_OUT_W + 255u) & ~255u) /* 2048 B NV12 row stride */
#define G2V_PLANE_VIDEO0  4
#define G2V_FMT_NV12      2u
#define G2V_FMT_ARGB8_I32 20014u
#define G2V_NBUF          3
#define G2V_PAIR_ROWS     (ODJI_CANVAS_H / 2u)

#ifndef TG_LAYOUT_DATA
#define TG_G2_KEY_BUTTON_DEV "event0"
#define TG_G2_KEY_BUTTON_CODE 202
#endif
static char g2v_dir[256] = ".";
static char g2v_shm_path[320], g2v_disable_flag[320], g2v_strip_off_flag[320];
static char g2v_wide_flag[320], g2v_inplace_flag[320], g2v_pace_flag[320], g2v_log_path[320];
#define G2V_SHM_PATH      g2v_shm_path
#define G2V_DISABLE_FLAG  g2v_disable_flag
#define G2V_STRIP_OFF_FLAG g2v_strip_off_flag
#define G2V_WIDE_FLAG     g2v_wide_flag
#define G2V_INPLACE_FLAG  g2v_inplace_flag
#define G2V_PACE_FLAG     g2v_pace_flag
#define G2V_LOG_PATH      g2v_log_path

/* Exact duss_hal_display_plane_blending_set config, from /system/bin/test_disp
 * and tinkerglass mods/pcdisplay/bridge/dispout.c (24 bytes, packed). */
typedef struct __attribute__((packed)) {
    uint8_t  enable;          /* 0x00 */
    uint8_t  glb_alpha_en;    /* 0x01 */
    uint8_t  pre_blend;       /* 0x02 */
    uint8_t  _pad0;           /* 0x03 */
    uint32_t glb_alpha_val;   /* 0x04 */
    uint8_t  alg;             /* 0x08 */
    uint8_t  order;           /* 0x09: 0=VIDEO0, 1=GRAP1, 2=GRAP0 */
    uint8_t  _pad1[2];        /* 0x0a */
    uint32_t pos;             /* 0x0c: 0 = free h/v offset */
    int32_t  hoffset;         /* 0x10 */
    int32_t  voffset;         /* 0x14 */
} g2v_disp_blend_t;
_Static_assert(sizeof(g2v_disp_blend_t) == 24, "disp_blend_t must be 24 bytes");
_Static_assert(offsetof(g2v_disp_blend_t, glb_alpha_val) == 0x04, "blend offset");
_Static_assert(offsetof(g2v_disp_blend_t, order) == 0x09, "blend offset");
_Static_assert(offsetof(g2v_disp_blend_t, pos) == 0x0c, "blend offset");
_Static_assert(offsetof(g2v_disp_blend_t, hoffset) == 0x10, "blend offset");
_Static_assert(offsetof(g2v_disp_blend_t, voffset) == 0x14, "blend offset");

static inline g2v_disp_blend_t g2v_video0_blend_cfg(void)
{
    g2v_disp_blend_t b;
    memset(&b, 0, sizeof b);
    b.enable        = 1;
    b.glb_alpha_en  = 1;
    b.glb_alpha_val = 255;
    b.alg           = 0;
    b.order         = 0;
    b.pos           = 0;
    b.hoffset       = 0;
    b.voffset       = 0;
    return b;
}

/* Exact 3x full-screen upscale: 640x360 -> 1920x1080 ARGB8888.
 * Kept as the baseline for host equivalence tests. VIDEO0 uses NV12. */
void g2v_scale_3x_argb(uint32_t *dst, const uint32_t *src)
{
    if (!dst || !src) return;
    for (uint32_t y = 0; y < ODJI_CANVAS_H; y++) {
        const uint32_t *srow = src + (size_t)y * ODJI_CANVAS_W;
        uint32_t *d0 = dst + (size_t)(y * 3u) * G2V_OUT_W;
        uint32_t *d1 = d0 + G2V_OUT_W;
        uint32_t *d2 = d1 + G2V_OUT_W;
        for (uint32_t x = 0; x < ODJI_CANVAS_W; x++) {
            uint32_t p = srow[x] | 0xFF000000u;
            uint32_t dx = x * 3u;
            d0[dx] = p; d0[dx + 1u] = p; d0[dx + 2u] = p;
            d1[dx] = p; d1[dx + 1u] = p; d1[dx + 2u] = p;
            d2[dx] = p; d2[dx + 1u] = p; d2[dx + 2u] = p;
        }
    }
}

#if !defined(__aarch64__)
static inline uint8_t g2v_clamp_u8(int v, int lo, int hi)
{
    if (v < lo) return (uint8_t)lo;
    if (v > hi) return (uint8_t)hi;
    return (uint8_t)v;
}

static inline uint8_t g2v_y_bt709(int r, int g, int b)
{
    int y = 16 + ((47 * r + 157 * g + 16 * b + 128) >> 8);
    return g2v_clamp_u8(y, 16, 235);
}

static inline void g2v_uv_bt709_sum(int sr, int sg, int sb,
                                    uint8_t *cb, uint8_t *cr)
{
    int u = (131584 - 26 * sr - 86 * sg + 112 * sb) >> 10;
    int v = (131584 + 112 * sr - 102 * sg - 10 * sb) >> 10;
    *cb = g2v_clamp_u8(u, 16, 240);
    *cr = g2v_clamp_u8(v, 16, 240);
}

/* 3x centred luma interpolation with flat-field-exact rounded-halving
 * averages for vertical (3/4 centre + 1/4 neighbour) and a clamped 4-tap
 * Catmull-Rom horizontal cubic:
 *   - luma horizontal: (25*centre + 11*near - 3*opposite - 1*far)/32
 *     (Catmull-Rom weights 7/9, 1/3, -2/27, -1/27 approximated in /32),
 *     then clamped to the two adjacent source values so it never overshoots
 *     or rings; flat fields satisfy (32c+16)>>5 == c;
 *   - luma vertical:   3/4 centre + 1/4 neighbour, two VRHADD averages;
 *   - chroma:          unchanged baseline 2x2 pair expansion (nearest 3x).
 * The centre output sample/column/row remains the exact source value, so the
 * 3x grid and phase match the previous nearest-neighbour path. */
static inline uint8_t g2v_hadd_u8(uint8_t a, uint8_t b)
{
    return (uint8_t)(((unsigned)a + (unsigned)b + 1u) >> 1);
}

static inline uint8_t g2v_hclamp_u8(int v, uint8_t a, uint8_t b)
{
    int lo = a < b ? a : b, hi = a > b ? a : b;
    if (v < lo) v = lo;
    if (v > hi) v = hi;
    return (uint8_t)v;
}

static inline uint8_t g2v_hcubic_u8(uint8_t cur, uint8_t near, uint8_t opp,
                                    uint8_t far)
{
    int v = 25 * (int)cur + 11 * (int)near - 3 * (int)opp - (int)far;
    int q = (v + 16) >> 5;
    return g2v_hclamp_u8(q, cur, near);
}

static void g2v_scale_y_row_scalar(const uint32_t *s, uint8_t *row)
{
    uint8_t ytmp[ODJI_CANVAS_W];
    for (uint32_t x = 0; x < ODJI_CANVAS_W; x++) {
        uint32_t p = s[x];
        ytmp[x] = g2v_y_bt709((int)((p >> 16) & 0xffu),
                              (int)((p >> 8) & 0xffu),
                              (int)(p & 0xffu));
    }
    for (uint32_t x = 0; x < ODJI_CANVAS_W; x++) {
        uint8_t cur = ytmp[x];
        uint8_t prev = ytmp[x ? x - 1u : 0u];
        uint8_t prev2 = ytmp[(x >= 2u) ? x - 2u : 0u];
        uint8_t next = ytmp[(x + 1u < ODJI_CANVAS_W) ? x + 1u
                                                      : ODJI_CANVAS_W - 1u];
        uint8_t next2 = ytmp[(x + 2u < ODJI_CANVAS_W) ? x + 2u
                                                       : ODJI_CANVAS_W - 1u];
        uint8_t left = g2v_hcubic_u8(cur, prev, next, prev2);
        uint8_t right = g2v_hcubic_u8(cur, next, prev, next2);
        row[3u * x] = left;
        row[3u * x + 1u] = cur;
        row[3u * x + 2u] = right;
    }
}

static void g2v_scale_uv_row_scalar(const uint32_t *r0, const uint32_t *r1,
                                    uint8_t *urow)
{
    uint8_t pairs[ODJI_CANVAS_W]; /* 320 interleaved U,V pairs */
    for (uint32_t x = 0; x < ODJI_CANVAS_W; x += 2u) {
        uint32_t p00 = r0[x], p01 = r0[x + 1u];
        uint32_t p10 = r1[x], p11 = r1[x + 1u];
        int sr = (int)(((p00 >> 16) & 0xffu) + ((p01 >> 16) & 0xffu) +
                       ((p10 >> 16) & 0xffu) + ((p11 >> 16) & 0xffu));
        int sg = (int)(((p00 >>  8) & 0xffu) + ((p01 >>  8) & 0xffu) +
                       ((p10 >>  8) & 0xffu) + ((p11 >>  8) & 0xffu));
        int sb = (int)((p00 & 0xffu) + (p01 & 0xffu) +
                       (p10 & 0xffu) + (p11 & 0xffu));
        uint8_t cb, cr;
        g2v_uv_bt709_sum(sr, sg, sb, &cb, &cr);
        pairs[x] = cb;
        pairs[x + 1u] = cr;
    }
    const uint32_t n = ODJI_CANVAS_W / 2u;
    for (uint32_t c = 0; c < n; c++) {
        uint32_t p = 2u * c;
        uint8_t *d = urow + 6u * c;
        d[0] = pairs[p];
        d[1] = pairs[p + 1u];
        d[2] = pairs[p];
        d[3] = pairs[p + 1u];
        d[4] = pairs[p];
        d[5] = pairs[p + 1u];
    }
}

/* Vertical luma blend: p = 3/4 a + 1/4 b, q = 1/4 a + 3/4 b. */
static void g2v_vblend25_scalar(const uint8_t *a, const uint8_t *b,
                                uint8_t *prow, uint8_t *qrow)
{
    for (uint32_t i = 0; i < G2V_OUT_W; i++) {
        uint8_t avg = g2v_hadd_u8(a[i], b[i]);
        prow[i] = g2v_hadd_u8(a[i], avg);
        qrow[i] = g2v_hadd_u8(b[i], avg);
    }
}

static void g2v_scale_luma_plane_scalar(const uint32_t *src, uint8_t *dy,
                                        uint32_t ys, uint32_t y0, uint32_t y1)
{
    uint8_t rowA[G2V_OUT_W] __attribute__((aligned(64)));
    uint8_t rowB[G2V_OUT_W] __attribute__((aligned(64)));
    uint8_t *cur = rowA, *nxt = rowB;
    g2v_scale_y_row_scalar(src + (size_t)y0 * ODJI_CANVAS_W, cur);
    memcpy(dy + (size_t)(3u * y0 + 1u) * ys, cur, G2V_OUT_W);
    if (y0 == 0u) {
        memcpy(dy, cur, G2V_OUT_W);
    } else {
        g2v_scale_y_row_scalar(src + (size_t)(y0 - 1u) * ODJI_CANVAS_W, nxt);
        g2v_vblend25_scalar(nxt, cur,
                            dy + (size_t)(3u * y0 - 1u) * ys,
                            dy + (size_t)(3u * y0) * ys);
    }
    for (uint32_t z = y0; z < y1; z++) {
        uint8_t *prow = dy + (size_t)(3u * z + 2u) * ys;
        if (z + 1u < ODJI_CANVAS_H) {
            g2v_scale_y_row_scalar(src + (size_t)(z + 1u) * ODJI_CANVAS_W, nxt);
            if (z + 1u < y1)
                memcpy(dy + (size_t)(3u * (z + 1u) + 1u) * ys, nxt, G2V_OUT_W);
            g2v_vblend25_scalar(cur, nxt, prow,
                                dy + (size_t)(3u * z + 3u) * ys);
        } else {
            memcpy(prow, cur, G2V_OUT_W);
        }
        uint8_t *t = cur; cur = nxt; nxt = t;
    }
}
#endif

#if defined(__aarch64__)
static void g2v_scale_wide_rows(uint8_t *dy, uint8_t *duv, uint32_t ys,
                                uint32_t us, const uint32_t *src,
                                uint32_t row0, uint32_t row1);
#endif

/* 640x360 ARGB (0x00RRGGBB) -> 1920x1080 NV12, BT.709 limited range.
 * The canvas already holds the NTSC 240-row or PAL 288-row field resampled
 * to 360 rows by fm_cvbs_blit_640x360, so every canvas row is active.
 * Scale canvas rows [row0, row1) to NV12 with 3x centred luma interpolation
 * (clamped 4-tap cubic horizontal, 3/4-1/4 vertical) and baseline nearest
 * chroma pair expansion.  Bounds are expanded to complete 2-row chroma pairs
 * so a strip boundary can never split a UV pair.  Luma writes one halo row
 * above/below the requested range for continuous rolling-strip joins; UV
 * output rows outside the expanded range are left untouched.
 */
void g2v_scale_3x_nv12_rows(uint8_t *dst_y, uint8_t *dst_uv,
                            uint32_t y_stride, uint32_t uv_stride,
                            const uint32_t *src,
                            uint32_t row0, uint32_t row1)
{
    if (!dst_y || !dst_uv || !src) return;
    if (y_stride < G2V_OUT_W) y_stride = G2V_OUT_W;
    if (uv_stride < G2V_OUT_W) uv_stride = G2V_OUT_W;
    if (row0 >= ODJI_CANVAS_H || row1 == 0u || row1 <= row0) return;
    if (row1 > ODJI_CANVAS_H) row1 = ODJI_CANVAS_H;
    row0 &= ~1u;
    row1 = (row1 + 1u) & ~1u;
    if (row1 > ODJI_CANVAS_H) row1 = ODJI_CANVAS_H;

#if defined(__aarch64__)
    g2v_scale_wide_rows(dst_y, dst_uv, y_stride, uv_stride, src, row0, row1);
#else
    g2v_scale_luma_plane_scalar(src, dst_y, y_stride, row0, row1);
    uint8_t urow[G2V_OUT_W] __attribute__((aligned(64)));
    for (uint32_t y = row0; y < row1; y += 2u) {
        const uint32_t *r0 = src + (size_t)y * ODJI_CANVAS_W;
        const uint32_t *r1 = r0 + ODJI_CANVAS_W;
        g2v_scale_uv_row_scalar(r0, r1, urow);
        uint8_t *d = dst_uv + (size_t)(y / 2u) * 3u * uv_stride;
        memcpy(d, urow, G2V_OUT_W);
        memcpy(d + uv_stride, urow, G2V_OUT_W);
        memcpy(d + 2u * uv_stride, urow, G2V_OUT_W);
    }
#endif
}

void g2v_scale_3x_nv12(uint8_t *dst_y, uint8_t *dst_uv,
                       uint32_t y_stride, uint32_t uv_stride,
                       const uint32_t *src)
{
    g2v_scale_3x_nv12_rows(dst_y, dst_uv, y_stride, uv_stride, src,
                           0u, ODJI_CANVAS_H);
}

#if defined(__aarch64__)
/* Divide the even chroma coefficients by two. Each side is <= 56*1020
 * before subtraction. UHSUB halves the widened difference before narrowing,
 * so its signed result fits [-28560,28560]. Rounding after that floor gives
 * exactly (pos - neg + 256) >> 9, including negative ties. */
static inline uint8x8_t g2v_chroma8(uint16x8_t pos, uint16x8_t neg)
{
    int16x8_t half = vreinterpretq_s16_u16(vhsubq_u16(pos, neg));
    return vadd_u8(vreinterpret_u8_s8(vrshrn_n_s16(half, 8)), vdup_n_u8(128));
}

/* The BT.709 luma coefficients sum to 220. The unsigned product sum is
 * at most 56100, so rounding and adding 16 already gives [16,235]. */
static inline uint8x16_t g2v_y16_bgr(uint8x16_t b, uint8x16_t g, uint8x16_t r)
{
    uint16x8_t lo = vmull_u8(vget_low_u8(b), vdup_n_u8(16));
    uint16x8_t hi = vmull_high_u8(b, vdupq_n_u8(16));
    lo = vmlal_u8(lo, vget_low_u8(g), vdup_n_u8(157));
    hi = vmlal_high_u8(hi, g, vdupq_n_u8(157));
    lo = vmlal_u8(lo, vget_low_u8(r), vdup_n_u8(47));
    hi = vmlal_high_u8(hi, r, vdupq_n_u8(47));
    return vaddq_u8(vrshrn_high_n_u16(vrshrn_n_u16(lo, 8), hi, 8),
                    vdupq_n_u8(16));
}

static inline void g2v_deint16(const uint32_t *s,
                               uint8x16_t *b, uint8x16_t *g, uint8x16_t *r)
{
    const uint8_t *p = (const uint8_t *)s;
    uint8x16_t v0 = vld1q_u8(p);
    uint8x16_t v1 = vld1q_u8(p + 16);
    uint8x16_t v2 = vld1q_u8(p + 32);
    uint8x16_t v3 = vld1q_u8(p + 48);
    uint8x16_t e01 = vuzp1q_u8(v0, v1), o01 = vuzp2q_u8(v0, v1);
    uint8x16_t e23 = vuzp1q_u8(v2, v3), o23 = vuzp2q_u8(v2, v3);
    *b = vuzp1q_u8(e01, e23);
    *r = vuzp2q_u8(e01, e23);
    *g = vuzp1q_u8(o01, o23);
}

static inline void g2v_expand48(uint8x16_t p, uint8x16_t *o0,
                                uint8x16_t *o1, uint8x16_t *o2,
                                const uint8_t idx[48])
{
    *o0 = vqtbl1q_u8(p, vld1q_u8(idx));
    *o1 = vqtbl1q_u8(p, vld1q_u8(idx + 16));
    *o2 = vqtbl1q_u8(p, vld1q_u8(idx + 32));
}

static inline void g2v_copy3_rows(uint8_t *d, uint32_t stride,
                                  const uint8_t *row, uint32_t bytes)
{
    memcpy(d, row, bytes);
    memcpy(d + stride, row, bytes);
    memcpy(d + 2u * stride, row, bytes);
}

static inline void g2v_copy1_row(uint8_t *d, const uint8_t *row, uint32_t bytes)
{
    memcpy(d, row, bytes);
}

static const uint8_t g2v_uvi[48] = {
    0,8,0,8,0,8, 1,9,1,9,1,9, 2,10,2,10,2,10, 3,11,3,11,3,11,
    4,12,4,12,4,12, 5,13,5,13,5,13, 6,14,6,14,6,14, 7,15,7,15,7,15
};

/* Clamped 4-tap Catmull-Rom /32 cubic, bit-identical to the scalar path:
 *   q = clamp((25*cur + 11*near - 3*opp - far + 16) >> 5,
 *             min(cur, near), max(cur, near)).
 * A 1024 bias keeps the uint16 sum non-negative; the clamp to [1008, 9199]
 * bounds q to [0, 255] before the truncating >>5 narrow. */
static inline uint8x16_t g2v_hcubic_16(uint8x16_t cur, uint8x16_t near,
                                       uint8x16_t opp, uint8x16_t far)
{
    int16x8_t cl = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(cur)));
    int16x8_t ch = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(cur)));
    int16x8_t nl = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(near)));
    int16x8_t nh = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(near)));
    int16x8_t ol = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(opp)));
    int16x8_t oh = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(opp)));
    int16x8_t fl = vreinterpretq_s16_u16(vmovl_u8(vget_low_u8(far)));
    int16x8_t fh = vreinterpretq_s16_u16(vmovl_u8(vget_high_u8(far)));
    int16x8_t vlo = vmulq_n_s16(cl, 25);
    vlo = vmlaq_n_s16(vlo, nl, 11);
    vlo = vmlsq_n_s16(vlo, ol, 3);
    vlo = vmlsq_n_s16(vlo, fl, 1);
    int16x8_t vhi = vmulq_n_s16(ch, 25);
    vhi = vmlaq_n_s16(vhi, nh, 11);
    vhi = vmlsq_n_s16(vhi, oh, 3);
    vhi = vmlsq_n_s16(vhi, fh, 1);
    uint8x8_t qlo = vqrshrun_n_s16(vlo, 5);
    uint8x16_t q = vqrshrun_high_n_s16(qlo, vhi, 5);
    uint8x16_t lo_pair = vminq_u8(cur, near);
    uint8x16_t hi_pair = vmaxq_u8(cur, near);
    return vminq_u8(vmaxq_u8(q, lo_pair), hi_pair);
}
static inline uint8x16_t g2v_conv_y16(const uint32_t *s)
{
    uint8x16_t b, g, r;
    g2v_deint16(s, &b, &g, &r);
    return g2v_y16_bgr(b, g, r);
}

/* One source row -> 1920-byte horizontally interpolated luma row.  Also
 * writes the centre output row directly, avoiding a separate 1920-byte copy;
 * the stack row buffer is used for the vertical 3/4-1/4 blends with its two
 * neighbours. */
static inline void g2v_scale_y_row_neon_out(const uint32_t *s, uint8_t *row,
                                            uint8_t *out)
{
    uint8x16_t cur = g2v_conv_y16(s);
    uint8x16_t prev = vdupq_n_u8(vgetq_lane_u8(cur, 0));
    for (uint32_t x = 0; x < ODJI_CANVAS_W - 16u; x += 16u) {
        uint8x16_t nxt = g2v_conv_y16(s + x + 16u);
        uint8x16_t leftn = vextq_u8(prev, cur, 15);
        uint8x16_t left2 = vextq_u8(prev, cur, 14);
        uint8x16_t rightn = vextq_u8(cur, nxt, 1);
        uint8x16_t right2 = vextq_u8(cur, nxt, 2);
        uint8x16_t left = g2v_hcubic_16(cur, leftn, rightn, left2);
        uint8x16_t right = g2v_hcubic_16(cur, rightn, leftn, right2);
        uint8x16x3_t o = {{ left, cur, right }};
        vst3q_u8(row + 3u * x, o);
        vst3q_u8(out + 3u * x, o);
        prev = cur;
        cur = nxt;
    }
    {
        uint32_t x = ODJI_CANVAS_W - 16u;
        uint8x16_t nxt = vdupq_n_u8(vgetq_lane_u8(cur, 15));
        uint8x16_t leftn = vextq_u8(prev, cur, 15);
        uint8x16_t left2 = vextq_u8(prev, cur, 14);
        uint8x16_t rightn = vextq_u8(cur, nxt, 1);
        uint8x16_t right2 = vextq_u8(cur, nxt, 2);
        uint8x16_t left = g2v_hcubic_16(cur, leftn, rightn, left2);
        uint8x16_t right = g2v_hcubic_16(cur, rightn, leftn, right2);
        uint8x16x3_t o = {{ left, cur, right }};
        vst3q_u8(row + 3u * x, o);
        vst3q_u8(out + 3u * x, o);
    }
}

/* One source row -> 1920-byte horizontally interpolated luma row. */
static inline void g2v_scale_y_row_neon(const uint32_t *s, uint8_t *row)
{
    uint8x16_t cur = g2v_conv_y16(s);
    uint8x16_t prev = vdupq_n_u8(vgetq_lane_u8(cur, 0));
    for (uint32_t x = 0; x < ODJI_CANVAS_W - 16u; x += 16u) {
        uint8x16_t nxt = g2v_conv_y16(s + x + 16u);
        uint8x16_t leftn = vextq_u8(prev, cur, 15);
        uint8x16_t left2 = vextq_u8(prev, cur, 14);
        uint8x16_t rightn = vextq_u8(cur, nxt, 1);
        uint8x16_t right2 = vextq_u8(cur, nxt, 2);
        uint8x16_t left = g2v_hcubic_16(cur, leftn, rightn, left2);
        uint8x16_t right = g2v_hcubic_16(cur, rightn, leftn, right2);
        uint8x16x3_t o = {{ left, cur, right }};
        vst3q_u8(row + 3u * x, o);
        prev = cur;
        cur = nxt;
    }
    {
        uint32_t x = ODJI_CANVAS_W - 16u;
        uint8x16_t nxt = vdupq_n_u8(vgetq_lane_u8(cur, 15));
        uint8x16_t leftn = vextq_u8(prev, cur, 15);
        uint8x16_t left2 = vextq_u8(prev, cur, 14);
        uint8x16_t rightn = vextq_u8(cur, nxt, 1);
        uint8x16_t right2 = vextq_u8(cur, nxt, 2);
        uint8x16_t left = g2v_hcubic_16(cur, leftn, rightn, left2);
        uint8x16_t right = g2v_hcubic_16(cur, rightn, leftn, right2);
        uint8x16x3_t o = {{ left, cur, right }};
        vst3q_u8(row + 3u * x, o);
    }
}

/* Vertical luma blend: prow = 3/4 a + 1/4 b, qrow = 1/4 a + 3/4 b.
 * 64 bytes (one cache line) of each row are written contiguously per step so
 * both uncached destination row streams stay write-combining friendly. */
static inline void g2v_vblend25_neon(const uint8_t *a, const uint8_t *b,
                                     uint8_t *prow, uint8_t *qrow)
{
    _Static_assert(G2V_OUT_W % 64u == 0u, "blend width");
    for (uint32_t i = 0; i < G2V_OUT_W; i += 64u) {
        uint8x16x2_t va0 = vld1q_u8_x2(a + i);
        uint8x16x2_t va1 = vld1q_u8_x2(a + i + 32u);
        uint8x16x2_t vb0 = vld1q_u8_x2(b + i);
        uint8x16x2_t vb1 = vld1q_u8_x2(b + i + 32u);
        uint8x16_t avg0 = vrhaddq_u8(va0.val[0], vb0.val[0]);
        uint8x16_t avg1 = vrhaddq_u8(va0.val[1], vb0.val[1]);
        uint8x16_t avg2 = vrhaddq_u8(va1.val[0], vb1.val[0]);
        uint8x16_t avg3 = vrhaddq_u8(va1.val[1], vb1.val[1]);
        uint8x16x2_t p0 = {{
            vrhaddq_u8(va0.val[0], avg0), vrhaddq_u8(va0.val[1], avg1)
        }};
        uint8x16x2_t p1 = {{
            vrhaddq_u8(va1.val[0], avg2), vrhaddq_u8(va1.val[1], avg3)
        }};
        vst1q_u8_x2(prow + i, p0);
        vst1q_u8_x2(prow + i + 32u, p1);
        uint8x16x2_t q0 = {{
            vrhaddq_u8(vb0.val[0], avg0), vrhaddq_u8(vb0.val[1], avg1)
        }};
        uint8x16x2_t q1 = {{
            vrhaddq_u8(vb1.val[0], avg2), vrhaddq_u8(vb1.val[1], avg3)
        }};
        vst1q_u8_x2(qrow + i, q0);
        vst1q_u8_x2(qrow + i + 32u, q1);
    }
}

/* Wide NV12 path: row-buffered NEON luma conversion with 3x centred clamped
 * cubic horizontal / 3/4-1/4 vertical luma interpolation and fused centre-row
 * store, plus baseline 2-row chroma pair
 * expansion.  Vertical luma blends read one row outside the dirty range and
 * write one halo output row above/below it so adjacent rolling-strip bands
 * join continuously; all stores stay within the visible 1920 columns and
 * never touch the 2048-byte ION row padding. */
static void g2v_scale_wide_rows(uint8_t *dy, uint8_t *duv, uint32_t ys,
                                uint32_t us, const uint32_t *src,
                                uint32_t row0, uint32_t row1)
{
    if (!dy || !duv || !src) return;
    if (ys < G2V_OUT_W) ys = G2V_OUT_W;
    if (us < G2V_OUT_W) us = G2V_OUT_W;
    if (row0 >= ODJI_CANVAS_H || row1 == 0u || row1 <= row0) return;
    if (row1 > ODJI_CANVAS_H) row1 = ODJI_CANVAS_H;
    row0 &= ~1u;
    row1 = (row1 + 1u) & ~1u;
    if (row1 > ODJI_CANVAS_H) row1 = ODJI_CANVAS_H;
    _Static_assert(ODJI_CANVAS_W % 16 == 0 && ODJI_CANVAS_H % 2 == 0, "row geometry");

    uint8_t rowA[G2V_OUT_W] __attribute__((aligned(64)));
    uint8_t rowB[G2V_OUT_W] __attribute__((aligned(64)));
    uint8_t *cur = rowA, *nxt = rowB;
    g2v_scale_y_row_neon_out(src + (size_t)row0 * ODJI_CANVAS_W, cur,
                             dy + (size_t)(3u * row0 + 1u) * ys);
    if (row0 == 0u) {
        g2v_copy1_row(dy, cur, G2V_OUT_W);
    } else {
        g2v_scale_y_row_neon(src + (size_t)(row0 - 1u) * ODJI_CANVAS_W, nxt);
        g2v_vblend25_neon(nxt, cur,
                          dy + (size_t)(3u * row0 - 1u) * ys,
                          dy + (size_t)(3u * row0) * ys);
    }
    for (uint32_t z = row0; z < row1; z++) {
        uint8_t *prow = dy + (size_t)(3u * z + 2u) * ys;
        if (z + 1u < ODJI_CANVAS_H) {
            if (z + 1u < row1)
                g2v_scale_y_row_neon_out(src + (size_t)(z + 1u) * ODJI_CANVAS_W,
                                         nxt,
                                         dy + (size_t)(3u * (z + 1u) + 1u) * ys);
            else
                g2v_scale_y_row_neon(src + (size_t)(z + 1u) * ODJI_CANVAS_W, nxt);
            uint8_t *qrow = dy + (size_t)(3u * z + 3u) * ys;
            g2v_vblend25_neon(cur, nxt, prow, qrow);
        } else {
            g2v_copy1_row(prow, cur, G2V_OUT_W);
        }
        uint8_t *t = cur; cur = nxt; nxt = t;
    }

    uint8_t urow[G2V_OUT_W] __attribute__((aligned(64)));
    uint16x8_t hb[ODJI_CANVAS_W / 16u];
    uint16x8_t hg[ODJI_CANVAS_W / 16u];
    uint16x8_t hr[ODJI_CANVAS_W / 16u];
    for (uint32_t y = row0; y < row1; y += 2u) {
        const uint32_t *sa = src + (size_t)y * ODJI_CANVAS_W;
        const uint32_t *sb = sa + ODJI_CANVAS_W;
        for (uint32_t x = 0, j = 0; x < ODJI_CANVAS_W; x += 16u, j++) {
            uint8x16_t b, g, r;
            g2v_deint16(sa + x, &b, &g, &r);
            hb[j] = vpaddlq_u8(b);
            hg[j] = vpaddlq_u8(g);
            hr[j] = vpaddlq_u8(r);
        }
        for (uint32_t x = 0, j = 0; x < ODJI_CANVAS_W; x += 16u, j++) {
            uint8x16_t b, g, r;
            g2v_deint16(sb + x, &b, &g, &r);
            uint16x8_t sb2 = vaddq_u16(hb[j], vpaddlq_u8(b));
            uint16x8_t sg2 = vaddq_u16(hg[j], vpaddlq_u8(g));
            uint16x8_t sr2 = vaddq_u16(hr[j], vpaddlq_u8(r));
            uint8x8_t u = g2v_chroma8(vmulq_n_u16(sb2, 56),
                                      vmlaq_n_u16(vmulq_n_u16(sr2, 13), sg2, 43));
            uint8x8_t v = g2v_chroma8(vmulq_n_u16(sr2, 56),
                                      vmlaq_n_u16(vmulq_n_u16(sb2, 5), sg2, 51));
            uint8x16_t o0, o1, o2;
            g2v_expand48(vcombine_u8(u, v), &o0, &o1, &o2, g2v_uvi);
            uint8_t *d = urow + 3u * x;
            vst1q_u8(d, o0);
            vst1q_u8(d + 16, o1);
            vst1q_u8(d + 32, o2);
        }
        g2v_copy3_rows(duv + (size_t)(y / 2u) * 3u * us, us, urow, G2V_OUT_W);
    }
}
static void g2v_scale_wide(uint8_t *dy, uint8_t *duv, uint32_t ys, uint32_t us,
                           const uint32_t *src)
{
    g2v_scale_wide_rows(dy, duv, ys, us, src, 0u, ODJI_CANVAS_H);
}
#endif

/* Pure rolling-strip merge helper (host-testable): copy the covered rows of
 * one validated band into the persistent shadow canvas and mark the affected
 * even-row pairs dirty.  Returns the number of covered canvas rows copied, or
 * -1 for invalid descriptor geometry/coverage. */
int g2v_merge_strip_band(uint32_t *shadow, uint64_t *pair_ver, uint64_t *gen,
                         const odji_canvas_strip_band_t *desc,
                         const uint32_t *stage_rows)
{
    if (!shadow || !pair_ver || !gen || !desc || !stage_rows) return -1;
    if (desc->row0 >= desc->row1 || desc->row1 > ODJI_CANVAS_H) return -1;
    uint32_t nrows = desc->row1 - desc->row0;
    if (nrows > ODJI_CANVAS_STRIP_MAX_ROWS) return -1;
    uint32_t copied = 0;
    uint64_t next_gen = 0;
    for (uint32_t y = desc->row0; y < desc->row1; y++) {
        uint32_t bit = y - desc->row0;
        if (!(desc->coverage[bit >> 5] & (1u << (bit & 31u)))) continue;
        if (!next_gen) next_gen = ++(*gen);
        memcpy(&shadow[(size_t)y * ODJI_CANVAS_W],
               &stage_rows[(size_t)bit * ODJI_CANVAS_W],
               ODJI_CANVAS_W * sizeof(uint32_t));
        pair_ver[y >> 1] = next_gen;
        copied++;
    }
    return (int)copied;
}

/* Pure buffer-ledger helper: find the next contiguous set of canvas row pairs
 * whose master generation differs from the candidate buffer's ledger.  Returns
 * 1 and a [k0, k1) pair run, or 0 when the buffer is fully caught up. */
int g2v_ledger_next_dirty(const uint64_t *buf_ver, const uint64_t *master_ver,
                          uint32_t start, uint32_t *k0, uint32_t *k1)
{
    if (!buf_ver || !master_ver || !k0 || !k1) return 0;
    uint32_t k = start;
    while (k < G2V_PAIR_ROWS && buf_ver[k] == master_ver[k]) k++;
    if (k >= G2V_PAIR_ROWS) return 0;
    uint32_t a = k;
    while (k < G2V_PAIR_ROWS && buf_ver[k] != master_ver[k]) k++;
    *k0 = a;
    *k1 = k;
    return 1;
}

/* Pure panel-pacing helpers (host-testable): clamp the measured vsync period
 * and report whether `now_us` is inside the pre-vsync commit window
 * [next_vsync - lead_us, next_vsync).  No pacing data falls back to "due". */
uint32_t g2v_period_est_us(uint64_t avg_us)
{
    /* G2 native panel timing: 237.6 MHz / (2135 x 1112) = 100.079 Hz (9.992 ms). */
    if (avg_us < 8000ULL || avg_us > 25000ULL) return 9992u;
    return (uint32_t)avg_us;
}

int g2v_pace_ready(uint64_t now_us, uint64_t last_vsync_us, uint32_t period_us,
                   uint32_t lead_us, uint32_t guard_us)
{
    if (!last_vsync_us || !period_us || !lead_us) return 1;
    if (lead_us + guard_us >= period_us) {
        uint32_t lim = period_us / 2u;
        lead_us = lim > guard_us ? lim - guard_us : 0u;
    }
    if (now_us > last_vsync_us + 2ULL * (uint64_t)period_us) return 1;
    uint64_t next = last_vsync_us + (uint64_t)period_us;
    uint64_t deadline = next > (uint64_t)guard_us
                            ? next - (uint64_t)guard_us : 0ULL;
    uint64_t start = deadline > (uint64_t)lead_us
                         ? deadline - (uint64_t)lead_us : 0ULL;
    return now_us >= start && now_us < deadline;
}

/* Recent panel period as a 1/16 us fixed-point average of vsync intervals.
 * The lifetime mean used before never followed a panel-mode change (9.992 ms
 * and 16.685 ms were both seen in one process) and kept every callback pause
 * for good.  One odd interval (a missed callback) is ignored; two that agree
 * with each other restart the average. */
uint32_t g2v_period_track(uint32_t avg_q4, uint32_t prev_dt_us, uint32_t dt_us)
{
    if (dt_us < 8000u || dt_us > 25000u) return avg_q4;
    if (!avg_q4) return dt_us << 4;
    uint32_t cur = avg_q4 >> 4;
    uint32_t dev = dt_us > cur ? dt_us - cur : cur - dt_us;
    if (dev * 8u > cur) {
        uint32_t d2 = dt_us > prev_dt_us ? dt_us - prev_dt_us : prev_dt_us - dt_us;
        return (d2 * 32u <= dt_us) ? (dt_us << 4) : avg_q4;
    }
    return (uint32_t)((int32_t)avg_q4 +
                      (((int32_t)(dt_us << 4) - (int32_t)avg_q4) >> 3));
}

/* Estimated wait from a push to the vsync that shows the frame.  The
 * frame-update IRQ takes the newest queued frame guard_us before vsync
 * (500 us on G2, by static analysis), so a later push waits one more period.
 * This is arithmetic on the callback time, not a measurement of the panel. */
uint32_t g2v_latch_wait_us(uint32_t since_vsync_us, uint32_t period_us,
                           uint32_t guard_us)
{
    if (!period_us) return 0u;
    uint32_t to_next = period_us - (since_vsync_us % period_us);
    return to_next > guard_us ? to_next : to_next + period_us;
}

/* Row-range ARGB8888 scaler for VIDEO0.  G2 kernel requires a 256-byte
 * aligned stride; ARGB 1920x4 = 7680 = 30*256 passes, while NV12 1920 fails
 * ("stride not aligned to 256: 1920").  Each canvas row maps to 3 output rows.
 *
 * The AArch64 path expands four source pixels (16 B) into twelve output
 * pixels (three 16-byte stores) with vqtbl1q_u8 and writes each triplet to
 * all three scanlines.  Alpha is forced opaque before the table lookup, so
 * NEON and scalar output are bit-identical. */
#if defined(__aarch64__)
static inline void g2v_argb_rows_store_neon(uint32_t *d0, uint32_t *d1,
                                            uint32_t *d2, const uint32_t *srow)
{
    static const uint8_t ix0[16] = { 0,1,2,3, 0,1,2,3, 0,1,2,3, 4,5,6,7 };
    static const uint8_t ix1[16] = { 4,5,6,7, 4,5,6,7, 8,9,10,11, 8,9,10,11 };
    static const uint8_t ix2[16] = { 8,9,10,11, 12,13,14,15, 12,13,14,15, 12,13,14,15 };
    const uint8x16_t i0 = vld1q_u8(ix0);
    const uint8x16_t i1 = vld1q_u8(ix1);
    const uint8x16_t i2 = vld1q_u8(ix2);
    const uint32x4_t alpha = vdupq_n_u32(0xFF000000u);
    uint32_t x = 0;
    for (; x + 4u <= ODJI_CANVAS_W; x += 4u) {
        uint8x16_t tbl = vreinterpretq_u8_u32(
            vorrq_u32(vld1q_u32(srow + x), alpha));
        uint32x4_t v0 = vreinterpretq_u32_u8(vqtbl1q_u8(tbl, i0));
        uint32x4_t v1 = vreinterpretq_u32_u8(vqtbl1q_u8(tbl, i1));
        uint32x4_t v2 = vreinterpretq_u32_u8(vqtbl1q_u8(tbl, i2));
        uint32_t dx = x * 3u;
        vst1q_u32(d0 + dx, v0);
        vst1q_u32(d0 + dx + 4u, v1);
        vst1q_u32(d0 + dx + 8u, v2);
        vst1q_u32(d1 + dx, v0);
        vst1q_u32(d1 + dx + 4u, v1);
        vst1q_u32(d1 + dx + 8u, v2);
        vst1q_u32(d2 + dx, v0);
        vst1q_u32(d2 + dx + 4u, v1);
        vst1q_u32(d2 + dx + 8u, v2);
    }
    for (; x < ODJI_CANVAS_W; x++) {
        uint32_t p = srow[x] | 0xFF000000u;
        uint32_t dx = x * 3u;
        d0[dx] = p; d0[dx + 1u] = p; d0[dx + 2u] = p;
        d1[dx] = p; d1[dx + 1u] = p; d1[dx + 2u] = p;
        d2[dx] = p; d2[dx + 1u] = p; d2[dx + 2u] = p;
    }
}
#endif

void g2v_scale_3x_argb_rows(uint8_t *dst_argb, uint32_t dst_stride_px,
                            const uint32_t *src, uint32_t row0, uint32_t row1)
{
    if (!dst_argb || !src) return;
    if (dst_stride_px < G2V_OUT_W) dst_stride_px = G2V_OUT_W;
    if (row0 >= ODJI_CANVAS_H || row1 > ODJI_CANVAS_H || row1 <= row0) return;
    uint32_t *dst = (uint32_t *)dst_argb;
    for (uint32_t y = row0; y < row1; y++) {
        const uint32_t *srow = src + (size_t)y * ODJI_CANVAS_W;
        uint32_t *d0 = dst + (size_t)(y * 3u) * dst_stride_px;
        uint32_t *d1 = d0 + dst_stride_px;
        uint32_t *d2 = d1 + dst_stride_px;
#if defined(__aarch64__)
        g2v_argb_rows_store_neon(d0, d1, d2, srow);
#else
        for (uint32_t x = 0; x < ODJI_CANVAS_W; x++) {
            uint32_t p = srow[x] | 0xFF000000u;
            uint32_t dx = x * 3u;
            d0[dx] = p; d0[dx + 1u] = p; d0[dx + 2u] = p;
            d1[dx] = p; d1[dx + 1u] = p; d1[dx + 2u] = p;
            d2[dx] = p; d2[dx + 1u] = p; d2[dx + 2u] = p;
        }
#endif
    }
}

/* Detect a field whose right half is essentially black while the left half
 * carries picture (transient partial-field decode / gain collapse).  Keeping
 * the previous good VIDEO0 frame avoids flashing a half-black field. */
static int g2v_field_half_black(const odji_canvas_shm_t *s)
{
    if (!s) return 0;
    int ln = 0, lb = 0, rn = 0, rb = 0;
    for (uint32_t y = 4; y < ODJI_CANVAS_H; y += 4) {
        const uint32_t *row = s->pixels + (size_t)y * ODJI_CANVAS_W;
        for (uint32_t x = 4; x < 316; x += 8) {
            uint32_t p = row[x];
            uint32_t lum = (((p >> 16) & 255u) * 77u +
                            ((p >> 8) & 255u) * 150u +
                            (p & 255u) * 29u) >> 8;
            ln++; if (lum < 12u) lb++;
        }
        for (uint32_t x = 324; x < 636; x += 8) {
            uint32_t p = row[x];
            uint32_t lum = (((p >> 16) & 255u) * 77u +
                            ((p >> 8) & 255u) * 150u +
                            (p & 255u) * 29u) >> 8;
            rn++; if (lum < 12u) rb++;
        }
    }
    return (rn > 0 && ln > 0 && rb * 100 >= rn * 90 && lb * 100 < ln * 55);
}

#ifndef ODJI_G2_VIDEO0_TEST

/* Opaque duss_frame_buffer (0x330 B in tinkerglass/test_disp).  ZV900 G2
 * libduml_fb.so fb_generate_frame_info NV12 layout, verified from the
 * library disassembly:
 *   +0x20 mem handle slot, +0x28 fmt, +0x38/0x3c w/h,
 *   +0x40 luma stride, +0x48 luma height, +0x4c luma size,
 *   +0x50 uv stride,   +0x54 uv offset,   +0x58 uv height,
 *   +0x5c uv size,     +0x80 plane count. */
#define G2V_FB_DESC_SIZE 0x330
#define G2V_FB_OFF_MEM    0x20
#define G2V_FB_OFF_FMT    0x28
#define G2V_FB_OFF_W      0x38
#define G2V_FB_OFF_H      0x3c
#define G2V_FB_OFF_STRIDE 0x40
#define G2V_FB_OFF_LUMA_SZ 0x4c
#define G2V_FB_OFF_UV_STRIDE 0x50
#define G2V_FB_OFF_UV_OFF 0x54
#define G2V_FB_OFF_UV_SZ  0x5c

typedef struct {
    uint8_t raw[G2V_FB_DESC_SIZE];
} g2_frame_buf_t;

typedef int   (*fn_fb_pixfmt_by_name)(const char *name);
typedef int   (*fn_fb_mem_init)(void);
typedef void *(*fn_fb_mem_alloc_with_info)(int ion, uint32_t w, uint32_t h,
                                           uint32_t fmt, int a, int b,
                                           uint32_t flags, void *frame_out);
typedef int   (*fn_fb_mem_free)(void *mem_handle_slot);
typedef int   (*fn_aquire_plane)(void *inst, int type, int *plane_id);
typedef int   (*fn_release_plane)(void *inst, int plane_id);
typedef int   (*fn_blending_set)(void *disp, int8_t plane,
                                 const g2v_disp_blend_t *cfg);
typedef int   (*fn_pop_cb)(void *inst, int8_t plane, void *fb, void *user);
typedef int   (*fn_vsync_cb)(void *inst, int8_t plane, void *info, void *user);
typedef int   (*fn_on_frame_cycle)(void *disp, int8_t plane,
                                   fn_pop_cb cb, void *user);
typedef int   (*fn_on_vsync)(void *disp, int8_t plane,
                             fn_vsync_cb cb, void *user);
typedef int   (*fn_dh_push_direct)(void *disp, int8_t plane, void *frame_buf);
typedef struct { const char *name; void *attach, *detach, *rsv; } g2v_hal_dev_t;
typedef int   (*fn_hal_init)(g2v_hal_dev_t *);
typedef int   (*fn_hal_device_open)(const char *, void *, void **);
typedef int   (*fn_hal_device_start)(void *, void *);
typedef int   (*fn_hal_display_open)(void *, void **, uint8_t);
typedef void  (*fn_hal_attach)(void);

#define G2V_BUF_FREE   0
#define G2V_BUF_OURS   1
#define G2V_BUF_QUEUED 2

typedef struct {
    g2_frame_buf_t fb;
    uint8_t *va;
    uint8_t *y;
    uint8_t *uv;
    uint32_t y_stride;
    uint32_t uv_stride;
    uint32_t seq;
    int state;
    int idx;
} g2v_buf_t;

typedef struct {
    uint64_t pair_ver[G2V_PAIR_ROWS];
    uint32_t valid;
} g2v_ledger_t;

typedef struct {
    int mode;                 /* 0 = legacy full-frame, 1 = rolling strips */
    int seeded;
    uint32_t epoch;
    uint32_t last_event_seq;
    int retry;
    uint32_t update_gen;
    uint32_t last_push_gen;
    uint32_t last_ready_us;
    uint32_t last_ready32;
    uint32_t max_ready_age_us;
    uint64_t bands_applied;
    uint64_t bands_skipped;
    uint64_t bands_repair;
    uint64_t retries;
    uint64_t seeds;
    uint64_t epochs;
    uint64_t strip_pushes;
    uint32_t band_count;
    uint32_t cur_field_id;
    uint32_t cur_field_bands;
    uint64_t fields_done;
    uint64_t fields_incomplete;
    uint64_t strip_fail;
} g2v_strip_rt_t;

static g2v_buf_t g_bufs[G2V_NBUF];
static int g_have_on_pop;
static int g_have_on_vsync;
static volatile unsigned g_pop_count;
static volatile uint64_t g_last_pop_us;
static volatile uint64_t g_vsync_last_us;
static volatile uint32_t g_vsync_count;
static volatile uint32_t g_vsync_dt_last;
static volatile uint32_t g_vsync_dt_max;
static volatile uint64_t g_vsync_dt_sum;
static volatile uint32_t g_vsync_dt_n;
static volatile uint32_t g_vsync_period_q4;   /* g2v_period_track() state */
static uint32_t g_push_seq;
static int g_rr_flip;
static int g_last_pop_idx = -1;
static pthread_mutex_t g_buf_mtx = PTHREAD_MUTEX_INITIALIZER;
static uint64_t g2v_mono_us64(void);
static char g_run_dir[256], g_ipc_dir[256], g_cmd_path[320];
static void g2v_daemon_start(const char *run_dir, const char *ipc_dir);
static void g2v_daemon_ensure(const char *run_dir, const char *ipc_dir);

static uint32_t g_strip_shadow[ODJI_CANVAS_PIXELS];
static uint64_t g_strip_master_ver[G2V_PAIR_ROWS];
static uint64_t g_inplace_ver[G2V_PAIR_ROWS];
static int g_inplace_idx = -1;
static int g_inplace_started;
static uint64_t g_strip_gen;
static g2v_ledger_t g_buf_ledger[G2V_NBUF];
static uint32_t g_strip_applied_seq[ODJI_CANVAS_STRIP_MAX_BANDS];
static uint32_t g_strip_applied_field[ODJI_CANVAS_STRIP_MAX_BANDS];
static uint32_t g_strip_applied_rev[ODJI_CANVAS_STRIP_MAX_BANDS];
static uint32_t g_strip_applied_epoch[ODJI_CANVAS_STRIP_MAX_BANDS];
static g2v_strip_rt_t g_strip_rt;

static uint32_t g2v_frame_u32(const g2_frame_buf_t *f, size_t off)
{
    uint32_t v;
    memcpy(&v, f->raw + off, sizeof v);
    return v;
}

static void g2v_frame_set_u32(g2_frame_buf_t *f, size_t off, uint32_t v)
{
    memcpy(f->raw + off, &v, sizeof v);
}

static int g2v_on_pop(void *inst, int8_t plane, void *fb, void *user)
{
    (void)inst;
    (void)plane;
    (void)user;
    if (!fb) return 0;
    __atomic_fetch_add(&g_pop_count, 1u, __ATOMIC_RELAXED);
    __atomic_store_n(&g_last_pop_us, g2v_mono_us64(), __ATOMIC_RELAXED);
    pthread_mutex_lock(&g_buf_mtx);
    if (!g_have_on_pop) {
        pthread_mutex_unlock(&g_buf_mtx);
        return 0;
    }
    for (int i = 0; i < G2V_NBUF; i++) {
        if (g_bufs[i].state != G2V_BUF_QUEUED || (void *)&g_bufs[i].fb != fb)
            continue;
        /* FIFO: every older queued frame was dropped by the VOP without a
         * pop callback, so reclaim it too. */
        uint32_t seq = g_bufs[i].seq;
        g_bufs[i].state = G2V_BUF_FREE;
        g_last_pop_idx = i;
        for (int k = 0; k < G2V_NBUF; k++) {
            if (g_bufs[k].state == G2V_BUF_QUEUED &&
                (int32_t)(g_bufs[k].seq - seq) < 0) {
                g_bufs[k].state = G2V_BUF_FREE;
            }
        }
        break;
    }
    pthread_mutex_unlock(&g_buf_mtx);
    return 0;
}

static int g2v_on_vsync(void *inst, int8_t plane, void *info, void *user)
{
    (void)inst;
    (void)plane;
    (void)info;
    (void)user;
    uint64_t now = g2v_mono_us64();
    uint64_t prev = __atomic_exchange_n(&g_vsync_last_us, now, __ATOMIC_RELAXED);
    __atomic_fetch_add(&g_vsync_count, 1u, __ATOMIC_RELAXED);
    if (prev && now > prev) {
        uint64_t dt64 = now - prev;
        uint32_t dt = dt64 > 0xffffffffULL ? 0xffffffffu : (uint32_t)dt64;
        uint32_t prev_dt = __atomic_load_n(&g_vsync_dt_last, __ATOMIC_RELAXED);
        __atomic_store_n(&g_vsync_period_q4,
                         g2v_period_track(__atomic_load_n(&g_vsync_period_q4,
                                                          __ATOMIC_RELAXED),
                                          prev_dt, dt),
                         __ATOMIC_RELAXED);
        __atomic_store_n(&g_vsync_dt_last, dt, __ATOMIC_RELAXED);
        __atomic_fetch_add(&g_vsync_dt_sum, (uint64_t)dt, __ATOMIC_RELAXED);
        __atomic_fetch_add(&g_vsync_dt_n, 1u, __ATOMIC_RELAXED);
        uint32_t old = __atomic_load_n(&g_vsync_dt_max, __ATOMIC_RELAXED);
        while (dt > old &&
               !__atomic_compare_exchange_n(&g_vsync_dt_max, &old, dt, 0,
                                            __ATOMIC_RELAXED, __ATOMIC_RELAXED)) {}
    }
    return 0;
}

static g2v_buf_t *g2v_buf_acquire(void)
{
    if (!g_have_on_pop) {
        g2v_buf_t *b = &g_bufs[g_rr_flip];
        g_rr_flip = (g_rr_flip + 1) % G2V_NBUF;
        return b;
    }
    g2v_buf_t *b = NULL;
    pthread_mutex_lock(&g_buf_mtx);
    int start = (g_last_pop_idx >= 0 && g_last_pop_idx < G2V_NBUF)
                    ? g_last_pop_idx : 0;
    for (int n = 0; n < G2V_NBUF; n++) {
        int i = (start + n) % G2V_NBUF;
        if (g_bufs[i].state == G2V_BUF_FREE) {
            g_bufs[i].state = G2V_BUF_OURS;
            b = &g_bufs[i];
            break;
        }
    }
    pthread_mutex_unlock(&g_buf_mtx);
    return b;
}

static void g2v_buf_release(g2v_buf_t *b)
{
    if (!b || !g_have_on_pop) return;
    pthread_mutex_lock(&g_buf_mtx);
    if (b->state == G2V_BUF_OURS) b->state = G2V_BUF_FREE;
    pthread_mutex_unlock(&g_buf_mtx);
}

static void g2v_strip_reset_state(void)
{
    memset(g_strip_shadow, 0, sizeof g_strip_shadow);
    memset(g_strip_master_ver, 0, sizeof g_strip_master_ver);
    memset(g_inplace_ver, 0, sizeof g_inplace_ver);
    g_inplace_started = 0;
    memset(g_buf_ledger, 0, sizeof g_buf_ledger);
    memset(g_strip_applied_seq, 0, sizeof g_strip_applied_seq);
    memset(g_strip_applied_field, 0, sizeof g_strip_applied_field);
    memset(g_strip_applied_rev, 0, sizeof g_strip_applied_rev);
    memset(g_strip_applied_epoch, 0, sizeof g_strip_applied_epoch);
    g_strip_gen = 0;
    g_strip_rt.seeded = 0;
    g_strip_rt.epoch = 0;
    g_strip_rt.last_event_seq = 0;
    g_strip_rt.retry = 0;
    g_strip_rt.update_gen = 0;
    g_strip_rt.last_push_gen = 0;
    g_strip_rt.last_ready_us = 0;
    g_strip_rt.last_ready32 = 0;
    g_strip_rt.band_count = 0;
    g_strip_rt.cur_field_id = 0;
    g_strip_rt.cur_field_bands = 0;
    g_strip_rt.fields_done = 0;
    g_strip_rt.fields_incomplete = 0;
    g_strip_rt.strip_fail = 0;
}

/* Bring one FREE ARGB buffer up to the latest shadow canvas using per-even-
 * row-pair version ledgers.  Returns number of canvas row pairs scaled. */
static void g2v_scale_nv12_rows_fast(uint8_t *dy, uint8_t *duv,
                                     uint32_t ys, uint32_t us,
                                     const uint32_t *src,
                                     uint32_t row0, uint32_t row1)
{
#if defined(__aarch64__)
    g2v_scale_wide_rows(dy, duv, ys, us, src, row0, row1);
#else
    g2v_scale_3x_nv12_rows(dy, duv, ys, us, src, row0, row1);
#endif
}

/* Lightweight strip descriptor read (64 B, no pixel copy). */
static int g2v_read_strip_desc(const volatile odji_canvas_shm_ext_t *c,
                               uint32_t idx, odji_canvas_strip_band_t *desc)
{
    if (!c || !desc || idx >= ODJI_CANVAS_STRIP_MAX_BANDS) return -1;
    const volatile odji_canvas_strip_band_t *b = &c->strips.bands[idx];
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
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        odji_u32 s1 = __atomic_load_n(&b->seq, __ATOMIC_ACQUIRE);
        if (s1 != s0 || (s1 & 1u)) continue;
        if (d.row0 >= d.row1 || d.row1 > ODJI_CANVAS_H ||
            d.row1 - d.row0 > ODJI_CANVAS_STRIP_MAX_ROWS)
            return -1;
        *desc = d;
        return 0;
    }
    return -1;
}

/* Merge one validated band directly from shm into the persistent shadow
 * canvas without a staging copy.  Returns covered rows, or -1 if torn/changed. */
static int g2v_merge_strip_band_direct(const volatile odji_canvas_shm_ext_t *c,
                                       uint32_t idx,
                                       const odji_canvas_strip_band_t *desc,
                                       uint32_t *shadow, uint64_t *pair_ver,
                                       uint64_t *gen)
{
    if (!c || !desc || !shadow || !pair_ver || !gen) return -1;
    if (idx >= ODJI_CANVAS_STRIP_MAX_BANDS) return -1;
    if (desc->row0 >= desc->row1 || desc->row1 > ODJI_CANVAS_H) return -1;
    const volatile odji_canvas_strip_band_t *b = &c->strips.bands[idx];
    if (__atomic_load_n(&b->seq, __ATOMIC_ACQUIRE) != desc->seq) return -1;
    uint32_t copied = 0;
    for (uint32_t y = desc->row0; y < desc->row1; y++) {
        uint32_t bit = y - desc->row0;
        if (!(desc->coverage[bit >> 5] & (1u << (bit & 31u)))) continue;
#if defined(__aarch64__)
        const odji_u32 *src = (const odji_u32 *)&c->base.pixels[y * ODJI_CANVAS_W];
        odji_u32 *dst = &shadow[y * ODJI_CANVAS_W];
        __atomic_thread_fence(__ATOMIC_ACQUIRE);
        for (uint32_t x = 0; x < ODJI_CANVAS_W; x += 4) {
            uint32x4_t v = vld1q_u32(src + x);
            vst1q_u32(dst + x, v);
        }
#else
        volatile const odji_u32 *src = &c->base.pixels[y * ODJI_CANVAS_W];
        odji_u32 *dst = &shadow[y * ODJI_CANVAS_W];
        for (uint32_t x = 0; x < ODJI_CANVAS_W; x++) dst[x] = src[x];
#endif
        copied++;
    }
    __atomic_thread_fence(__ATOMIC_ACQUIRE);
    if (__atomic_load_n(&b->seq, __ATOMIC_ACQUIRE) != desc->seq) return -1;
    uint64_t next_gen = ++(*gen);
    for (uint32_t y = desc->row0; y < desc->row1; y++) {
        uint32_t bit = y - desc->row0;
        if (!(desc->coverage[bit >> 5] & (1u << (bit & 31u)))) continue;
        pair_ver[y >> 1] = next_gen;
    }
    return (int)copied;
}

static uint32_t g2v_scale_dirty_buf(g2v_buf_t *b)
{
    g2v_ledger_t *led = &g_buf_ledger[b->idx];
    if (!led->valid) {
        g2v_scale_nv12_rows_fast(b->y, b->uv, b->y_stride, b->uv_stride,
                                 g_strip_shadow, 0u, ODJI_CANVAS_H);
        for (uint32_t k = 0; k < G2V_PAIR_ROWS; k++)
            led->pair_ver[k] = g_strip_master_ver[k];
        led->valid = 1;
        return G2V_PAIR_ROWS;
    }
    uint32_t dirty = 0;
    uint32_t k0 = 0, k1 = 0;
    while (g2v_ledger_next_dirty(led->pair_ver, g_strip_master_ver, k1,
                                 &k0, &k1)) {
        g2v_scale_nv12_rows_fast(b->y, b->uv, b->y_stride, b->uv_stride,
                                 g_strip_shadow, 2u * k0, 2u * k1);
        dirty += k1 - k0;
    }
    for (uint32_t k = 0; k < G2V_PAIR_ROWS; k++)
        led->pair_ver[k] = g_strip_master_ver[k];
    return dirty;
}

static int g2v_queued_count(void)
{
    int queued = 0;
    pthread_mutex_lock(&g_buf_mtx);
    for (int i = 0; i < G2V_NBUF; i++)
        if (g_bufs[i].state == G2V_BUF_QUEUED) queued++;
    pthread_mutex_unlock(&g_buf_mtx);
    return queued;
}

static void g2v_free_frames(fn_fb_mem_free p_free)
{
    /* fb_mem_free() takes a pointer to the mem-handle slot (not the handle
     * value): it unmaps/frees *slot and clears it. */
    void *slots[G2V_NBUF];
    memset(slots, 0, sizeof slots);
    pthread_mutex_lock(&g_buf_mtx);
    g_have_on_pop = 0;
    for (int i = 0; i < G2V_NBUF; i++) {
        memcpy(&slots[i], g_bufs[i].fb.raw + G2V_FB_OFF_MEM, sizeof slots[i]);
    }
    memset(g_bufs, 0, sizeof g_bufs);
    pthread_mutex_unlock(&g_buf_mtx);
    if (!p_free) return;
    for (int i = 0; i < G2V_NBUF; i++) {
        if (slots[i]) p_free(&slots[i]);
    }
}

static volatile int g_run = 0;
static volatile int g_exit_requested = 0;
static int g_lease_fd = -1;
static char g_lease_path[512], g_lease_ack[512];
static int g_key_fd = -1;
static uint64_t g_next_key_check_us = 0;
static void *g_disp_handle = NULL;
static fn_dh_push_direct g_push_direct = NULL;
static pthread_t g_worker;
static odji_canvas_shm_t g_snap;

static int g_log_fd = -1;

/* The strip worker must never block on filesystem I/O: a single slow write()
 * to /data used to stall the event loop for tens of milliseconds, coalescing
 * strip bands and closing a field short a band (fields_incomplete).  Queue
 * formatted lines in a lock-free ring and let a low-priority logger thread
 * drain them; the worker only copies into the ring buffer. */
#define G2V_LOG_SLOTS 512u
typedef struct {
    uint32_t len;
    char buf[1024];
} g2v_log_slot_t;
static g2v_log_slot_t g_log_ring[G2V_LOG_SLOTS];
static uint32_t g_log_head, g_log_tail;
static volatile int g_log_async;
static int g_log_thread_started;
static void *g2v_log_thread(void *arg);

static void *g2v_log_thread(void *arg)
{
    (void)arg;
    (void)nice(19);
    for (;;) {
        uint32_t t = __atomic_load_n(&g_log_tail, __ATOMIC_RELAXED);
        uint32_t h = __atomic_load_n(&g_log_head, __ATOMIC_ACQUIRE);
        if (t == h) {
            usleep(2000);
            continue;
        }
        while (t != h) {
            g2v_log_slot_t *slot = &g_log_ring[t % G2V_LOG_SLOTS];
            uint32_t len = slot->len;
            if (g_log_fd >= 0 && len && len <= (uint32_t)sizeof slot->buf)
                (void)!write(g_log_fd, slot->buf, (size_t)len);
            t++;
            __atomic_store_n(&g_log_tail, t, __ATOMIC_RELEASE);
            h = __atomic_load_n(&g_log_head, __ATOMIC_ACQUIRE);
        }
    }
    return NULL;
}

static void g2v_log_init(void)
{
    if (g_log_fd < 0)
        g_log_fd = open(G2V_LOG_PATH, O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    if (g_log_fd >= 0 && !g_log_thread_started) {
        pthread_t th;
        if (pthread_create(&th, NULL, g2v_log_thread, NULL) == 0) {
            pthread_detach(th);
            g_log_thread_started = 1;
            __atomic_store_n(&g_log_async, 1, __ATOMIC_RELEASE);
        }
    }
}

static void g2v_log_flush(int max_ms)
{
    for (int i = 0; i < max_ms; i += 2) {
        if (__atomic_load_n(&g_log_head, __ATOMIC_ACQUIRE) ==
            __atomic_load_n(&g_log_tail, __ATOMIC_ACQUIRE))
            break;
        usleep(2000);
    }
}

static void g2v_log(const char *fmt, ...)
{
    if (g_log_fd < 0) g2v_log_init();
    if (g_log_fd < 0) return;
    char buf[1024];
    int n = snprintf(buf, sizeof buf, "[g2-video0] ");
    if (n < 0 || n >= (int)sizeof buf) return;
    va_list ap;
    va_start(ap, fmt);
    int m = vsnprintf(buf + n, sizeof buf - (size_t)n, fmt, ap);
    va_end(ap);
    if (m < 0) return;
    if (n + m >= (int)sizeof buf - 1) m = (int)sizeof buf - 1 - n;
    buf[n + m++] = '\n';
    if (__atomic_load_n(&g_log_async, __ATOMIC_ACQUIRE)) {
        uint32_t h = __atomic_load_n(&g_log_head, __ATOMIC_RELAXED);
        uint32_t t = __atomic_load_n(&g_log_tail, __ATOMIC_ACQUIRE);
        if ((uint32_t)(h - t) < G2V_LOG_SLOTS) {
            g2v_log_slot_t *slot = &g_log_ring[h % G2V_LOG_SLOTS];
            memcpy(slot->buf, buf, (size_t)(n + m));
            slot->len = (uint32_t)(n + m);
            __atomic_store_n(&g_log_head, h + 1, __ATOMIC_RELEASE);
        }
        return;
    }
    if (g_log_fd >= 0) (void)!write(g_log_fd, buf, (size_t)(n + m));
}

static uint64_t g2v_mono_us64(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) return 0;
    return (uint64_t)ts.tv_sec * 1000000ULL + (uint64_t)ts.tv_nsec / 1000ULL;
}

static uint32_t g2v_mono_us32(void)
{
    return (uint32_t)g2v_mono_us64();
}

static int g2v_file_exists(const char *p)
{
    struct stat st;
    return stat(p, &st) == 0;
}

static uint32_t g2v_read_pace_lead(void)
{
    FILE *f = fopen(G2V_PACE_FLAG, "r");
    if (!f) return 0u;
    char buf[64] = {0};
    if (!fgets(buf, sizeof buf, f)) buf[0] = 0;
    fclose(f);
    unsigned long v = 0;
    if (sscanf(buf, "%lu", &v) != 1) return 2500u;
    if (v < 500u) return 500u;
    if (v > 10000u) return 10000u;
    return (uint32_t)v;
}

static void *g2v_resolve(void *lib, const char *sym)
{
    void *p = dlsym(RTLD_DEFAULT, sym);
    if (!p && lib) p = dlsym(lib, sym);
    return p;
}

static void g2v_release_lease(void)
{
    if (g_lease_fd >= 0) {
        unlink(g_lease_path);
        close(g_lease_fd);
        g_lease_fd = -1;
        for (int i = 0; i < 25 && access(g_lease_ack, F_OK) == 0; i++) usleep(20000);
    }
}

static int g2v_take_lease(void)
{
    const char *root = getenv("TG_RUN_ROOT");
    if (!root || root[0] != '/') root = TG_PATH_RUN;
    snprintf(g_lease_path, sizeof g_lease_path, "%s/%s", root, TG_FILE_GUI_HIDE);
    snprintf(g_lease_ack, sizeof g_lease_ack, "%s/%s", root, TG_FILE_GUI_HIDDEN);
    int fd = open(g_lease_path, O_RDWR | O_CREAT | O_CLOEXEC, 0666);
    if (fd < 0) return -1;
    if (flock(fd, LOCK_EX | LOCK_NB) < 0) { close(fd); return -1; }
    char b[32];
    int n = snprintf(b, sizeof b, "%d\n", (int)getpid());
    if (ftruncate(fd, 0) < 0 || pwrite(fd, b, (size_t)n, 0) < 0) { close(fd); return -1; }
    for (int i = 0; i < 100; i++) {
        if (access(g_lease_ack, F_OK) == 0) { g_lease_fd = fd; return 0; }
        usleep(20000);
    }
    unlink(g_lease_path);
    close(fd);
    return -1;
}

static void g2v_signal(int sig) { (void)sig; g_exit_requested = 1; }

static int g2v_poll_exit(void)
{
    if (g_exit_requested) return 1;
    uint64_t now = g2v_mono_us64();
    if (now < g_next_key_check_us) return 0;
    g_next_key_check_us = now + 100000ULL;
    if (g_key_fd < 0) return 0;
    struct input_event ev;
    while (read(g_key_fd, &ev, sizeof ev) == (ssize_t)sizeof ev) {
        if (ev.type == EV_KEY && ev.code == TG_G2_KEY_BUTTON_CODE && ev.value == 1) return 1;
    }
    return 0;
}

static void *g2v_worker_main(void *arg)
{
    (void)arg;
    if (g2v_take_lease() < 0) {
        g2v_log("could not hide the stock GUI through core.display");
        return NULL;
    }

    void *lib_fb  = dlopen("libduml_fb.so", RTLD_LAZY | RTLD_GLOBAL);
    void *lib_hal = dlopen("libduml_hal.so", RTLD_LAZY | RTLD_GLOBAL);

    fn_fb_pixfmt_by_name      p_pixfmt   = (fn_fb_pixfmt_by_name)g2v_resolve(lib_fb, "fb_pixfmt_get_id_by_name");
    fn_fb_mem_init            p_fb_init  = (fn_fb_mem_init)g2v_resolve(lib_fb, "fb_mem_init");
    fn_fb_mem_alloc_with_info p_fb_alloc = (fn_fb_mem_alloc_with_info)g2v_resolve(lib_fb, "fb_mem_alloc_with_info");
    fn_fb_mem_free            p_fb_free  = (fn_fb_mem_free)g2v_resolve(lib_fb, "fb_mem_free");
    fn_aquire_plane           p_aquire   = (fn_aquire_plane)g2v_resolve(lib_hal, "duss_hal_display_aquire_plane");
    fn_release_plane          p_release  = (fn_release_plane)g2v_resolve(lib_hal, "duss_hal_display_release_plane");
    fn_blending_set           p_blend    = (fn_blending_set)g2v_resolve(lib_hal, "duss_hal_display_plane_blending_set");
    fn_on_frame_cycle         p_onframe  = (fn_on_frame_cycle)g2v_resolve(lib_hal, "duss_hal_display_register_frame_cycle_callback");
    fn_on_vsync               p_onvsync  = (fn_on_vsync)g2v_resolve(lib_hal, "duss_hal_display_register_vsync_callback");
    fn_hal_init               p_hal_init = (fn_hal_init)g2v_resolve(lib_hal, "duss_hal_initialize");
    fn_hal_device_open        p_dev_open = (fn_hal_device_open)g2v_resolve(lib_hal, "duss_hal_device_open");
    fn_hal_device_start       p_dev_start= (fn_hal_device_start)g2v_resolve(lib_hal, "duss_hal_device_start");
    fn_hal_display_open       p_disp_open= (fn_hal_display_open)g2v_resolve(lib_hal, "duss_hal_display_open");
    fn_dh_push_direct         p_push     = (fn_dh_push_direct)g2v_resolve(lib_hal, "duss_hal_display_push_frame");
    void *p_attach_ion = g2v_resolve(lib_hal, "duss_hal_attach_ion_mem");
    void *p_detach_ion = g2v_resolve(lib_hal, "duss_hal_detach_ion_mem");
    void *p_attach_disp = g2v_resolve(lib_hal, "duss_hal_attach_disp");
    void *p_detach_disp = g2v_resolve(lib_hal, "duss_hal_detach_disp");

    if (!p_fb_alloc || !p_aquire || !p_hal_init || !p_dev_open || !p_disp_open ||
        !p_push || !p_attach_ion || !p_attach_disp) {
        g2v_log("missing HAL/FB symbols");
        g2v_release_lease();
        return NULL;
    }
    g2v_hal_dev_t devs[3];
    memset(devs, 0, sizeof devs);
    devs[0].name = "/dev/ion"; devs[0].attach = p_attach_ion; devs[0].detach = p_detach_ion;
    devs[1].name = "/dev/dji_display"; devs[1].attach = p_attach_disp; devs[1].detach = p_detach_disp;
    if (p_hal_init(devs) != 0) {
        g2v_log("HAL initialize failed");
        g2v_release_lease();
        return NULL;
    }
    uint32_t zero = 0;
    void *dev = NULL, *inst = NULL;
    if (p_dev_open("/dev/dji_display", &zero, &dev) != 0 ||
        p_disp_open(dev, &inst, 0) != 0 || !inst) {
        g2v_log("display open failed");
        g2v_release_lease();
        return NULL;
    }
    g_disp_handle = inst;
    g_push_direct = p_push;

    /* Try the allocator as-is first; only initialise fb_ion on demand if the
     * stock launch path did not.  Calling fb_mem_init() after stock already
     * initialised it was the earlier exit trigger; the fallback below runs
     * only after the as-is allocation failed. */
    uint32_t fmt = p_pixfmt ? (uint32_t)p_pixfmt("DUSS_PIXFMT_YUV8_SP420_YUV") : 0u;
    int fmt_lookup_ok = (fmt != 0u);
    if (fmt == 0u) fmt = G2V_FMT_NV12;
    g2v_log("NV12 alloc without fb_mem_init: fmt=%u (lookup=%s) blend=%p onframe=%p",
            fmt, fmt_lookup_ok ? "ok" : "fallback-2",
            (void *)p_blend, (void *)p_onframe);

    int alloc_ok = 0;
    for (int attempt = 0; attempt < 2 && !alloc_ok; attempt++) {
        memset(g_bufs, 0, sizeof g_bufs);
        alloc_ok = 1;
        for (int i = 0; i < G2V_NBUF; i++) {
            /* Request the 2048-pixel strided width so fb_generate_frame_info
             * sizes the ION buffer and descriptors for a 2048-byte NV12
             * stride, then restore the visible width to 1920. */
            void *va = p_fb_alloc(0, G2V_OUT_STRIDE, G2V_OUT_H, fmt, 1, 1, 0,
                                  &g_bufs[i].fb);
            if (!va) {
                g2v_log("NV12 frame %d alloc failed (attempt=%d)", i, attempt);
                alloc_ok = 0;
                break;
            }
            g_bufs[i].va = (uint8_t *)va;
            g_bufs[i].state = G2V_BUF_FREE;
            g_bufs[i].idx = i;
            uint32_t raw_stride = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_STRIDE);
            uint32_t uv_stride = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_UV_STRIDE);
            uint32_t uv_off = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_UV_OFF);
            uint32_t fw = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_W);
            uint32_t fh = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_H);
            uint32_t ffmt = g2v_frame_u32(&g_bufs[i].fb, G2V_FB_OFF_FMT);
            if (ffmt != fmt || fw != G2V_OUT_STRIDE || fh != G2V_OUT_H ||
                raw_stride < G2V_OUT_W || (raw_stride & 255u) != 0u ||
                uv_stride != raw_stride ||
                uv_off < raw_stride * G2V_OUT_H) {
                g2v_log("frame %d unexpected NV12 layout fmt=%u %ux%u "
                        "stride=%u uv_stride=%u uv_off=%u (want %u)",
                        i, ffmt, fw, fh, raw_stride, uv_stride, uv_off,
                        G2V_OUT_STRIDE);
                alloc_ok = 0;
                break;
            }
            g2v_frame_set_u32(&g_bufs[i].fb, G2V_FB_OFF_W, G2V_OUT_W);
            g_bufs[i].y_stride = raw_stride;
            g_bufs[i].uv_stride = uv_stride;
            g_bufs[i].y = g_bufs[i].va;
            g_bufs[i].uv = g_bufs[i].va + uv_off;
            g2v_log("frame %d va=%p meta(fmt=%u %ux%u raw_stride=%u uv_stride=%u "
                    "uv_off=%u) -> NV12 visible %ux%u stride=%u B",
                    i, (void *)va, ffmt, fw, fh, raw_stride, uv_stride,
                    uv_off, G2V_OUT_W, fh, g_bufs[i].y_stride);
        }
        if (alloc_ok) break;
        g2v_free_frames(p_fb_free);
        if (attempt == 0 && p_fb_init) {
            /* Stock UI does not always initialise fb_ion in this launch
             * mode.  Retry once on demand with fb_mem_init(); if stock had
             * already initialised it, the first alloc would have succeeded. */
            int irc = p_fb_init();
            g2v_log("on-demand fb_mem_init rc=%d; retrying NV12 alloc", irc);
        } else {
            break;
        }
    }
    if (!alloc_ok) {
        g2v_log("NV12 allocation failed after retry; leaving legacy path active");
        g2v_free_frames(p_fb_free);
        return NULL;
    }

    int plane = G2V_PLANE_VIDEO0;
    int arc = p_aquire(inst, 6 /* explicit id */, &plane);
    if (arc != 0) {
        plane = G2V_PLANE_VIDEO0;
        arc = p_aquire(inst, 1 /* VIDEO class */, &plane);
    }
    g2v_log("aquire_plane(VIDEO0) rc=%d plane_id=%d inst=%p", arc, plane, inst);
    if (arc != 0 || plane != G2V_PLANE_VIDEO0) {
        if (arc == 0 && p_release) p_release(inst, plane);
        g2v_log("VIDEO0 unavailable (rc=%d plane=%d); leaving legacy path active",
                arc, plane);
        goto cleanup_mem;
    }

    if (p_blend) {
        g2v_disp_blend_t bc = g2v_video0_blend_cfg();
        int brc = p_blend(inst, (int8_t)plane, &bc);
        g2v_log("blending_set(VIDEO0 plane=%d) rc=%d enable=%u glb_en=%u "
                "alpha=%u order=%u pos=%u hoff=%d voff=%d",
                plane, brc, bc.enable, bc.glb_alpha_en, bc.glb_alpha_val,
                bc.order, bc.pos, bc.hoffset, bc.voffset);
    } else {
        g2v_log("duss_hal_display_plane_blending_set missing; "
                "VIDEO0 may stay disabled");
    }

    g_have_on_pop = 0;
    if (p_onframe &&
        p_onframe(inst, (int8_t)plane, g2v_on_pop, NULL) == 0) {
        g_have_on_pop = 1;
        g2v_log("frame-cycle callback registered (FIFO drop guard active)");
    } else {
        g2v_log("frame-cycle callback unavailable (%p); %d-buffer round-robin",
                (void *)p_onframe, G2V_NBUF);
    }
    g_have_on_vsync = 0;
    if (p_onvsync &&
        p_onvsync(inst, (int8_t)plane, g2v_on_vsync, NULL) == 0) {
        g_have_on_vsync = 1;
        g2v_log("vsync callback registered (panel phase instrumentation)");
    } else {
        g2v_log("vsync callback unavailable (%p); panel phase not measured",
                (void *)p_onvsync);
    }

    /* Map sdr-canvas.shm.  Always reserve the extended size so a file that is
     * grown to the strip extension later stays valid; an old/base-size file is
     * still safe because the legacy path only touches the base region. */
    volatile const odji_canvas_shm_ext_t *shm_ext = NULL;
    volatile const odji_canvas_shm_t *shm = NULL;
    size_t shm_map_size = sizeof(odji_canvas_shm_ext_t);
    off_t shm_file_size = 0;
    uint32_t last_seq = 0;
    uint32_t pushed = 0;
    int last_rc = -1;
    int held_ui = 0;
    int strip_off = 0;
    int inplace = 0;
    uint32_t pace_lead_us = 0;
    int pace_logged = -1;
    uint64_t last_activity_us = g2v_mono_us64();
    uint64_t last_push_us = 0;
    uint64_t next_flag_check_us = 0;
    uint32_t lat_n = 0, lat_sum = 0, lat_max = 0, lat_last = 0;
    uint32_t scale_last = 0, push_last = 0;
    /* Legacy-path diagnostics, per log window. */
    int wide = 0;
    uint32_t snap_sum = 0, snap_max = 0, scale_sum = 0, scale_max = 0;
    uint32_t samples = 0, push_ok = 0;
    int paused = 0;
    uint64_t gate_since = 0;      /* a new field has been waiting on the queue */
    uint32_t gate_sum = 0, gate_max = 0;
    uint32_t latch_sum = 0, latch_max = 0, latch_n = 0;
    uint32_t svs_last = 0, vper_last = 0;
    uint32_t field_skips = 0, last_fid = 0, push_fail = 0, hb_skips = 0;
    int have_fid = 0;
    g2v_buf_t *prep_buf = NULL;   /* scaled free buffer waiting for panel phase */
    uint32_t prep_gen = 0;
    uint32_t prep_dirty = 0;

    while (g_run) {
        if (g2v_poll_exit()) { g_run = 0; break; }
        g2v_daemon_ensure(g_run_dir, g_ipc_dir);
        uint64_t now = g2v_mono_us64();
        if (now >= next_flag_check_us) {
            next_flag_check_us = now + 200000ULL;
            strip_off = g2v_file_exists(G2V_STRIP_OFF_FLAG);
            inplace = !strip_off;
#if defined(__aarch64__)
            int next_wide = g2v_file_exists(G2V_WIDE_FLAG);
            if (next_wide != wide) {
                wide = next_wide;
                snap_sum = snap_max = scale_sum = scale_max = samples = 0;
                g2v_log("full-frame wide=%d", wide);
            }
#endif
            {
                struct stat st;
                if (stat(G2V_SHM_PATH, &st) == 0) shm_file_size = st.st_size;
            }
            pace_lead_us = g2v_read_pace_lead();
            int pstate = pace_lead_us ? 1 : 0;
            if (pstate != pace_logged) {
                g2v_log("panel pacing %s (lead_us=%u, vsync=%d)",
                        pstate ? "ON" : "OFF", pace_lead_us, g_have_on_vsync);
                pace_logged = pstate;
            }
            int off = g2v_file_exists(G2V_DISABLE_FLAG);
            if (off != paused) {
                g2v_log("VIDEO0 pushes %s (%s)", off ? "paused" : "resumed",
                        G2V_DISABLE_FLAG);
                paused = off;
            }
        }
        /* The flag is sampled every 200 ms but has to hold in between: with
         * the test inside the block above the worker slept 50 ms and then
         * pushed normally for the next 150 ms. */
        if (paused) {
            usleep(50000);
            continue;
        }
        if (!shm) {
            int sfd = open(G2V_SHM_PATH, O_RDONLY);
            if (sfd >= 0) {
                struct stat st;
                if (fstat(sfd, &st) == 0) shm_file_size = st.st_size;
                void *m = mmap(NULL, shm_map_size, PROT_READ,
                               MAP_SHARED, sfd, 0);
                close(sfd);
                if (m != MAP_FAILED) {
                    shm_ext = (volatile const odji_canvas_shm_ext_t *)m;
                    shm = &shm_ext->base;
                    g2v_log("mapped %s (%zu B) -> streaming NV12 to VIDEO0 "
                            "plane %d", G2V_SHM_PATH, shm_map_size, plane);
                }
            }
            if (!shm) { usleep(100000); continue; }
        }

        /* Auto-detect the rolling-strip extension.  Strip mode requires the
         * frame-cycle callback so every buffer we write is known free. */
        int can_strip = 0;
        uint32_t strip_bands_hdr = 0;
        if (g_have_on_pop && !strip_off && shm_ext &&
            shm_file_size >= (off_t)sizeof(odji_canvas_shm_ext_t)) {
            if (__atomic_load_n(&shm->hdr.reserved[4], __ATOMIC_ACQUIRE) ==
                    ODJI_CANVAS_STRIP_FEATURE &&
                __atomic_load_n(&shm_ext->strips.hdr.magic, __ATOMIC_ACQUIRE) ==
                    ODJI_CANVAS_STRIP_MAGIC &&
                __atomic_load_n(&shm_ext->strips.hdr.version, __ATOMIC_ACQUIRE) ==
                    ODJI_CANVAS_STRIP_VERSION) {
                strip_bands_hdr = __atomic_load_n(
                    &shm_ext->strips.hdr.band_count, __ATOMIC_ACQUIRE);
                if (strip_bands_hdr >= 4u &&
                    strip_bands_hdr <= ODJI_CANVAS_STRIP_MAX_BANDS)
                    can_strip = 1;
            }
        }
        if (!g_strip_rt.mode && can_strip) {
            g_strip_rt.mode = 1;
            g2v_strip_reset_state();
            g2v_log("strip mode enabled (bands=%u, onpop=%d)",
                    strip_bands_hdr, g_have_on_pop);
        } else if (g_strip_rt.mode && !can_strip) {
            if (prep_buf) { g2v_buf_release(prep_buf); prep_buf = NULL; }
            g_strip_rt.mode = 0;
            g2v_strip_reset_state();
            g2v_log("strip mode disabled -> legacy full-frame path "
                    "(feature/onpop=%d/%d strip_off=%d)",
                    can_strip, g_have_on_pop, strip_off);
        }

        if (g_strip_rt.mode) {
            if (!inplace && g_inplace_idx >= 0) {
                pthread_mutex_lock(&g_buf_mtx);
                if (g_bufs[g_inplace_idx].state == G2V_BUF_OURS)
                    g_bufs[g_inplace_idx].state = G2V_BUF_FREE;
                pthread_mutex_unlock(&g_buf_mtx);
                g_inplace_idx = -1;
                g_inplace_started = 0;
                g2v_log("inplace strip pipeline disabled");
            }
            uint32_t cur_epoch = __atomic_load_n(&shm->hdr.reserved[3],
                                                 __ATOMIC_ACQUIRE);
            if (g_strip_rt.seeded && cur_epoch &&
                cur_epoch != g_strip_rt.epoch) {
                uint32_t old_epoch = g_strip_rt.epoch;
                if (prep_buf) { g2v_buf_release(prep_buf); prep_buf = NULL; }
                g_strip_rt.epochs++;
                g2v_strip_reset_state();
                g2v_log("strip epoch changed %u -> %u, reseeding",
                        old_epoch, cur_epoch);
            }
            if (!g_strip_rt.seeded) {
                /* The strip writer holds the legacy seqlock odd for a whole
                 * field, so a seq-even full-frame snapshot is almost never
                 * available.  Start from a clean shadow and consume the next
                 * complete strip field: every band is published during each
                 * good field (partial as rows arrive, final at field end), so
                 * the screen fills in within one field without racing the
                 * in-place base payload or copying stale pixels from an
                 * earlier daemon run. */
                g_strip_gen = 1;
                for (uint32_t k = 0; k < G2V_PAIR_ROWS; k++)
                    g_strip_master_ver[k] = g_strip_gen;
                for (int i = 0; i < G2V_NBUF; i++)
                    g_buf_ledger[i].valid = 0;
                memset(g_strip_applied_seq, 0, sizeof g_strip_applied_seq);
                memset(g_strip_applied_field, 0, sizeof g_strip_applied_field);
                memset(g_strip_applied_rev, 0, sizeof g_strip_applied_rev);
                memset(g_strip_applied_epoch, 0, sizeof g_strip_applied_epoch);
                g_strip_rt.epoch = __atomic_load_n(
                    &shm->hdr.reserved[3], __ATOMIC_ACQUIRE);
                g_strip_rt.band_count = strip_bands_hdr;
                uint32_t cur_f = __atomic_load_n(
                    &shm->hdr.reserved[1], __ATOMIC_ACQUIRE);
                if (!cur_f)
                    cur_f = __atomic_load_n(&shm->hdr.reserved[6], __ATOMIC_ACQUIRE);
                g_strip_rt.cur_field_id = cur_f;
                g_strip_rt.cur_field_bands =
                    (strip_bands_hdr && strip_bands_hdr < 32u)
                        ? ((1u << strip_bands_hdr) - 1u) : 0u;
                g_strip_rt.last_event_seq = __atomic_load_n(
                    &shm->hdr.reserved[5], __ATOMIC_ACQUIRE);
                g_strip_rt.seeded = 1;
                g_strip_rt.update_gen = 1;
                g_strip_rt.last_push_gen = 0;
                g_strip_rt.last_ready32 = g2v_mono_us32();
                g_strip_rt.seeds++;
                last_activity_us = now;
                g2v_log("strip seed blank epoch=%u events=%u bands=%u gen=%llu",
                        g_strip_rt.epoch, g_strip_rt.last_event_seq,
                        strip_bands_hdr, (unsigned long long)g_strip_gen);
            }

            uint32_t ev = __atomic_load_n(&shm->hdr.reserved[5],
                                          __ATOMIC_ACQUIRE);
            if (ev != g_strip_rt.last_event_seq || g_strip_rt.retry) {
                g_strip_rt.last_event_seq = ev;
                g_strip_rt.retry = 0;
                uint32_t bc = __atomic_load_n(&shm_ext->strips.hdr.band_count,
                                              __ATOMIC_ACQUIRE);
                if (bc < 4u) bc = 4u;
                if (bc > ODJI_CANVAS_STRIP_MAX_BANDS)
                    bc = ODJI_CANVAS_STRIP_MAX_BANDS;
                if (g_strip_rt.band_count != bc) {
                    g_strip_rt.band_count = bc;
                    g_strip_rt.cur_field_bands = 0u;
                }
                int epoch_changed = 0;
                uint32_t pidx[ODJI_CANVAS_STRIP_MAX_BANDS];
                odji_canvas_strip_band_t pdesc[ODJI_CANVAS_STRIP_MAX_BANDS];
                int pn = 0;
                int read_fail = 0;
                for (uint32_t i = 0; i < bc; i++) {
                    /* Skip unchanged bands before copying their pixels out of
                     * shared memory: read_band copies the full covered band
                     * into the stage buffer, which is far too expensive to do
                     * for all eight bands on every event. */
                    volatile const odji_canvas_strip_band_t *vb =
                        &shm_ext->strips.bands[i];
                    odji_u32 bs0 = __atomic_load_n(&vb->seq, __ATOMIC_ACQUIRE);
                    odji_u32 bepoch = __atomic_load_n(&vb->epoch, __ATOMIC_ACQUIRE);
                    if ((bs0 & 1u) == 0u && bs0 == g_strip_applied_seq[i] &&
                        bepoch == g_strip_applied_epoch[i])
                        continue;
                    odji_canvas_strip_band_t desc;
                    int rc = g2v_read_strip_desc(shm_ext, i, &desc);
                    if (rc != 0) {
                        g_strip_rt.retry = 1;
                        g_strip_rt.retries++;
                        read_fail = 1;
                        continue;
                    }
                    if (desc.epoch == 0u || desc.field_id == 0u) continue;
                    if (desc.epoch != g_strip_rt.epoch) {
                        epoch_changed = 1;
                        break;
                    }
                    if (g_strip_applied_seq[i] == desc.seq &&
                        g_strip_applied_epoch[i] == desc.epoch)
                        continue;
                    uint32_t af = g_strip_applied_field[i];
                    uint32_t ar = g_strip_applied_rev[i];
                    if (af != 0u &&
                        (desc.field_id < af ||
                         (desc.field_id == af && desc.revision <= ar))) {
                        g_strip_rt.bands_skipped++;
                        continue;
                    }
                    pidx[pn] = i;
                    pdesc[pn] = desc;
                    pn++;
                }
                /* Apply pending bands in (field_id, revision) order.  A new
                 * field's first band can become visible while repairs of the
                 * previous field are still pending; advancing cur_field_id
                 * out of order used to mark complete fields incomplete and
                 * overwrite new rows with stale repairs. */
                for (int a = 1; a < pn; a++) {
                    uint32_t ki = pidx[a];
                    odji_canvas_strip_band_t kd = pdesc[a];
                    int b = a - 1;
                    while (b >= 0 &&
                           (pdesc[b].field_id > kd.field_id ||
                            (pdesc[b].field_id == kd.field_id &&
                             pdesc[b].revision > kd.revision))) {
                        pidx[b + 1] = pidx[b];
                        pdesc[b + 1] = pdesc[b];
                        b--;
                    }
                    pidx[b + 1] = ki;
                    pdesc[b + 1] = kd;
                }
                for (int k = 0; k < pn; k++) {
                    uint32_t i = pidx[k];
                    odji_canvas_strip_band_t desc = pdesc[k];
                    /* Keep a new field pending when another band descriptor
                     * was torn this pass; retry after the failed band is
                     * readable so a field is never closed short a band. */
                    if (read_fail && desc.field_id > g_strip_rt.cur_field_id)
                        continue;
                    uint32_t af = g_strip_applied_field[i];
                    uint32_t ar = g_strip_applied_rev[i];
                    if (af != 0u &&
                        (desc.field_id < af ||
                         (desc.field_id == af && desc.revision <= ar))) {
                        g_strip_rt.bands_skipped++;
                        continue;
                    }
                    int copied = g2v_merge_strip_band_direct(
                        shm_ext, i, &desc, g_strip_shadow,
                        g_strip_master_ver, &g_strip_gen);
                    if (copied < 0) {
                        g_strip_rt.retry = 1;
                        g_strip_rt.retries++;
                        continue;
                    }
                    if (desc.field_id > g_strip_rt.cur_field_id) {
                        if (g_strip_rt.cur_field_id != 0u) {
                            g_strip_rt.fields_done++;
                            if (g_strip_rt.band_count &&
                                g_strip_rt.cur_field_bands !=
                                    ((1u << g_strip_rt.band_count) - 1u))
                                g_strip_rt.fields_incomplete++;
                        }
                        g_strip_rt.cur_field_id = desc.field_id;
                        g_strip_rt.cur_field_bands = 0u;
                    }
                    if (desc.field_id == g_strip_rt.cur_field_id && i < 32u)
                        g_strip_rt.cur_field_bands |= (1u << i);
                    g_strip_applied_seq[i] = desc.seq;
                    g_strip_applied_field[i] = desc.field_id;
                    g_strip_applied_rev[i] = desc.revision;
                    g_strip_applied_epoch[i] = desc.epoch;
                    g_strip_rt.bands_applied++;
                    if (desc.revision > 0u ||
                        (desc.flags & ODJI_STRIP_FLAG_REPAIR))
                        g_strip_rt.bands_repair++;
                    if (copied > 0) {
                        if (g_strip_rt.update_gen ==
                            g_strip_rt.last_push_gen)
                            g_strip_rt.last_ready32 = g2v_mono_us32();
                        g_strip_rt.update_gen++;
                        last_activity_us = now;
                    } else {
                        g_strip_rt.bands_skipped++;
                    }
                }
                if (epoch_changed) {
                    if (prep_buf) { g2v_buf_release(prep_buf); prep_buf = NULL; }
                    g_strip_rt.epochs++;
                    g2v_strip_reset_state();
                    g2v_log("strip band epoch changed -> reseeding");
                    usleep(100);
                    continue;
                }
                if (g_strip_rt.retry) {
                    /* A torn band or pre-empted read must be retried before
                     * scaling/pushing, but yield briefly so the spin does not
                     * steal CPU from the band writers. */
                    usleep(20);
                    continue;
                }
            }

            if (inplace) {
                /* Experimental in-place pipeline: one VIDEO0 buffer stays
                 * latched while each changed strip band is scaled once into
                 * it.  Writes avoid the panel scanline window; each panel
                 * period submits the same fb again (no full-frame rescale). */
                if (g_inplace_idx < 0) {
                    g_inplace_idx = 0;
                    g_bufs[g_inplace_idx].state = G2V_BUF_OURS;
                    memset(g_inplace_ver, 0, sizeof g_inplace_ver);
                    g_inplace_started = 0;
                    g2v_log("inplace strip pipeline enabled (buffer 0)");
                }
                g2v_buf_t *ib = &g_bufs[g_inplace_idx];
                uint32_t changed = 0;
                uint32_t t_scale0 = g2v_mono_us32();
                if (!g_inplace_started) {
                    g2v_scale_nv12_rows_fast(ib->y, ib->uv, ib->y_stride,
                                             ib->uv_stride, g_strip_shadow,
                                             0u, ODJI_CANVAS_H);
                    for (uint32_t k = 0; k < G2V_PAIR_ROWS; k++)
                        g_inplace_ver[k] = g_strip_master_ver[k];
                    g_inplace_started = 1;
                    changed = G2V_PAIR_ROWS;
                } else if (g_strip_rt.update_gen != g_strip_rt.last_push_gen) {
                    uint32_t k = 0;
                    uint32_t deferred = 0;
                    uint64_t last_v = __atomic_load_n(&g_vsync_last_us,
                                                      __ATOMIC_RELAXED);
                    uint64_t now_u = g2v_mono_us64();
                    uint32_t period = g2v_period_est_us(
                        __atomic_load_n(&g_vsync_period_q4,
                                        __ATOMIC_RELAXED) >> 4);
                    int have_scan = 0;
                    uint32_t scan_row = 0;
                    if (g_have_on_vsync && last_v && period &&
                        __atomic_load_n(&g_vsync_dt_n, __ATOMIC_RELAXED) > 0 &&
                        now_u >= last_v && now_u - last_v < 2ULL * period) {
                        /* now_u/last_v/period are microseconds; the panel timing
                         * constants below are nanoseconds. */
                        uint64_t since_ns = ((now_u - last_v) % period) * 1000ULL;
                        const uint64_t blank_ns = 16ULL * 8986ULL;
                        const uint64_t row_ns = 8986ULL;
                        const uint64_t active_ns = 1080ULL * row_ns;
                        if (since_ns >= blank_ns && since_ns - blank_ns < active_ns) {
                            scan_row = (uint32_t)((since_ns - blank_ns) / row_ns);
                            have_scan = 1;
                        }
                    }
                    while (k < G2V_PAIR_ROWS) {
                        while (k < G2V_PAIR_ROWS &&
                               g_inplace_ver[k] == g_strip_master_ver[k]) k++;
                        if (k >= G2V_PAIR_ROWS) break;
                        uint32_t k0 = k;
                        while (k < G2V_PAIR_ROWS &&
                               g_inplace_ver[k] != g_strip_master_ver[k]) k++;
                        uint32_t k1 = k;
                        uint32_t out0 = 6u * k0;
                        if (out0 > 0u) out0 -= 1u; /* luma vertical halo row */
                        uint32_t out1 = 6u * k1;
                        if (out1 < G2V_OUT_H) out1 += 1u;
                        const uint32_t margin = 128u;
                        if (have_scan &&
                            !(scan_row + margin < out0 ||
                              scan_row > out1 + margin)) {
                            deferred = 1;
                            continue;
                        }
                        g2v_scale_nv12_rows_fast(ib->y, ib->uv,
                                                 ib->y_stride,
                                                 ib->uv_stride,
                                                 g_strip_shadow,
                                                 2u * k0, 2u * k1);
                        for (uint32_t p = k0; p < k1; p++)
                            g_inplace_ver[p] = g_strip_master_ver[p];
                        changed += k1 - k0;
                    }
                    if (deferred) {
                        usleep(200);
                        continue;
                    }
                }
                scale_last = g2v_mono_us32() - t_scale0;
                if (changed || pushed == 0) {
                    uint32_t now32 = g2v_mono_us32();
                    uint32_t t_push0 = g2v_mono_us32();
                    int prc = 0;
                    if (pushed == 0) {
                        /* Latch the persistent buffer once; later updates are
                         * written in place. */
                        prc = p_push(inst, (int8_t)plane, &ib->fb);
                    }
                    push_last = g2v_mono_us32() - t_push0;
                    last_rc = prc;
                    if (prc == 0) {
                        last_push_us = g2v_mono_us64();
                        held_ui = 1;
                        g_strip_rt.last_push_gen = g_strip_rt.update_gen;
                        g_strip_rt.strip_pushes++;
                        pushed++;
                        uint32_t age_us = g_strip_rt.last_ready32
                            ? (now32 - g_strip_rt.last_ready32) : 0u;
                        g_strip_rt.last_ready32 =
                            (changed != 0) ? now32 : 0u;
                        lat_last = age_us;
                        lat_n++;
                        lat_sum += age_us;
                        if (age_us > lat_max) lat_max = age_us;
                        last_activity_us = now;
                        if (pushed == 1u || pushed == 10u ||
                            (pushed % 100u) == 0u) {
                            uint64_t vlast = __atomic_load_n(
                                &g_vsync_last_us, __ATOMIC_RELAXED);
                            uint32_t since_vs = vlast
                                ? (uint32_t)(g2v_mono_us64() - vlast) : 0u;
                            g2v_log("strip inplace pushed=%u last_rc=%d "
                                    "field=%u epoch=%u bands=%llu repair=%llu "
                                    "skip=%llu retry=%llu gen=%u "
                                    "dirty_pairs=%u age_us=%u avg_us=%u "
                                    "max_us=%u scale_us=%u push_us=%u "
                                    "pop=%u vsync=%u since_vs=%u "
                                    "vper=%u hold=%d mono_ms=%u "
                                    "fields_done=%llu fields_incomplete=%llu "
                                    "fail=%llu",
                                    pushed, last_rc, g_strip_rt.cur_field_id,
                                    g_strip_rt.epoch,
                                    (unsigned long long)g_strip_rt.bands_applied,
                                    (unsigned long long)g_strip_rt.bands_repair,
                                    (unsigned long long)g_strip_rt.bands_skipped,
                                    (unsigned long long)g_strip_rt.retries,
                                    g_strip_rt.update_gen, changed,
                                    lat_last, lat_n ? lat_sum / lat_n : 0u,
                                    lat_max, scale_last, push_last,
                                    (unsigned)__atomic_load_n(&g_pop_count,
                                                              __ATOMIC_RELAXED),
                                    __atomic_load_n(&g_vsync_count,
                                                    __ATOMIC_RELAXED),
                                    since_vs,
                                    __atomic_load_n(&g_vsync_period_q4,
                                                    __ATOMIC_RELAXED) >> 4,
                                    held_ui,
                                    (uint32_t)(g2v_mono_us64() / 1000ULL),
                                    (unsigned long long)g_strip_rt.fields_done,
                                    (unsigned long long)g_strip_rt.fields_incomplete,
                                    (unsigned long long)g_strip_rt.strip_fail);
                            lat_n = lat_sum = lat_max = 0u;
                        }
                    } else {
                        g_strip_rt.strip_fail++;
                        usleep(200);
                    }
                }
                usleep(500);
                continue;
            }

            if (g_strip_rt.update_gen != g_strip_rt.last_push_gen || prep_buf) {
                /* Prepare (scale) a free frame before the pacing wait.  Scaling
                 * 640x360 -> 1920x1080 ARGB takes several ms on the A53; doing
                 * it inside the pre-vsync window overran the 1 ms latch guard
                 * and pushed only after the next vsync. */
                if (!prep_buf) {
                    prep_buf = g2v_buf_acquire();
                    if (!prep_buf) { usleep(200); continue; }
                    uint32_t t_scale0 = g2v_mono_us32();
                    prep_dirty = g2v_scale_dirty_buf(prep_buf);
                    scale_last = g2v_mono_us32() - t_scale0;
                    prep_gen = g_strip_rt.update_gen;
                }
                /* Optional panel pacing: commit the already-scaled frame into
                 * the VOP just before the predicted next vsync instead of right
                 * after the previous one.  This keeps the queue at one frame
                 * while moving the frame as close as possible to panel latch. */
                if (pace_lead_us && g_have_on_vsync) {
                    uint64_t last_v = __atomic_load_n(&g_vsync_last_us,
                                                      __ATOMIC_RELAXED);
                    uint64_t vn = __atomic_load_n(&g_vsync_dt_n,
                                                  __ATOMIC_RELAXED);
                    if (vn > 0ULL && last_v) {
                        uint32_t period = g2v_period_est_us(
                            __atomic_load_n(&g_vsync_period_q4,
                                            __ATOMIC_RELAXED) >> 4);
                        /* next-cfg-offset-to-vsync is 500 us on G2; keep a
                         * 1000 us guard so the frame is queued before the
                         * frame-update IRQ selects it. */
                        if (!g2v_pace_ready(now, last_v, period,
                                            pace_lead_us, 1000u)) {
                            usleep(100);
                            continue;
                        }
                    }
                }
                /* Kernel VOP policy (static): the frame-update IRQ selects the
                 * newest queued frame, drops older pending frames, and pops the
                 * previously active frame only when it is replaced.  Keep up to
                 * two app-queued frames (one active/displaying + one pending)
                 * of the three buffers; never write a queued buffer. */
                if (g2v_queued_count() >= 2) {
                    usleep(200);
                    continue;
                }
                g2v_buf_t *b = prep_buf;
                uint32_t dirty_pairs = prep_dirty;
                prep_buf = NULL;
                if (g_have_on_pop) {
                    pthread_mutex_lock(&g_buf_mtx);
                    b->seq = g_push_seq++;
                    b->state = G2V_BUF_QUEUED;
                    pthread_mutex_unlock(&g_buf_mtx);
                }
                uint32_t t_push0 = g2v_mono_us32();
                int prc = p_push(inst, (int8_t)plane, &b->fb);
                push_last = g2v_mono_us32() - t_push0;
                last_rc = prc;
                if (prc == 0) {
                    last_push_us = g2v_mono_us64();
                    held_ui = 1;
                    g_strip_rt.last_push_gen = prep_gen;
                    g_strip_rt.strip_pushes++;
                    pushed++;
                    uint32_t now32 = g2v_mono_us32();
                    uint32_t age_us = g_strip_rt.last_ready32
                        ? (now32 - g_strip_rt.last_ready32) : 0u;
                    g_strip_rt.last_ready32 =
                        (g_strip_rt.update_gen != prep_gen) ? now32 : 0u;
                    lat_last = age_us;
                    lat_sum += age_us;
                    lat_n++;
                    if (age_us > lat_max) lat_max = age_us;
                    if (age_us > g_strip_rt.max_ready_age_us)
                        g_strip_rt.max_ready_age_us = age_us;
                    last_activity_us = now;
                    if (pushed == 1u || pushed == 10u ||
                        (pushed % 100u) == 0u) {
                        uint64_t vn = __atomic_load_n(&g_vsync_dt_n,
                                                      __ATOMIC_RELAXED);
                        uint64_t vsum = __atomic_load_n(&g_vsync_dt_sum,
                                                        __ATOMIC_RELAXED);
                        uint64_t vlast = __atomic_load_n(&g_vsync_last_us,
                                                         __ATOMIC_RELAXED);
                        uint32_t since_vs = vlast
                            ? (uint32_t)(g2v_mono_us64() - vlast) : 0u;
                        g2v_log("strip pushed=%u last_rc=%d field=%u epoch=%u "
                                "bands=%llu repair=%llu skip=%llu seeds=%llu "
                                "epochs=%llu retry=%llu "
                                "gen=%u dirty_pairs=%u age_us=%u avg_us=%u "
                                "max_us=%u scale_us=%u push_us=%u pop=%u "
                                "vsync=%u vdt=%u vavg=%llu vmax=%u since_vs=%u "
                                "vper=%u hold=%d mono_ms=%u "
                                "fields_done=%llu fields_incomplete=%llu "
                                "fail=%llu",
                                pushed, last_rc, g_strip_rt.cur_field_id,
                                g_strip_rt.epoch,
                                (unsigned long long)g_strip_rt.bands_applied,
                                (unsigned long long)g_strip_rt.bands_repair,
                                (unsigned long long)g_strip_rt.bands_skipped,
                                (unsigned long long)g_strip_rt.seeds,
                                (unsigned long long)g_strip_rt.epochs,
                                (unsigned long long)g_strip_rt.retries,
                                g_strip_rt.update_gen, dirty_pairs,
                                lat_last, lat_n ? lat_sum / lat_n : 0u,
                                lat_max, scale_last, push_last,
                                (unsigned)__atomic_load_n(&g_pop_count,
                                                          __ATOMIC_RELAXED),
                                (unsigned)__atomic_load_n(&g_vsync_count,
                                                          __ATOMIC_RELAXED),
                                __atomic_load_n(&g_vsync_dt_last,
                                                __ATOMIC_RELAXED),
                                (unsigned long long)(vn ? vsum / vn : 0u),
                                __atomic_load_n(&g_vsync_dt_max,
                                                __ATOMIC_RELAXED),
                                since_vs,
                                __atomic_load_n(&g_vsync_period_q4,
                                                __ATOMIC_RELAXED) >> 4,
                                held_ui,
                                (uint32_t)(g2v_mono_us64() / 1000ULL),
                                (unsigned long long)g_strip_rt.fields_done,
                                (unsigned long long)g_strip_rt.fields_incomplete,
                                (unsigned long long)g_strip_rt.strip_fail);
                        lat_n = lat_sum = lat_max = 0u;
                    }
                } else {
                    g_strip_rt.strip_fail++;
                    pthread_mutex_lock(&g_buf_mtx);
                    if (b->state == G2V_BUF_QUEUED) b->state = G2V_BUF_FREE;
                    pthread_mutex_unlock(&g_buf_mtx);
                    usleep(500);
                }
            } else {
                uint64_t idle_us = now - last_activity_us;
                usleep(idle_us < 100000ULL ? 500 : 2000);
            }
            continue;
        }

        /* ---- Legacy full-frame path (old producer or strip mode off) ---- */
        /* Cheap header-only precheck: never copy 921 KB unless a new completed
         * field is available, and never spin/copy while the writer is mid-update. */
        uint32_t cur_seq = __atomic_load_n(&shm->hdr.seq, __ATOMIC_ACQUIRE);
        if ((cur_seq & 1u) != 0u || cur_seq == last_seq) {
            uint64_t idle_us = now - last_activity_us;
            usleep(idle_us < 100000ULL ? 500 : 2000);
            continue;
        }
        /* The VOP pops the previously active frame only when a newer frame
         * replaces it, so queued_count()==1 is normal steady state (one
         * active/displaying + one pending fits in three buffers).  Keep the
         * same bound as strip mode; waiting for queued_count()==0 stalled
         * every legacy frame until the 50 ms timeout (~18 Hz / +9 ms). */
        if (g_have_on_pop) {
            if (g2v_queued_count() >= 2 && (now - last_push_us) < 50000ULL) {
                if (!gate_since) gate_since = now;
                usleep(200);
                continue;
            }
        }
        g2v_buf_t *b = g2v_buf_acquire();
        if (!b) {
            /* All buffers still in flight; keep the newest canvas pending
             * without copying it over and over. */
            usleep(500);
            continue;
        }
        uint32_t t_snap0 = g2v_mono_us32();
        if (odji_canvas_shm_read(shm, &g_snap, 3) != 0 ||
            g_snap.hdr.magic != ODJI_CANVAS_MAGIC ||
            g_snap.hdr.w != ODJI_CANVAS_W ||
            g_snap.hdr.h != ODJI_CANVAS_H ||
            (g_snap.hdr.mode != 1u && g_snap.hdr.mode != 2u) ||
            g_snap.hdr.seq == last_seq) {
            g2v_buf_release(b);
            usleep(100);
            continue;
        }
        last_seq = g_snap.hdr.seq;
        last_activity_us = g2v_mono_us64();
        uint32_t snap_us = (uint32_t)last_activity_us - t_snap0;
        if (g2v_field_half_black(&g_snap)) {
            g2v_buf_release(b);
            hb_skips++;
            usleep(300);
            continue;
        }
        if (gate_since) {
            /* Time this field spent waiting for the previous frame's pop. */
            uint32_t w = (uint32_t)(now - gate_since);
            gate_sum += w;
            if (w > gate_max) gate_max = w;
            gate_since = 0;
        }
        uint32_t t_scale0 = g2v_mono_us32();
#if defined(__aarch64__)
        if (wide)
            g2v_scale_wide(b->y, b->uv, b->y_stride, b->uv_stride, g_snap.pixels);
        else
#endif
            g2v_scale_3x_nv12(b->y, b->uv, b->y_stride, b->uv_stride, g_snap.pixels);
        scale_last = g2v_mono_us32() - t_scale0;
        snap_sum += snap_us;
        scale_sum += scale_last;
        if (snap_us > snap_max) snap_max = snap_us;
        if (scale_last > scale_max) scale_max = scale_last;
        samples++;
        if (g_have_on_pop) {
            pthread_mutex_lock(&g_buf_mtx);
            b->seq = g_push_seq++;
            b->state = G2V_BUF_QUEUED;
            pthread_mutex_unlock(&g_buf_mtx);
        }
        uint32_t t_push0 = g2v_mono_us32();
        int prc = p_push(inst, (int8_t)plane, &b->fb);
        push_last = g2v_mono_us32() - t_push0;
        last_rc = prc;
        if (prc == 0) last_push_us = g2v_mono_us64();
        if (prc != 0 && g_have_on_pop) {
            pthread_mutex_lock(&g_buf_mtx);
            if (b->state == G2V_BUF_QUEUED) b->state = G2V_BUF_FREE;
            pthread_mutex_unlock(&g_buf_mtx);
        }
        if (prc == 0) held_ui = 1;
        uint32_t ready_us = g_snap.hdr.reserved[2];
        uint32_t epoch = g_snap.hdr.reserved[3];
        uint32_t age_us = epoch ? (g2v_mono_us32() - ready_us) : 0u;
        if (epoch) {
            lat_last = age_us;
            lat_sum += age_us;
            lat_n++;
            if (age_us > lat_max) lat_max = age_us;
        }
        if (prc == 0) {
            push_ok++;
            /* Canvas fields that never reached the panel: the daemon withheld
             * them or this loop was still busy with the previous one. */
            uint32_t fid = g_snap.hdr.reserved[1];
            if (have_fid) {
                uint32_t dfid = fid - last_fid;
                if (dfid > 1u && dfid < 100000u) field_skips += dfid - 1u;
            }
            last_fid = fid;
            have_fid = 1;
            /* age_us stops at the push.  The frame is shown at the next
             * vsync that is still more than 500 us away; add that wait. */
            uint64_t vlast = __atomic_load_n(&g_vsync_last_us, __ATOMIC_RELAXED);
            vper_last = __atomic_load_n(&g_vsync_period_q4, __ATOMIC_RELAXED) >> 4;
            if (g_have_on_vsync && vlast && vper_last && epoch &&
                last_push_us >= vlast) {
                svs_last = (uint32_t)(last_push_us - vlast);
                uint32_t l = age_us + g2v_latch_wait_us(svs_last, vper_last, 500u);
                latch_sum += l;
                latch_n++;
                if (l > latch_max) latch_max = l;
            }
        } else {
            push_fail++;
        }
        pushed++;
        if (pushed == 1u || pushed == 10u || (pushed % 300u) == 0u) {
            g2v_log("pushed=%u last_rc=%d seq=%u field=%u onpop=%d pop=%u "
                    "age_us=%u avg_us=%u max_us=%u scale_us=%u push_us=%u "
                    "hold=%d gate_us=%u/%u vper=%u since_vs=%u "
                    "est_latch_us=%u/%u skip=%u fail=%u hb=%u "
                    "wide=%d samples=%u snap_us=%u/%u scale_window_us=%u/%u "
                    "push_ok=%u mono_ms=%u epoch=%u",
                    pushed, last_rc, last_seq, g_snap.hdr.reserved[1],
                    g_have_on_pop, (unsigned)__atomic_load_n(&g_pop_count, __ATOMIC_RELAXED),
                    lat_last, lat_n ? lat_sum / lat_n : 0u, lat_max,
                    scale_last, push_last, held_ui,
                    lat_n ? gate_sum / lat_n : 0u, gate_max, vper_last, svs_last,
                    latch_n ? latch_sum / latch_n : 0u, latch_max,
                    field_skips, push_fail, hb_skips,
                    wide, samples, snap_sum / samples, snap_max,
                    scale_sum / samples, scale_max, push_ok,
                    (uint32_t)(g2v_mono_us64() / 1000ULL), epoch);
            snap_sum = snap_max = scale_sum = scale_max = samples = 0;
            lat_n = lat_sum = lat_max = 0u;
            gate_sum = gate_max = 0u;
            latch_sum = latch_max = latch_n = 0u;
            field_skips = push_fail = hb_skips = 0u;
        }
    }

    if (shm) munmap((void *)(uintptr_t)shm, shm_map_size);
    if (p_release) p_release(inst, plane);

cleanup_mem:
    g2v_free_frames(p_fb_free);
    return NULL;
}

static void g2v_build_paths(const char *dir)
{
    snprintf(g2v_dir, sizeof g2v_dir, "%s", dir);
    snprintf(g2v_shm_path, sizeof g2v_shm_path, "%s/sdr-canvas.shm", dir);
    snprintf(g2v_disable_flag, sizeof g2v_disable_flag, "%s/g2-video0-off", dir);
    snprintf(g2v_strip_off_flag, sizeof g2v_strip_off_flag, "%s/g2-video0-nostrip", dir);
    snprintf(g2v_wide_flag, sizeof g2v_wide_flag, "%s/g2-video0-wide", dir);
    snprintf(g2v_inplace_flag, sizeof g2v_inplace_flag, "%s/g2-video0-inplace", dir);
    snprintf(g2v_pace_flag, sizeof g2v_pace_flag, "%s/g2-video0-pace", dir);
    snprintf(g2v_log_path, sizeof g2v_log_path, "%s/g2-video0.log", dir);
}

static int g2v_read_kv(const char *path, const char *key, char *out, size_t n)
{
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[512];
    size_t klen = strlen(key);
    int ok = -1;
    while (fgets(line, sizeof line, f)) {
        if (!strncmp(line, key, klen) && line[klen] == '=') {
            char *v = line + klen + 1;
            v[strcspn(v, "\r\n")] = 0;
            snprintf(out, n, "%s", v);
            ok = 0;
            break;
        }
    }
    fclose(f);
    return ok;
}

static int g2v_find_pigeon(char *out, size_t n)
{
    DIR *d = opendir(TG_PATH_USB_SYSFS);
    if (!d) return -1;
    struct dirent *e;
    int found = -1;
    while ((e = readdir(d)) != NULL) {
        if (e->d_name[0] == '.' || strchr(e->d_name, ':')) continue;
        char p[512], v[32] = "", pid[32] = "", bus[32] = "", dev[32] = "";
        snprintf(p, sizeof p, "%s/%s/idVendor", TG_PATH_USB_SYSFS, e->d_name);
        FILE *f = fopen(p, "r"); if (f) { if (fgets(v, sizeof v, f)) {} fclose(f); }
        snprintf(p, sizeof p, "%s/%s/idProduct", TG_PATH_USB_SYSFS, e->d_name);
        f = fopen(p, "r"); if (f) { if (fgets(pid, sizeof pid, f)) {} fclose(f); }
        if (strtol(v, NULL, 16) != 0x2ca3 || strtol(pid, NULL, 16) != 0x5002) continue;
        snprintf(p, sizeof p, "%s/%s/busnum", TG_PATH_USB_SYSFS, e->d_name);
        f = fopen(p, "r"); if (f) { if (fgets(bus, sizeof bus, f)) {} fclose(f); }
        snprintf(p, sizeof p, "%s/%s/devnum", TG_PATH_USB_SYSFS, e->d_name);
        f = fopen(p, "r"); if (f) { if (fgets(dev, sizeof dev, f)) {} fclose(f); }
        long b = strtol(bus, NULL, 10), dn = strtol(dev, NULL, 10);
        if (b > 0 && dn > 0) {
            snprintf(out, n, "%s/%03ld/%03ld", TG_PATH_USB_NODES, b, dn);
            found = 0;
            break;
        }
    }
    closedir(d);
    return found;
}

static pid_t g_daemon_pid = -1;
static uint64_t g_daemon_retry_us;
static char g_cpu_prev[32];

static void g2v_cpu_boost(void)
{
    const char *speed = "/sys/devices/system/cpu/cpufreq/policy0/scaling_setspeed";
    FILE *f = fopen(speed, "r");
    if (!f) return;
    if (fgets(g_cpu_prev, sizeof g_cpu_prev, f)) g_cpu_prev[strcspn(g_cpu_prev, "\r\n")] = 0;
    fclose(f);
    for (int c = 1; c < 4; c++) {
        char p[96];
        snprintf(p, sizeof p, "/sys/devices/system/cpu/cpu%d/online", c);
        f = fopen(p, "w");
        if (f) { fputs("1\n", f); fclose(f); }
    }
    f = fopen(speed, "w");
    if (f) {
        fputs("1200000\n", f);
        fclose(f);
    }
    g2v_log("cpu boost: %s -> 1200000", g_cpu_prev[0] ? g_cpu_prev : "?");
}

static void g2v_cpu_restore(void)
{
    if (!g_cpu_prev[0]) return;
    FILE *f = fopen("/sys/devices/system/cpu/cpufreq/policy0/scaling_setspeed", "w");
    if (f) {
        fprintf(f, "%s\n", g_cpu_prev);
        fclose(f);
    }
}

static void g2v_pin_cpu(int cpu)
{
#if defined(__aarch64__)
    unsigned long mask = 1UL << (unsigned)cpu;
    register unsigned long x0 __asm__("x0") = 0;
    register unsigned long x1 __asm__("x1") = 8;
    register unsigned long x2 __asm__("x2") = (unsigned long)&mask;
    register unsigned long x8 __asm__("x8") = 122;
    __asm__ volatile("svc 0" : "+r"(x0) : "r"(x1), "r"(x2), "r"(x8) : "memory");
    {
        register long y0 __asm__("x0") = 0;
        register long y1 __asm__("x1") = 0;
        register long y2 __asm__("x2") = -10;
        register long y8 __asm__("x8") = 140; /* setpriority(PRIO_PROCESS, 0, -10) */
        __asm__ volatile("svc 0" : "+r"(y0) : "r"(y1), "r"(y2), "r"(y8) : "memory");
    }
    {
        /* Keep the strip worker in the RT class above the stock dji_sdrs
         * threads (SCHED_RR priority 19) on CPU3 so a scheduler burst cannot
         * pause band handling long enough to coalesce fields. */
        struct { int prio; } sp;
        sp.prio = 50;
        register long z0 __asm__("x0") = 0;
        register long z1 __asm__("x1") = 1; /* SCHED_FIFO */
        register long z2 __asm__("x2") = (long)&sp;
        register long z8 __asm__("x8") = 119; /* sched_setscheduler */
        __asm__ volatile("svc 0" : "+r"(z0) : "r"(z1), "r"(z2), "r"(z8) : "memory");
    }
#else
    (void)cpu;
#endif
}

static void g2v_daemon_start(const char *run_dir, const char *ipc_dir)
{
    char self[512], bin[560];
    ssize_t n = readlink("/proc/self/exe", self, sizeof self - 1);
    if (n <= 0) return;
    self[n] = 0;
    char *base = strrchr(self, '/');
    if (!base) return;
    snprintf(bin, sizeof bin, "%.*s/analog_g2_daemon", (int)(base - self), self);
    char usb[128];
    if (g2v_find_pigeon(usb, sizeof usb) < 0) {
        g2v_log("no Pigeon USB device (2ca3:5002) found; run the G2 host bringup first");
        return;
    }
    char freq[32] = "5658", std[16] = "ntsc";
    char conf[512];
    const char *data = getenv("TG_DATA_DIR");
    if (data && data[0] == '/') {
        snprintf(conf, sizeof conf, "%s/analog.conf", data);
        g2v_read_kv(conf, "freq_mhz", freq, sizeof freq);
        g2v_read_kv(conf, "standard", std, sizeof std);
    }
    const char *std_arg = !strcmp(std, "pal") ? "--pal" : "--ntsc";
    char *argv[] = { bin, "--phase-i8", "--strips", "8", "--freq", freq,
                     std_arg, "--pq", "sharp", "--deemph", "off", "--despiker", "neighbor",
                     "--dir", (char *)ipc_dir, usb, NULL };
    pid_t pid = fork();
    if (pid == 0) {
        setsid();
        int nul = open("/dev/null", O_RDONLY);
        if (nul >= 0) { dup2(nul, 0); if (nul > 0) close(nul); }
        char logp[320];
        snprintf(logp, sizeof logp, "%s/pigeon-daemon.log", run_dir);
        int lf = open(logp, O_WRONLY | O_CREAT | O_TRUNC, 0644);
        if (lf >= 0) { dup2(lf, 1); dup2(lf, 2); if (lf > 2) close(lf); }
        execv(bin, argv);
        _exit(127);
    }
    if (pid > 0) g_daemon_pid = pid;
}

/* Start the Pigeon stream daemon when the host companion brings Pigeon up
 * after the mod was opened, and restart it if the volatile Pigeon image is
 * reloaded (the USB devnode changes). */
static void g2v_daemon_ensure(const char *run_dir, const char *ipc_dir)
{
    uint64_t now = g2v_mono_us64();
    if (now - g_daemon_retry_us < 1000000ULL) return;
    g_daemon_retry_us = now;
    if (g_daemon_pid > 0) {
        int st = 0;
        pid_t r = waitpid(g_daemon_pid, &st, WNOHANG);
        if (r != g_daemon_pid) return;
        g2v_log("daemon exited (status=%d); waiting for Pigeon", st);
        g_daemon_pid = -1;
    }
    char usb[128];
    if (g2v_find_pigeon(usb, sizeof usb) < 0) return;
    g2v_daemon_start(run_dir, ipc_dir);
}

static void g2v_daemon_stop(void)
{
    if (g_daemon_pid > 0) {
        int fd = open(g_cmd_path, O_WRONLY | O_CREAT | O_TRUNC, 0666);
        if (fd >= 0) { (void)!write(fd, "stop\n", 5); close(fd); }
        for (int i = 0; i < 15; i++) {
            int st;
            if (waitpid(g_daemon_pid, &st, WNOHANG) == g_daemon_pid) { g_daemon_pid = -1; return; }
            usleep(100000);
        }
        kill(g_daemon_pid, SIGTERM);
        usleep(200000);
        kill(g_daemon_pid, SIGKILL);
        waitpid(g_daemon_pid, NULL, 0);
        g_daemon_pid = -1;
    }
}

int main(void)
{
    const char *run = getenv("TG_RUN_DIR");
    if (!run || run[0] != '/') {
        fprintf(stderr, "analog_g2: TG_RUN_DIR is not set\n");
        return 1;
    }
    snprintf(g_run_dir, sizeof g_run_dir, "%s", run);
    snprintf(g_ipc_dir, sizeof g_ipc_dir, "%s/tinkerglass-analog", TG_PATH_RAM_TMP);
    mkdir(g_ipc_dir, 0755);
    snprintf(g_cmd_path, sizeof g_cmd_path, "%s/analog.cmd", g_ipc_dir);
    g2v_build_paths(run);
    g2v_log_init();
    snprintf(g2v_shm_path, sizeof g2v_shm_path, "%s/sdr-canvas.shm", g_ipc_dir);
    g2v_cpu_boost();
    signal(SIGTERM, g2v_signal);
    signal(SIGINT, g2v_signal);
    signal(SIGPIPE, SIG_IGN);
    char kp[256];
    snprintf(kp, sizeof kp, "%s/%s", TG_PATH_INPUT_DIR, TG_G2_KEY_BUTTON_DEV);
    g_key_fd = open(kp, O_RDONLY | O_CLOEXEC | O_NONBLOCK);
    g2v_daemon_start(run, g_ipc_dir);
    g2v_pin_cpu(2);
    g_run = 1;
    g2v_worker_main(NULL);
    g_run = 0;
    g2v_daemon_stop();
    g2v_cpu_restore();
    if (g_key_fd >= 0) close(g_key_fd);
    g2v_release_lease();
    g2v_log_flush(500);
    return 0;
}

#endif /* ODJI_G2_VIDEO0_TEST */
