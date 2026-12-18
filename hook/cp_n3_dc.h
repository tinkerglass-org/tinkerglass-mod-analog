// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * N3 CP DC (I/Q offset) tracker, ported from analog-n3 s2_cp_hook_n3.c (GPL-3.0-or-later,
 * combined under AGPLv3 section 13). Pure logic shared by the N3 CP hook and the host test:
 * circle midpoint (min+max)/2 gated on a balanced full-circle span, 1/16 EMA, 1/8 envelope EMA.
 */
#ifndef ANALOG_CP_N3_DC_H
#define ANALOG_CP_N3_DC_H

#include <stdint.h>

static inline uint32_t n3cp_update_dc(
    const uint32_t *src, uint32_t word_stride, uint32_t n_samps,
    int32_t *io_dci, int32_t *io_dcq, uint32_t *io_ma, int cold_seed)
{
    uint32_t cnt = (n_samps < 128u) ? n_samps : 128u;
    if (cnt == 0u) cnt = 1u;
    const uint32_t step = (n_samps / cnt) * word_stride;
    const int32_t dci = *io_dci >> 10, dcq = *io_dcq >> 10;
    int32_t min_i = 32767, max_i = -32768, min_q = 32767, max_q = -32768;
    uint32_t es = 0u;
    for (uint32_t k = 0u; k < cnt; k++) {
        const uint32_t w = src[k * step];
        const int32_t vi = (int16_t)(w & 0xffffu), vq = (int16_t)(w >> 16);
        if (vi < min_i) min_i = vi;
        if (vi > max_i) max_i = vi;
        if (vq < min_q) min_q = vq;
        if (vq > max_q) max_q = vq;
        int32_t di = vi - dci; if (di < 0) di = -di;
        int32_t dq = vq - dcq; if (dq < 0) dq = -dq;
        es += (uint32_t)(di + dq);
    }
    const uint32_t ma = es / (cnt << 1);
    const int32_t sp_i = max_i - min_i, sp_q = max_q - min_q;
    /* Q10 midpoint. The sum of two signed 16-bit samples fits after scaling,
     * and multiplication is defined for negative offsets too. */
    const int32_t mi = (min_i + max_i) * 512, mq = (min_q + max_q) * 512;
    if (cold_seed) {
        *io_dci = mi; *io_dcq = mq;
        *io_ma  = ma;
    } else {
        /* Only update DC when both I and Q spans exceed 2.5*ma (>240 deg circle). */
        const int32_t m = (int32_t)(*io_ma);
        const int32_t min_sp = (m << 1) + (m >> 1);
        if (n_samps >= 128u && sp_i >= min_sp && sp_q >= min_sp) {
            *io_dci += (mi - *io_dci) >> 4;
            *io_dcq += (mq - *io_dcq) >> 4;
        }
        *io_ma = (*io_ma == 0u) ? ma : ((*io_ma * 7u + ma) >> 3);
    }
    const int32_t hi = (*io_dci + 512) >> 10, hq = (*io_dcq + 512) >> 10;   /* rounded */
    return ((uint32_t)(uint16_t)(int16_t)hi) | ((uint32_t)(uint16_t)(int16_t)hq << 16);
}

#endif /* ANALOG_CP_N3_DC_H */
