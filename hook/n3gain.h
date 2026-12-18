// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * N3 RFIC receive-gain runtime (Goggles N3, fw 01.00.0900; ported from analog-n3's
 * s2_ap_hook.c g3_set_rx_gain, GPL-3.0-or-later, combined under AGPLv3 section 13).
 * Smooth 5.8 GHz gain steps and complement-checked in-band gain word ported from
 * OpenN3Display v0.4.2 sdr/n3_gain_map.h (Copyright (C) 2026 nitinbngowda,
 * GPL-3.0-or-later, combined under AGPLv3 section 13).
 * Pure decision logic + register-level helper functions shared with the hook and the host test.
 * The 17-word 5.8 GHz gain LUT (0x16..0x06) drives L1C's own SPI sequencer; the AP hook
 * patches it, the CH0/CH1 SPI templates and CH1's live register (r21=0x7c, r25).
 */
#ifndef ANALOG_N3GAIN_H
#define ANALOG_N3GAIN_H

#include <stdint.h>

#define CMD_N3_GAIN 45u   /* a0: 0..13 / 0xff restore / 0x80000000|(r21<<8)|r25, a1: mask (CH1 only on N3) */
#define N3GAIN_LUT_LEN 17u
#define N3GAIN_STEPS 14u
#define N3GAIN_STOCK_IDX 12u
#define N3GAIN_STOCK_R21 0x7cu
#define N3GAIN_STOCK_R25 0x16u
#define N3GAIN_RESTORE_ARG 0xffu
#define N3GAIN_CUSTOM_FLAG 0x80000000u
#define N3GAIN_INBAND_MARK 0x20470000u
#define N3GAIN_INBAND_NONE 0xffffffffu

/* Smooth 14-step monotonic 5.8 GHz RX gain table (r25; r21 stays 0x7c).
 * Only bits 4:0 change gain (~2-3 dB per code on N3). Replaces the shipped
 * 0x08 -> 0x0e (~15-17 dB) jump with 0x0a/0x0c while keeping 0x00, 0x16, 0x17. */
static const uint8_t n3gain_r25_table[N3GAIN_STEPS] = {
    0x00u, 0x02u, 0x04u, 0x06u, 0x08u, 0x0au, 0x0cu,
    0x0eu, 0x10u, 0x12u, 0x14u, 0x15u, 0x16u, 0x17u
};

static inline uint32_t n3gain_code(int idx)
{
    return n3gain_r25_table[idx < 0 ? 0 : (idx >= (int)N3GAIN_STEPS ? (int)N3GAIN_STEPS - 1 : idx)];
}

/* Displayed attenuation relative to stock index 12 (2 dB/step convention). */
static inline int n3gain_atten_db(int idx)
{
    return idx >= 13 ? -5 : (12 - idx) * 2;
}

/* Pack index into a complement-checked in-band gain word (never collides with bw 0/4/5). */
static inline uint32_t n3gain_pack(int idx)
{
    const uint32_t c = n3gain_code(idx);
    return N3GAIN_INBAND_MARK | ((c ^ 0xffu) << 8) | c;
}

/* Return gain code only for the 14 valid packed words, else N3GAIN_INBAND_NONE. */
static inline uint32_t n3gain_unpack(uint32_t a2)
{
    if ((a2 & 0xffff0000u) != N3GAIN_INBAND_MARK) return N3GAIN_INBAND_NONE;
    for (int i = 0; i < (int)N3GAIN_STEPS; i++) if (a2 == n3gain_pack(i)) return a2 & 0xffu;
    return N3GAIN_INBAND_NONE;
}

/* Encode index as the raw CMD_N3_GAIN argument (0x80000000 | (0x7c << 8) | code). */
static inline uint32_t n3gain_usb_arg(int idx)
{
    return N3GAIN_CUSTOM_FLAG | (N3GAIN_STOCK_R21 << 8) | n3gain_code(idx);
}

/* Decode a CMD_N3_GAIN a0 argument: 0xff restore stock, 0x80000000|(r21<<8)|r25 custom,
 * else index 0..13 (clamped to 12 above 13 as analog-n3 does). Returns restore flag. */
static inline int n3gain_select(uint32_t arg, uint32_t *r21, uint32_t *r25, int *custom)
{
    if (arg == N3GAIN_RESTORE_ARG) {
        *r21 = N3GAIN_STOCK_R21;
        *r25 = N3GAIN_STOCK_R25;
        *custom = 0;
        return 1;
    }
    if (arg & N3GAIN_CUSTOM_FLAG) {
        *r21 = (arg >> 8) & 0xfeu;
        *r25 = arg & 0x7fu;
        *custom = 1;
        return 0;
    }
    uint32_t idx = (arg > 13u) ? N3GAIN_STOCK_IDX : arg;
    *r21 = N3GAIN_STOCK_R21;
    *r25 = n3gain_r25_table[idx];
    *custom = (idx != N3GAIN_STOCK_IDX) ? 1 : 0;
    return 0;
}

/* Convert a relative receiver gain in dB (-40..+40, 0 = stock) to a N3 table index:
 * table span -39 .. +4.9 dB, index 12 = stock 0 dB. */
/* N3 CH0 (ANT2/ANT3) gain table (analog-n3 s2_sdr_daemon.c N3_CH0_TAB, rf_nvram band 4, highest gain first).
 * r2d takes the next entry: value 0x1211 = idx 4 (the analog-n3 default; idx 8 is ~1.5 dB lower, most sensitive
 * without overload; stock tune leaves idx 20 = 0x4847). The CH0 AGC only walks idx 4..31. */
#define N3_CH0_TAB_LEN 46u
#define N3_CH0_DEFAULT_IDX 4u
#define N3_CH0_MAX_IDX 31u
#define N3_CH0_STOCK_R25 0x48u
#define N3_CH0_STOCK_R2D 0x47u
#define N3_CH0_TPL_STOCK_R25 0x26u
#define N3_CH0_TPL_STOCK_R2D 0x47u
static const uint8_t n3_ch0_tab[N3_CH0_TAB_LEN] = {
    0x16, 0x15, 0x14, 0x13, 0x12, 0x11, 0x10, 0x0f, 0x0e, 0x0d, 0x0c, 0x0b, 0x0a, 0x09, 0x08, 0x07, 0x06,
    0x28, 0x27, 0x26, 0x48, 0x47, 0x46, 0x45, 0x44, 0x43, 0x6b, 0x6a, 0x69, 0x68, 0x67, 0x66,
    0x8b, 0x8a, 0x89, 0x88, 0x87, 0x86, 0x85, 0x84, 0x83, 0x82, 0x81, 0x80, 0x80, 0x08
};

static inline uint32_t n3gain_index_for_db(int db)
{
    int idx = (int)(((double)db + 39.0) * 13.0 / 43.9 + 0.5);
    if (idx < 0) idx = 0;
    if (idx > 13) idx = 13;
    return (uint32_t)idx;
}

/* LUT words: restore writes the saved original words, else every word becomes r25. */
static inline void n3gain_lut_fill(uint32_t *out, const uint32_t *orig, uint32_t r25, int restore)
{
    for (uint32_t i = 0; i < N3GAIN_LUT_LEN; i++) out[i] = restore ? orig[i] : r25;
}

/* Full CH0 template patch: words at offsets 0, 4, 20, 24, 32, 36 from the template base.
 * Only the standard RX gain block (0x251x) is rewritten; calibration 0x2548 stays intact. */
static inline void n3gain_patch_full(uint32_t orig0, uint32_t orig1, uint32_t r25, uint32_t r21, uint32_t out[6])
{
    const uint32_t hi = (r21 & 0xfeu) | 1u, lo = r21 & 0xfeu;
    out[0] = ((orig0 & 0xfff0u) == 0x2510u) ? (0x2500u | (r25 & 0x7fu)) : orig0;
    out[1] = ((orig0 & 0xfff0u) == 0x2510u) ? (0x2d00u | (r25 & 0x7fu)) : orig1;
    out[2] = 0x2100u | hi;
    out[3] = 0x2100u | lo;
    out[4] = 0x2900u | hi;
    out[5] = 0x2900u | lo;
}

/* Short CH0 template patch: words at offsets 0, 8, 12 from the template base. */
static inline void n3gain_patch_short(uint32_t r21, uint32_t out[3])
{
    const uint32_t hi = (r21 & 0xfeu) | 1u, lo = r21 & 0xfeu;
    out[0] = 0x2100u | lo;
    out[1] = 0x2900u | hi;
    out[2] = 0x2900u | lo;
}

/* Live CH1 SPI sequence: page 0x7c, r25 into 0x25 and 0x2d, r21 (hi then lo) into 0x21 and 0x29. */
static inline void n3gain_live_spi(uint32_t r21, uint32_t r25, uint8_t out[7][2])
{
    const uint32_t hi = (r21 & 0xfeu) | 1u, lo = r21 & 0xfeu;
    static const uint8_t seq[7][2] = {
        { 0x7cu, 0x00u }, { 0x25u, 0x00u }, { 0x2du, 0x00u }, { 0x21u, 0x00u },
        { 0x21u, 0x00u }, { 0x29u, 0x00u }, { 0x29u, 0x00u }
    };
    uint8_t v[7] = { 0x00u, (uint8_t)(r25 & 0x7fu), (uint8_t)(r25 & 0x7fu), (uint8_t)hi, (uint8_t)lo, (uint8_t)hi, (uint8_t)lo };
    for (int i = 0; i < 7; i++) { out[i][0] = seq[i][0]; out[i][1] = v[i]; }
}

/* Full-template match at word a (0x217c) inside the scanned DTCM region. prev/next are the
 * seven words around it at offsets -16,-12,-8,-4,+4,+8,+12 (a+16 is 0x0780 separately). */
static inline int n3gain_is_full_template(const uint32_t prev[6], uint32_t a_ok, uint32_t next_0760)
{
    return a_ok && prev[0] == 0x0780u && prev[1] == 0x7c00u && prev[2] == 0x2001u && prev[3] == 0x217du &&
           prev[4] == 0x2801u && prev[5] == 0x297du && next_0760 == 0x297cu;
}

#endif /* ANALOG_N3GAIN_H */
