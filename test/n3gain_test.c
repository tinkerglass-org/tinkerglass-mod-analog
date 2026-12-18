// SPDX-License-Identifier: AGPL-3.0-or-later
/* Gain map checks based on OpenN3Display v0.4.2, Copyright (C) 2026 nitinbngowda. */
#include "../hook/n3gain.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

int main(void)
{
    uint32_t r21 = 0, r25 = 0;
    int custom = 0;
    CHECK(n3gain_select(N3GAIN_STOCK_IDX, &r21, &r25, &custom) == 0 && r21 == 0x7cu && r25 == 0x16u && custom == 0);
    CHECK(n3gain_select(0, &r21, &r25, &custom) == 0 && r21 == 0x7cu && r25 == 0x00u && custom == 1);
    CHECK(n3gain_select(5, &r21, &r25, &custom) == 0 && r25 == 0x0au && custom == 1);
    CHECK(n3gain_select(6, &r21, &r25, &custom) == 0 && r25 == 0x0cu && custom == 1);
    CHECK(n3gain_select(7, &r21, &r25, &custom) == 0 && r25 == 0x0eu && custom == 1);
    CHECK(n3gain_select(13, &r21, &r25, &custom) == 0 && r25 == 0x17u);
    CHECK(n3gain_select(200, &r21, &r25, &custom) == 0 && r25 == 0x16u && custom == 0); // >13 -> stock idx 12
    CHECK(n3gain_select(0xffu, &r21, &r25, &custom) == 1 && r21 == 0x7cu && r25 == 0x16u && custom == 0);
    CHECK(n3gain_select(0x80000000u | (0x3cu << 8) | 0x09u, &r21, &r25, &custom) == 0 && r21 == 0x3cu && r25 == 0x09u && custom == 1);

    /* OpenN3Display smooth table invariants: 1-2 code steps, monotonic attenuation, exact in-band packing. */
    for (int i = 1; i < (int)N3GAIN_STEPS; i++) {
        int d = (int)n3gain_code(i) - (int)n3gain_code(i - 1);
        CHECK(n3gain_code(i) < 0x20u && (d == 1 || d == 2));
        CHECK(n3gain_atten_db(i - 1) > n3gain_atten_db(i));
    }
    CHECK(n3gain_atten_db(12) == 0 && n3gain_atten_db(13) < 0);
    CHECK(n3gain_code(-5) == 0x00u && n3gain_code(99) == 0x17u);
    for (int i = 0; i < (int)N3GAIN_STEPS; i++) {
        uint32_t w = n3gain_pack(i);
        CHECK(n3gain_unpack(w) == n3gain_code(i));
        CHECK(w != 0u && w != 4u && w != 5u);
        CHECK(n3gain_usb_arg(i) == (N3GAIN_CUSTOM_FLAG | (0x7cu << 8) | n3gain_code(i)));
    }
    CHECK(n3gain_unpack(0u) == N3GAIN_INBAND_NONE && n3gain_unpack(4u) == N3GAIN_INBAND_NONE && n3gain_unpack(5u) == N3GAIN_INBAND_NONE);
    int accepted = 0;
    for (uint32_t v = 0u; v < 0x10000u; v++) accepted += n3gain_unpack(N3GAIN_INBAND_MARK | v) != N3GAIN_INBAND_NONE;
    CHECK(accepted == (int)N3GAIN_STEPS);

    CHECK(n3gain_index_for_db(0) == 12);
    CHECK(n3gain_index_for_db(40) == 13);
    CHECK(n3gain_index_for_db(-40) == 0);
    CHECK(n3gain_index_for_db(100) == 13);
    CHECK(n3gain_index_for_db(-100) == 0);

    uint32_t orig[17], out[17], restored[17];
    for (uint32_t i = 0; i < 17; i++) orig[i] = 0x16u - i;
    n3gain_lut_fill(out, orig, 0x10u, 0);
    for (uint32_t i = 0; i < 17; i++) CHECK(out[i] == 0x10u);
    n3gain_lut_fill(restored, orig, 0x10u, 1);
    for (uint32_t i = 0; i < 17; i++) CHECK(restored[i] == orig[i]);

    uint32_t full[6];
    n3gain_patch_full(0x2515u, 0x2d05u, 0x10u, 0x7cu, full);
    CHECK(full[0] == 0x2510u && full[1] == 0x2d10u);
    CHECK(full[2] == 0x217du && full[3] == 0x217cu && full[4] == 0x297du && full[5] == 0x297cu);
    n3gain_patch_full(0x2548u, 0x1111u, 0x10u, 0x7cu, full);   // calibration untouched
    CHECK(full[0] == 0x2548u && full[1] == 0x1111u);
    n3gain_patch_full(0x2515u, 0x2d05u, 0x10u, 0x3cu, full);   // odd r21 rounds to hi/lo
    CHECK(full[2] == 0x213du && full[3] == 0x213cu && full[4] == 0x293du && full[5] == 0x293cu);

    uint32_t sh[3];
    n3gain_patch_short(0x7cu, sh);
    CHECK(sh[0] == 0x217cu && sh[1] == 0x297du && sh[2] == 0x297cu);

    uint8_t spi[7][2];
    n3gain_live_spi(0x7cu, 0x16u, spi);
    CHECK(spi[0][0] == 0x7cu && spi[0][1] == 0x00u);
    CHECK(spi[1][0] == 0x25u && spi[1][1] == 0x16u);
    CHECK(spi[2][0] == 0x2du && spi[2][1] == 0x16u);
    CHECK(spi[3][0] == 0x21u && spi[3][1] == 0x7du);
    CHECK(spi[4][0] == 0x21u && spi[4][1] == 0x7cu);
    CHECK(spi[5][0] == 0x29u && spi[5][1] == 0x7du);
    CHECK(spi[6][0] == 0x29u && spi[6][1] == 0x7cu);

    uint32_t prev[6] = { 0x0780u, 0x7c00u, 0x2001u, 0x217du, 0x2801u, 0x297du };
    CHECK(n3gain_is_full_template(prev, 1, 0x297cu));
    CHECK(!n3gain_is_full_template(prev, 0, 0x297cu));
    prev[3] = 0x217eu;
    CHECK(!n3gain_is_full_template(prev, 1, 0x297cu));

    if (fails) { printf("%d check(s) failed\n", fails); return 1; }
    printf("n3gain: all checks passed\n");
    return 0;
}
