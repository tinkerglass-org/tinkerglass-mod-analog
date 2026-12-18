// SPDX-License-Identifier: GPL-3.0-or-later
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "../hook/dcf.h"

int main(void)
{
    uint32_t src[504 * 2], ma = 0, cut = 0;
    int32_t i = 0, q = 0;
    dcf_t s;
    dcf_reset(&s);
    for (unsigned j = 0; j < 504; j++) {
        const int x = (int)lround(-150 + 800 * cos(0.39 * j));
        const int y = (int)lround(-220 + 800 * sin(0.39 * j));
        src[j * 2] = (uint16_t)x | ((uint32_t)(uint16_t)y << 16);
        src[j * 2 + 1] = 0x7fff8000u;
    }
    for (unsigned k = 0; k < 4; k++) {
        const uint32_t dc = dcf_update(src, 2, 504, &s, &i, &q, &ma, &cut);
        assert((int16_t)dc == -150 && (int16_t)(dc >> 16) == -220);
        assert(!cut && i == -150 * 1024 && q == -220 * 1024);
    }
    dcf_note_cut(&s);
    assert(!s.have && s.carry == DCF_PULSE_SKIP);
    puts("N3 DC: negative offsets and pulse skip passed");
}
