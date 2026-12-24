// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../../../view/fm_cvbs_demod.h"

void mono(fm_cvbs_demod_t *picture, float strength) {
    for (int c = 0; c < 2; ++c)
        for (int y = 0; y < picture->out_h; ++y)
            for (int x = 0; x < 320; ++x) {
                uint8_t *v = &picture->out_c[c][y][x];
                *v = (uint8_t)(*v + (128 - *v) * strength + .5f);
            }
}
