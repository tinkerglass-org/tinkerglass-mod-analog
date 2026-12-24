// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef SIMULATOR_DISPLAY_H
#define SIMULATOR_DISPLAY_H

#include "../../../view/fm_cvbs_demod.h"
#include "../../../view/picture.h"
#include <string.h>

/* Keep the decoder-to-display handoff aligned with view.c field_grow().
 * Receiver versions with CVBS_BURST_REF also defer weak NTSC colour
 * correction to field_calm and mark lines with missing sync separately. */
static inline void copy_lines(field_t *f, const fm_cvbs_demod_t *d, int l, int end) {
    size_t n = (size_t)(end - l);
    memcpy(f->y[l], d->out_y[l], n * FIELD_W);
    for (int c = 0; c < 2; ++c)
        memcpy(f->c[c][l], d->out_c[c][l], n * (FIELD_W / 2));
    memcpy(f->noise + l, d->line_noise + l, n);
    memcpy(f->tip + l, d->tip_noise + l, n);
    memcpy(f->click[l], d->click[l], n * (FIELD_W / 8));
#ifdef CVBS_BURST_REF
    memcpy(f->colour + l, d->line_colour + l, n);
    memcpy(f->core + l, d->line_core + l, n);
    for (int i = l; i < end; ++i)
        if (d->line_lost[i] && f->noise[i] < LOST_NOISE)
            f->noise[i] = LOST_NOISE;
#endif
}

/* Streams 0, 1 and 2 are upstream, candidate and reference. Call once per
 * completed field before the next active line can overwrite the decoder. */
void display_init(void);
void display_field(int stream, const fm_cvbs_demod_t *d);

/* Last presented field's source height (0 until the first completion) and
 * NV12 output planes. The output is always PIC_W x PIC_H, stride PIC_W. */
int display_height(int stream);
const uint8_t *display_y(int stream);
const uint8_t *display_uv(int stream);

#endif
