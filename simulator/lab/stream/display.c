// SPDX-License-Identifier: AGPL-3.0-or-later
#include "display.h"
#include <string.h>

_Static_assert(FIELD_W == CVBS_OUT_W && FIELD_H == CVBS_OUT_H_MAX, "field layout changed");

typedef struct {
    parity_t parity;
    int locked, lower, height;
    calm_t calm;
    scaler_t scaler;
    uint8_t y[PIC_W * PIC_H], uv[PIC_W * PIC_H / 2];
} display_t;

static display_t screens[3];
static field_t field;  /* Shared scratch only. All persistent state is per stream. */

void display_init(void) {
    picture_init(PIC_W, PIC_H);
    g_calm = g_hold_lost = 1;
    for (int i = 0; i < 3; ++i) {
        display_t *s = &screens[i];
        memset(s, 0, sizeof *s);
        memset(s->y, 16, sizeof s->y);
        memset(s->uv, 128, sizeof s->uv);
        /* view.c calls field_begin immediately after fm_cvbs_init. */
        s->height = 240;
        s->lower = parity_next(&s->parity, 0);
    }
}

void display_field(int stream, const fm_cvbs_demod_t *d) {
    display_t *s = &screens[stream];
    field_t *f = &field;
    /* At the completion event, the pixels belong to the field that just
     * ended but the decoder's height and vs_frac refer to the next one. */
    f->lower = s->lower;
    f->h = s->height;
    copy_lines(f, d, 0, f->h);

    /* Same line batches and order as view.c's scaler, without the device's
     * scheduling, late buffer drops or screen presentation. */
    picture_begin(&s->scaler, f);
    int rows = 0;
    for (int first = 0; first < f->h; first += 8) {
        const int end = first + 8 < f->h ? first + 8 : f->h;
        field_calm(&s->calm, f, first, end);
        picture_across(&s->scaler, f, first, end);
        int ready = picture_ready(&s->scaler, f, rows, end);
        if (ready > rows)
            picture_down(&s->scaler, f, s->y, s->uv, PIC_W, rows, ready);
        rows = ready;
    }

    if (d->v_locked && !s->locked) memset(&s->parity, 0, sizeof s->parity);
    s->locked = d->v_locked;
    s->lower = parity_next(&s->parity, d->vs_frac);
    s->height = d->out_h == 288 ? 288 : 240;
}

int display_height(int stream) { return screens[stream].scaler.h; }
const uint8_t *display_y(int stream) { return screens[stream].y; }
const uint8_t *display_uv(int stream) { return screens[stream].uv; }
