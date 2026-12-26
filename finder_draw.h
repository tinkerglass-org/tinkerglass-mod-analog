// SPDX-License-Identifier: AGPL-3.0-or-later
/* The finder's card (finder.c), apart from the program so that a host test can draw it. */
#ifndef ANALOG_FINDER_DRAW_H
#define ANALOG_FINDER_DRAW_H

#include <stdio.h>
#include <string.h>
#include "finder.h"
#include "tg_ui.h"

#define FD_W 1240
#define FD_H 236
#define FD_X ((TG_UI_W - FD_W) / 2)
#define FD_Y (TG_UI_H - FD_H - 36)      /* the quick bar's place */
#define FD_BAR_X (FD_X + 300)
#define FD_BAR_W 600
#define FD_BAR_Y (FD_Y + 72)
#define FD_BAR_H 34

#define FD_CARD    0xe0101214u
#define FD_EDGE    0x40ffffffu
#define FD_CAPTION 0xff8e969du
#define FD_VALUE   0xffffffffu
#define FD_DIM     0xff3a4046u
#define FD_AMBER   0xffffb020u
#define FD_GOOD    0xff3ec46du

static inline uint32_t finder_color(int heard) { return heard == FIND_PICTURE ? FD_GOOD : heard == FIND_CARRIER ? FD_AMBER : FD_DIM; }

/* live: samples come; sound: the beeps are on */
static inline void finder_draw(tg_ui *ui, const finder_t *f, int live, int sound)
{
    uint32_t *px = tg_ui_pixels(ui);
    for (int y = FD_Y; y < FD_Y + FD_H; y++) memset(px + (size_t)y * TG_UI_W + FD_X, 0, FD_W * 4);
    tg_ui_rect(ui, FD_X, FD_Y, FD_W, FD_H, 28, FD_CARD);
    tg_ui_outline(ui, FD_X, FD_Y, FD_W, FD_H, 28, 1, FD_EDGE);

    const int heard = live ? f->heard : FIND_NOTHING;
    const uint32_t color = finder_color(heard);
    char t[48];
    tg_ui_text(ui, TG_FONT_SMALL, FD_X + 30, FD_Y + 22, "FIND MY DRONE", FD_CAPTION);
    if (live && f->known) snprintf(t, sizeof t, "%d", (int)lrintf(f->db));
    else snprintf(t, sizeof t, "--");
    const int w = tg_ui_text(ui, TG_FONT_TITLE, FD_X + 30, FD_Y + 62, t, heard ? FD_VALUE : FD_CAPTION);
    const int end = FD_X + 30 + w + 10 + tg_ui_text(ui, TG_FONT_SMALL, FD_X + 30 + w + 10, FD_Y + 82, "dB", FD_CAPTION);
    if (live && f->last.channel[0]) {
        char ch[sizeof f->last.channel + 1] = "";
        memcpy(ch, f->last.channel, sizeof f->last.channel);
        tg_ui_text(ui, TG_FONT_STRONG, end + 20 > FD_X + 200 ? end + 20 : FD_X + 200, FD_Y + 72, ch, FD_VALUE);
    }

    /* what it hears, over the bar; the strongest so far is the mark on it */
    const char *what = !live ? "Analog is not running" : heard == FIND_PICTURE ? "Picture on this channel"
                     : heard == FIND_CARRIER ? "A signal without a picture" : "Nothing heard yet";
    tg_ui_text(ui, TG_FONT_SMALL, FD_BAR_X, FD_Y + 22, what, heard ? color : FD_CAPTION);
    const int trend = live ? finder_trend(f) : 0;
    if (trend) {
        const char *s = trend > 0 ? "Stronger" : "Weaker";
        tg_ui_text(ui, TG_FONT_SMALL, FD_BAR_X + FD_BAR_W - tg_ui_text_width(ui, TG_FONT_SMALL, s), FD_Y + 22, s, trend > 0 ? FD_GOOD : FD_AMBER);
    }
    tg_ui_rect(ui, FD_BAR_X, FD_BAR_Y, FD_BAR_W, FD_BAR_H, 8, FD_DIM);
    const int fill = heard ? (int)(finder_near(f->db) * FD_BAR_W) : 0;
    if (fill > 16) tg_ui_rect(ui, FD_BAR_X, FD_BAR_Y, fill, FD_BAR_H, 8, color);
    if (f->found) {
        const int x = FD_BAR_X + (int)(finder_near(f->best) * (FD_BAR_W - 4));
        tg_ui_rect(ui, x, FD_BAR_Y - 6, 4, FD_BAR_H + 12, 2, FD_VALUE);
        snprintf(t, sizeof t, "Strongest %d dB", (int)lrintf(f->best));
        tg_ui_text(ui, TG_FONT_SMALL, FD_BAR_X, FD_BAR_Y + FD_BAR_H + 14, t, FD_CAPTION);
    }

    /* the headset's sides */
    static const char *const SIDE[3] = { "Left", "Middle", "Right" };
    int side[3];
    const int sides = live && heard && finder_sides(f, side), top = sides ? finder_side(side) : -1;
    for (int i = 0; i < 3; i++) {
        const int cx = FD_X + 976 + i * 94, h = 74, y = FD_Y + 60;
        tg_ui_rect(ui, cx - 14, y, 28, h, 6, FD_DIM);
        const int k = sides ? (int)(finder_near((float)side[i]) * h) : 0;
        if (k > 8) tg_ui_rect(ui, cx - 14, y + h - k, 28, k, 6, i == top ? color : FD_CAPTION);
        const int tw = tg_ui_text_width(ui, TG_FONT_SMALL, SIDE[i]);
        tg_ui_text(ui, TG_FONT_SMALL, cx - tw / 2, FD_Y + 22, SIDE[i], i == top ? FD_VALUE : FD_CAPTION);
    }

    tg_ui_rect(ui, FD_X + 30, FD_Y + FD_H - 60, FD_W - 60, 1, 0, FD_EDGE);
    tg_ui_text(ui, TG_FONT_SMALL, FD_X + 30, FD_Y + FD_H - 46, "Turn slowly, then walk where it beeps faster", FD_CAPTION);
    const char *keys = sound ? "OK  sound off  \xc2\xb7  LEFT  reset  \xc2\xb7  BACK  close" : "OK  sound on  \xc2\xb7  LEFT  reset  \xc2\xb7  BACK  close";
    tg_ui_text(ui, TG_FONT_SMALL, FD_X + FD_W - 30 - tg_ui_text_width(ui, TG_FONT_SMALL, keys), FD_Y + FD_H - 46, keys, FD_CAPTION);
}

void finder_page(tg_ui *ui);            /* finder.c: takes the keys until Back */
#endif
