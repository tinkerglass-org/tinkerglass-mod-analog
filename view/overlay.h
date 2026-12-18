// SPDX-License-Identifier: AGPL-3.0-or-later
/* overlay.c: the text of osd_file.h drawn into the picture's rows, white with a dark edge. */
#ifndef TG_ANALOG_OVERLAY_H
#define TG_ANALOG_OVERLAY_H
#include <stdint.h>

/* The grid sits in the middle of the picture. A cell in pixels; smaller where the picture cannot hold the grid */
#define OVERLAY_CELL_W 28
#define OVERLAY_CELL_H 56

/* font: a .tgf of fixed width (device/lib/ui/font/gen_font.py). file: the text; what it holds already is old and
 * is not shown. width x height: the picture's. 0, or -1: no text is drawn then. Reads the flash: before the picture
 * starts */
int overlay_open(const char *font, const char *file, int width, int height);
void overlay_update(void);              /* takes a new text; between two pictures */
/* Over rows row0..row1 just drawn into an NV12 picture of that size: luma rows row0..row1, chroma rows
 * row0/2..row1/2, as picture_down() draws them */
void overlay_rows(uint8_t *y, uint8_t *uv, int stride, int row0, int row1);
#endif
