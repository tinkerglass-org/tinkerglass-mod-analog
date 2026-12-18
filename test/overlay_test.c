// SPDX-License-Identifier: AGPL-3.0-or-later
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../view/overlay.c"

static int failed;
#define CHECK(c, what) do { if (!(c)) { printf("FAIL %s (line %d)\n", what, __LINE__); failed = 1; } } while (0)

#define STRIDE 1536
static uint8_t luma[STRIDE * PIC_H], chroma[STRIDE * PIC_H / 2];

static void picture_again(void) {
    memset(luma, 100, sizeof luma);
    memset(chroma, 90, sizeof chroma);
}

/* drawn a few rows at a time, as the picture is */
static void draw(void) {
    for (int r = 0; r < PIC_H; r += 6) overlay_rows(luma, chroma, STRIDE, r, r + 6);
}

/* the changed pixels of a plane, and whether all of them lie in the box */
static long changed(const uint8_t *p, int rows, uint8_t was, int x0, int y0, int x1, int y1, int *inside) {
    long n = 0;
    *inside = 1;
    for (int y = 0; y < rows; y++)
        for (int x = 0; x < STRIDE; x++)
            if (p[y * STRIDE + x] != was) {
                n++;
                if (x < x0 || x >= x1 || y < y0 || y >= y1) *inside = 0;
            }
    return n;
}

static int any(const uint8_t *p, size_t n, uint8_t value) { return memchr(p, value, n) != NULL; }

int main(int argc, char **argv) {
    if (argc != 3) return 2;
    static char cell[OSD_ROWS][OSD_COLS];
    int in;
    char path[300];
    snprintf(path, sizeof path, "%s/osd", argv[2]);
    CHECK(overlay_open("/nowhere", path, PIC_W, PIC_H) == -1, "no font");
    osd_file_t *f = osd_file_map(path);
    CHECK(f != NULL, "the file");
    if (!f) return 1;
    memcpy(cell[3] + 10, "OLD", 3);
    osd_file_write(f, (const char (*)[OSD_COLS])cell);

    CHECK(overlay_open(argv[1], path, PIC_W, PIC_H) == 0, "opened");
    picture_again();
    overlay_update();
    draw();
    CHECK(!changed(luma, PIC_H, 100, 0, 0, 0, 0, &in), "what was there before the picture started is old");

    memset(cell, 0, sizeof cell);
    memcpy(cell[3] + 10, "A g", 3);
    cell[3][20] = '\x01';                               /* not ASCII */
    osd_file_write(f, (const char (*)[OSD_COLS])cell);
    overlay_update();
    draw();
    const int x0 = O.x + 10 * OVERLAY_CELL_W, y0 = O.y + 3 * OVERLAY_CELL_H, x1 = x0 + 3 * OVERLAY_CELL_W, y1 = y0 + OVERLAY_CELL_H;
    CHECK(changed(luma, PIC_H, 100, x0, y0, x1, y1, &in) > 200 && in, "the text in its cells, nothing outside");
    CHECK(changed(chroma, PIC_H / 2, 90, x0, y0 / 2, x1, y1 / 2, &in) > 100 && in, "its colour too");
    CHECK(any(luma, sizeof luma, 235) && any(luma, sizeof luma, 16), "white, with a dark edge");
    CHECK(any(chroma, sizeof chroma, 128), "grey");

    memset(cell, 0, sizeof cell);
    memset(cell[0], 'W', OSD_COLS);                     /* the grid's corners */
    memset(cell[OSD_ROWS - 1], 'W', OSD_COLS);
    osd_file_write(f, (const char (*)[OSD_COLS])cell);
    overlay_update();
    picture_again();
    draw();
    CHECK(changed(luma, PIC_H, 100, O.x, O.y, PIC_W - O.x, PIC_H - O.y, &in) > 1000 && in, "the whole grid stays in the picture");

    f->seq |= 1;                                        /* a writer halfway */
    memset(f->cell, 'X', sizeof f->cell);
    overlay_update();
    CHECK(O.cell[0][0] == 'W', "a text being written is not taken");
    memset(cell, 0, sizeof cell);
    osd_file_write(f, (const char (*)[OSD_COLS])cell);  /* also after a writer that died there */
    overlay_update();
    picture_again();
    draw();
    CHECK(!changed(luma, PIC_H, 100, 0, 0, 0, 0, &in), "cleared");

    /* the other picture shapes: the grid in the middle of each, never outside */
    static const int shape[][4] = { { PIC_W, PIC_H, 28, 56 }, { PIC_WIDE, PIC_H, 28, 56 }, { PIC_2X_W, PIC_2X_H, 24, 48 } };
    for (size_t s = 0; s < sizeof shape / sizeof *shape; s++) {
        const int w = shape[s][0], h = shape[s][1], stride = w == PIC_WIDE ? 2048 : STRIDE;
        /* allocated to the picture's size exactly: a write past the last line is caught */
        uint8_t *y = malloc((size_t)stride * (size_t)h), *uv = malloc((size_t)stride * (size_t)h / 2);
        CHECK(y && uv && overlay_open(argv[1], path, w, h) == 0, "opened for a shape");
        CHECK(O.cw == shape[s][2] && O.ch == shape[s][3], "its cells");
        CHECK(O.x == (w - OSD_COLS * O.cw) / 2 && O.y == (h - OSD_ROWS * O.ch) / 2 && O.x >= 0 && O.y >= 0, "centred");
        memset(cell, 'W', sizeof cell);
        osd_file_write(f, (const char (*)[OSD_COLS])cell);
        overlay_update();
        memset(y, 100, (size_t)stride * (size_t)h);
        memset(uv, 90, (size_t)stride * (size_t)h / 2);
        for (int r = 0; r < h; r += 6) overlay_rows(y, uv, stride, r, r + 6 < h ? r + 6 : h);
        long drawn_in = 0, drawn_out = 0;
        for (int r = 0; r < h; r++)
            for (int x = 0; x < stride; x++)
                if (y[(size_t)r * (size_t)stride + x] != 100) {
                    if (x >= O.x && x < w - O.x && r >= O.y && r < h - O.y) drawn_in++;
                    else drawn_out++;
                }
        CHECK(drawn_in > 100000 && !drawn_out, "drawn inside the picture only");
        free(y); free(uv);
    }
    CHECK(overlay_open(argv[1], path, 640, 480) == -1 && !O.rows, "too small a picture: nothing drawn");
    return failed;
}
