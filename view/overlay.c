// SPDX-License-Identifier: AGPL-3.0-or-later
/* The glyphs are laid into cells once, with their edges; a picture's rows then only need the cells that hold a
 * character. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "osd_file.h"
#include "overlay.h"
#include "picture.h"

#define FIRST 33
#define GLYPHS (127 - FIRST)
#define EDGE 3                          /* the dark edge, in pixels */
/* For a picture too small for the full cells (Native 2x): the same shape, 6/7 of the size */
#define SMALL_W 24
#define SMALL_H 48

typedef struct { uint8_t fill[OVERLAY_CELL_H][OVERLAY_CELL_W], edge[OVERLAY_CELL_H][OVERLAY_CELL_W]; } cell_t;

static struct {
    cell_t *glyph;                      /* GLYPHS of them; NULL: not open */
    const osd_file_t *file;
    uint32_t seen, rows;                /* rows: a bit for each row of the grid that has something to draw */
    int cw, ch, x, y;                   /* a cell's size and the grid's corner in this picture */
    char cell[OSD_ROWS][OSD_COLS];
} O;

static int u16(const uint8_t *p) { return p[0] | p[1] << 8; }
static uint32_t u32(const uint8_t *p) { return (uint32_t)u16(p) | (uint32_t)u16(p + 2) << 16; }

/* A full cell into cw x ch: each pixel the mean of what it covers. The full size comes out unchanged */
static void shrink(uint8_t in[OVERLAY_CELL_H][OVERLAY_CELL_W], uint8_t out[OVERLAY_CELL_H][OVERLAY_CELL_W], int cw, int ch) {
    /* across in units of 1/cw of a source pixel, down in units of 1/ch */
    for (int y = 0; y < ch; y++)
        for (int x = 0; x < cw; x++) {
            const int l = x * OVERLAY_CELL_W, r = l + OVERLAY_CELL_W, t = y * OVERLAY_CELL_H, b = t + OVERLAY_CELL_H;
            unsigned sum = 0;
            for (int j = t / ch; j * ch < b; j++)
                for (int i = l / cw; i * cw < r; i++) {
                    const int wide = (r < (i + 1) * cw ? r : (i + 1) * cw) - (l > i * cw ? l : i * cw);
                    const int high = (b < (j + 1) * ch ? b : (j + 1) * ch) - (t > j * ch ? t : j * ch);
                    sum += (unsigned)(wide * high) * in[j][i];
                }
            out[y][x] = (uint8_t)((sum + OVERLAY_CELL_W * OVERLAY_CELL_H / 2) / (OVERLAY_CELL_W * OVERLAY_CELL_H));
        }
}

/* "TGF1", size, line, ascent, count, reserved; count entries of 20 bytes; the glyphs' coverage */
static int glyphs(const uint8_t *b, size_t n, cell_t *out, int cw, int ch) {
    if (n < 16 || memcmp(b, "TGF1", 4)) return -1;
    const int line = u16(b + 6), count = u16(b + 10);
    const size_t data = 16 + (size_t)count * 20;
    if (data > n) return -1;
    for (int i = 0; i < count; i++) {
        const uint8_t *e = b + 16 + (size_t)i * 20;
        const uint32_t c = u32(e);
        if (c < FIRST || c >= FIRST + GLYPHS) continue;
        const int w = u16(e + 4), h = u16(e + 6), adv = u16(e + 12);
        const int x0 = (OVERLAY_CELL_W - adv) / 2 + (int16_t)u16(e + 8), y0 = (OVERLAY_CELL_H - line) / 2 + (int16_t)u16(e + 10);
        const size_t off = u32(e + 16);
        if (off > n - data || (size_t)w * (size_t)h > n - data - off) return -1;
        cell_t *g = &out[c - FIRST];
        uint8_t full[OVERLAY_CELL_H][OVERLAY_CELL_W] = {{ 0 }};
        for (int y = 0; y < h; y++)
            for (int x = 0; x < w; x++)
                if (y0 + y >= 0 && y0 + y < OVERLAY_CELL_H && x0 + x >= 0 && x0 + x < OVERLAY_CELL_W)
                    full[y0 + y][x0 + x] = b[data + off + (size_t)y * (size_t)w + (size_t)x];
        shrink(full, g->fill, cw, ch);
        for (int y = 0; y < ch; y++)
            for (int x = 0; x < cw; x++)
                for (int dy = -EDGE; dy <= EDGE; dy++)
                    for (int dx = -EDGE; dx <= EDGE; dx++) {
                        if (dx * dx + dy * dy > EDGE * EDGE + 1 || y + dy < 0 || y + dy >= ch ||
                            x + dx < 0 || x + dx >= cw) continue;
                        if (g->fill[y + dy][x + dx] > g->edge[y][x]) g->edge[y][x] = g->fill[y + dy][x + dx];
                    }
    }
    return 0;
}

int overlay_open(const char *font, const char *file, int width, int height) {
    static uint8_t blob[512 * 1024];
    const int full = OSD_COLS * OVERLAY_CELL_W <= width && OSD_ROWS * OVERLAY_CELL_H <= height;
    const int cw = full ? OVERLAY_CELL_W : SMALL_W, ch = full ? OVERLAY_CELL_H : SMALL_H;
    O.rows = 0;
    if (OSD_COLS * cw > width || OSD_ROWS * ch > height) return -1;
    FILE *f = fopen(font, "rb");
    if (!f) return -1;
    const size_t n = fread(blob, 1, sizeof blob, f);
    fclose(f);
    cell_t *g = calloc(GLYPHS, sizeof *g);
    if (!g || n == sizeof blob || glyphs(blob, n, g, cw, ch)) { free(g); return -1; }
    osd_file_t *map = osd_file_map(file);
    if (!map) { free(g); return -1; }
    mlock(map, sizeof *map);            /* the picture's thread reads it: never from flash */
    free(O.glyph);
    O.glyph = g;
    O.file = map;
    O.seen = __atomic_load_n(&map->seq, __ATOMIC_ACQUIRE);
    O.cw = cw;
    O.ch = ch;
    O.x = (width - OSD_COLS * cw) / 2 & ~1;         /* even: a chroma pair covers two luma pixels */
    O.y = (height - OSD_ROWS * ch) / 2 & ~1;
    return 0;
}

static int drawn(char c) { return (unsigned char)c >= FIRST && (unsigned char)c < FIRST + GLYPHS; }

void overlay_update(void) {
    if (!O.glyph || !osd_file_read(O.file, &O.seen, O.cell)) return;
    O.rows = 0;
    for (int r = 0; r < OSD_ROWS; r++)
        for (int c = 0; c < OSD_COLS; c++)
            if (drawn(O.cell[r][c])) O.rows |= 1u << r;
}

/* v moved toward to by a/255 */
static inline uint8_t mix(int v, int to, int a) { return (uint8_t)(v + (((to - v) * (a + (a >> 7))) >> 8)); }

/* The cells' line under picture row `row`, or -1 where nothing is to be drawn; r: the grid's row */
static int line_of(int row, int *r) {
    const int g = row - O.y;
    if (g < 0 || g >= OSD_ROWS * O.ch) return -1;
    *r = g / O.ch;
    return O.rows >> *r & 1u ? g % O.ch : -1;
}

void overlay_rows(uint8_t *y, uint8_t *uv, int stride, int row0, int row1) {
    if (!O.rows) return;
    for (int row = row0, r; row < row1; row++) {
        const int l = line_of(row, &r);
        if (l < 0) continue;
        uint8_t *p = y + (size_t)row * (size_t)stride + O.x;
        for (int c = 0; c < OSD_COLS; c++, p += O.cw) {
            if (!drawn(O.cell[r][c])) continue;
            const cell_t *g = &O.glyph[(unsigned char)O.cell[r][c] - FIRST];
            for (int x = 0; x < O.cw; x++)
                if (g->edge[l][x]) p[x] = mix(mix(p[x], 16, g->edge[l][x]), 235, g->fill[l][x]);
        }
    }
    /* grey where the text and its edge are: a chroma row covers two luma rows */
    for (int row = row0 / 2, r; row < row1 / 2; row++) {
        const int l = line_of(2 * row, &r);
        if (l < 0) continue;
        uint8_t *p = uv + (size_t)row * (size_t)stride + O.x;
        for (int c = 0; c < OSD_COLS; c++, p += O.cw) {
            if (!drawn(O.cell[r][c])) continue;
            const cell_t *g = &O.glyph[(unsigned char)O.cell[r][c] - FIRST];
            for (int x = 0; x < O.cw; x += 2) {
                const int a = g->edge[l][x];
                if (!a) continue;
                p[x] = mix(p[x], 128, a);
                p[x + 1] = mix(p[x + 1], 128, a);
            }
        }
    }
}
