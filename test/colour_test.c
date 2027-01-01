// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/fm_cvbs_demod.c"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define FS      15360000.0
static int pal;
#define FSC     (pal ? 4433618.75 : 1e6 * 315.0 / 88.0)
#define LINE    (pal ? 64e-6 : 227.5 / FSC)
#define FIELD   ((pal ? 312.5 : 262.5) * LINE)
#define FIELDS  26
#define WARM    10
#define Y0      8
#define Y1      232
#define WEAK_SIGMA 0.25   /* rad: weak level about 42, CNR 7 */
#define WEAK_SUM   0x99d6f94bu
#define CROSS_SUM  0x0fa5d44cu

static fm_cvbs_demod_t d;
static uint32_t rng = 0x2468ace1u;
static double gauss(void) {
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    const double u1 = ((rng & 0xffffff) + 1) / 16777217.0;
    rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
    return sqrt(-2 * log(u1)) * cos(2 * M_PI * (rng & 0xffffff) / 16777216.0);
}

/* Composite level in IRE at time t: sync, a burst of `burst` x 20 IRE peak, and a flat colour of
 * `chroma` x the burst's amplitude; in PAL, V changes its sign from line to line. */
static double detail;          /* Hz: upright stripes in place of the colour */
static double dev = 0.858;     /* rad a sample for 40 IRE */
static const int *steps;       /* IRE: four upright bars */
static int wide;               /* wide_levels on */
static double level = 45;      /* IRE: the picture's brightness */
static int text;               /* slanted white strokes on the grey, as an OSD's */
static int logo;               /* an OSD's white block, 3 % of the picture, as a flight controller's start logo or more */
static int cross;              /* cross_colour on */
static int bar;                /* a white bar at the right: a picture dark all over gives the decoder no white to scale by */
static double composite(double t, double burst, double chroma) {
    const double tf = fmod(t, FIELD), h = fmod(t, LINE), us = h * 1e6, wt = 2 * M_PI * FSC * t;
    if (tf < 3 * LINE) return fmod(tf, LINE / 2) < 27.1e-6 ? -40 : 0;
    if (us < 4.7) return -40;
    const double v = pal && ((long)(t / LINE) & 1) ? -1 : 1;
    if (us > 5.6 && us < 7.8) return pal ? 21.4 * burst * (-cos(wt) - v * sin(wt)) / sqrt(2) : -20 * burst * cos(wt);
    if (tf < 20 * LINE || us < 10.5 || us > 62) return 0;
    if (bar && us > 45) return 100;
    if (logo && us > 28 && us < 36 && tf > 100 * LINE && tf < 150 * LINE) return 160;
    if (steps) return steps[us < 23 ? 0 : us < 36 ? 1 : us < 49 ? 2 : 3];
    if (text) return fmod(us + 0.09 * floor(tf / LINE), 1.6) < 0.45 ? 100 : 30;
    if (detail > 0) return 45 + 20 * cos(2 * M_PI * detail * h);
    return level + 20 * burst * chroma * (cos(2.2) * cos(wt) - v * sin(2.2) * sin(wt));
}

/* The picture of the last FIELDS - WARM fields, 80 pixels in the middle of each row averaged */
static void run(double burst, double chroma, double sigma, int (*px)[240][3]) {
    fm_cvbs_init(&d, 15360000, 1);
    d.xc_on = cross;
    d.wl_on = wide;
    static uint8_t buf[4096];
    double phase = 0;
    int field = 0;
    for (long n = 0; field < FIELDS; ) {
        for (int i = 0; i < 4096; i++, n++) {
            phase += -0.3 + dev / 40 * composite(n / FS, burst, chroma);
            buf[i] = (uint8_t)(int)lround((phase + sigma * gauss()) * 256 / (2 * M_PI));
        }
        if (fm_cvbs_process_phase8(&d, buf, 4096) > 0) {
            if (field >= WARM)
                for (int y = 0; y < 240; y++) {
                    int sum[3] = { 0, 0, 0 };
                    for (int x = 280; x < 360; x++) {
                        const uint32_t p = d.fb[y * CVBS_OUT_W + x];
                        sum[0] += (p >> 16) & 255; sum[1] += (p >> 8) & 255; sum[2] += p & 255;
                    }
                    for (int c = 0; c < 3; c++) px[field - WARM][y][c] = sum[c] / 80;
                }
            field++;
        }
    }
}

static int cmp(const void *a, const void *b) { return *(const int *)a - *(const int *)b; }

static int fails;
#define CHECK(c, ...) do { if (!(c)) { fails++; printf("FAIL %s: ", #c); printf(__VA_ARGS__); puts(""); } } while (0)

static int px[FIELDS - WARM][240][3];

/* Share of rows, per tenth of the picture, that `ok` accepts */
static double worst_tenth(int (*ok)(const int *, const int *), const int *ref) {
    double worst = 1;
    for (int t = 0; t < 10; t++) {
        int n = 0, g = 0;
        for (int f = 0; f < FIELDS - WARM; f++)
            for (int y = Y0 + (Y1 - Y0) * t / 10; y < Y0 + (Y1 - Y0) * (t + 1) / 10; y++, n++) g += ok(px[f][y], ref);
        if ((double)g / n < worst) worst = (double)g / n;
    }
    return worst;
}
static int near_ref(const int *p, const int *r) { return abs(p[0] - r[0]) <= 16 && abs(p[1] - r[1]) <= 16 && abs(p[2] - r[2]) <= 16; }
/* Colour is on: the red-blue difference of the reference's sign and at least half its size. Chroma noise on a
 * weak burst moves a row around that, only a killed row is far from it. */
static int coloured(const int *p, const int *r) { const int dr = r[0] - r[2], dp = p[0] - p[2]; return dr > 0 ? dp * 2 >= dr : dp * 2 <= dr; }
static int grey(const int *p, const int *r) { (void)r; return abs(p[0] - p[1]) <= 8 && abs(p[1] - p[2]) <= 8; }

static void colours(void) {
    int ref[3];
    printf("%s\n", pal ? "PAL" : "NTSC");
    run(1.0, 1.5, 0.05, px);
    for (int c = 0; c < 3; c++) {
        int v[(FIELDS - WARM) * (Y1 - Y0)], k = 0;
        for (int f = 0; f < FIELDS - WARM; f++) for (int y = Y0; y < Y1; y++) v[k++] = px[f][y][c];
        qsort(v, (size_t)k, sizeof *v, cmp);
        ref[c] = v[k / 2];
    }
    CHECK(abs(ref[0] - ref[2]) > 40, "the reference is a saturated colour: %d %d %d", ref[0], ref[1], ref[2]);
    printf("reference colour %d %d %d, nominal burst: worst tenth %.3f\n", ref[0], ref[1], ref[2], worst_tenth(near_ref, ref));
    CHECK(worst_tenth(near_ref, ref) >= 0.97, "nominal burst: %.3f", worst_tenth(near_ref, ref));

    static const double weak[] = { 0.55, 0.40, 0.35 };
    for (unsigned i = 0; i < sizeof weak / sizeof *weak; i++) {
        run(weak[i], 1.5, 0.05, px);
        const double w = worst_tenth(coloured, ref);
        printf("burst %.2fx nominal: share of rows in colour, worst tenth %.3f\n", weak[i], w);
        CHECK(w >= 0.97, "burst %.2fx: colour only on %.3f of the rows of the worst tenth", weak[i], w);
    }
    static const double noise[] = { 0.05, 0.12 };
    for (unsigned i = 0; i < sizeof noise / sizeof *noise; i++) {
        run(0.0, 0.0, noise[i], px);
        const double w = worst_tenth(grey, ref);
        printf("no burst, phase noise %.2f rad: grey rows, worst tenth %.3f\n", noise[i], w);
        CHECK(w >= 0.97, "no burst, noise %.2f: only %.3f of the rows grey", noise[i], w);
    }
}

/* How strong upright stripes of `f` Hz come out, against what the camera sent */
static double stripes(double f) {
    detail = f;
    run(1.0, 0, 0.0, px);
    detail = 0;
    double sum = 0;
    for (int y = 100; y < 140; y++) {
        double m = 0, q = 0;
        for (int x = 200; x < 440; x++) { const double g = (d.fb[y * CVBS_OUT_W + x] >> 8) & 255; m += g / 240; q += g * g / 240; }
        sum += sqrt(2 * (q - m * m)) / 40;
    }
    return sum / (0.2 * 255);
}

/* Black is the blanking level, and what the camera sends just above it is not black yet */
static int grey_at(double ire) {
    level = ire; bar = 1;
    run(1.0, 0, 0.0, px);
    level = 45; bar = 0;
    long sum = 0;
    for (int y = 100; y < 140; y++) sum += px[FIELDS - WARM - 1][y][1];
    return (int)(sum / 40);
}
static void shadows(void) {
    const int black = grey_at(0), dark = grey_at(4), white = grey_at(100);
    printf("blanking level %d, 4 IRE %d, 100 IRE %d\n", black, dark, white);
    CHECK(black <= 3 && dark >= black + 6 && dark <= 16 && white >= 250, "%s: %d, %d, %d", pal ? "PAL" : "NTSC", black, dark, white);
}

/* Slanted white strokes on grey have no colour: the mean of |R - B| that is drawn */
static double rainbow(int on) {
    text = 1; cross = on;
    run(1.0, 0, 0.0, px);
    text = cross = 0;
    double sum = 0;
    for (int y = 100; y < 140; y++)
        for (int x = 200; x < 440; x++) { const uint32_t p = d.fb[y * CVBS_OUT_W + x]; sum += abs((int)((p >> 16) & 255) - (int)(p & 255)); }
    return sum / (40 * 240);
}
static void text_edges(void) {
    static uint32_t flat[CVBS_OUT_W * 240];
    const double off = rainbow(0), on = rainbow(1);
    printf("%s false colour on slanted strokes: %.1f, with cross_colour %.1f\n", pal ? "PAL" : "NTSC", off, on);
    if (pal) CHECK(on == off, "%.1f -> %.1f", off, on);
    else CHECK(off > 10 && on < 0.7 * off, "%.1f -> %.1f", off, on);
    run(1.0, 1.5, 0.0, px);
    memcpy(flat, d.fb + Y0 * CVBS_OUT_W, sizeof(uint32_t) * CVBS_OUT_W * (Y1 - Y0));
    cross = 1;
    run(1.0, 1.5, 0.0, px);
    cross = 0;
int changed = 0;            /* but at the picture's own left and right edge */
    for (int y = Y0; y < Y1; y++) changed += !!memcmp(flat + (y - Y0) * CVBS_OUT_W + 24, d.fb + y * CVBS_OUT_W + 24, sizeof(uint32_t) * (CVBS_OUT_W - 48));
    CHECK(!changed, "a flat colour changed in %d rows", changed);
}

/* The middle of each of the four bars, as drawn in the last field */
static void bars(const int *ire, int on, double sigma, int *g) {
    steps = ire; wide = on; dev = 0.55;
    run(1.0, 0, sigma, px);
    steps = NULL; wide = 0; dev = 0.858;
    for (int b = 0; b < 4; b++) {
        long sum = 0;
        for (int y = 100; y < 140; y++) for (int x = 0; x < 40; x++) sum += d.fb[y * CVBS_OUT_W + 75 + 158 * b + x] >> 8 & 255;
        g[b] = (int)(sum / 1600);
    }
}
static void bright_camera(void) {
    static const int over[4] = { -8, 5, 115, 150 };
    const int usual[4] = { 0, 40, 70, pal ? 104 : 112 };    /* PAL's sync is 43 IRE, here 40 */
    static uint32_t was[CVBS_OUT_W * 240];
    int off[4], on[4];
    bars(over, 0, 0.0, off); bars(over, 1, 0.0, on);
    printf("%s -8, 5, 115, 150 IRE: %d %d %d %d, with wide_levels %d %d %d %d\n", pal ? "PAL" : "NTSC", off[0], off[1], off[2], off[3], on[0], on[1], on[2], on[3]);
    CHECK(off[2] == 255 && off[3] == 255 && off[0] == 0, "the test's picture is not cut off");
    CHECK(on[0] <= 6 && on[1] > on[0] + 12 && on[2] < 212 && on[2] > 180 && on[3] > 244, "%d %d %d %d", on[0], on[1], on[2], on[3]);
    /* a camera within the standard, with a little overshoot, and noise beyond it: not a pixel changes */
    for (int k = 0; k < 2; k++) {
        const uint32_t seed = rng;
        bars(usual, 0, k ? WEAK_SIGMA : 0.02, off);
        memcpy(was, d.fb, sizeof was);
        rng = seed;
        bars(usual, 1, k ? WEAK_SIGMA : 0.02, on);
        CHECK(!memcmp(was, d.fb, sizeof was), "%s", k ? "learnt from noise" : "a usual picture changed");
    }
    logo = 1;
    const uint32_t seed = rng;
    bars(usual, 0, 0.02, off);
    memcpy(was, d.fb, sizeof was);
    rng = seed;
    bars(usual, 1, 0.02, on);
    logo = 0;
    printf("%s with a logo of 160 IRE: %d %d %d %d, with wide_levels %d %d %d %d\n", pal ? "PAL" : "NTSC", off[0], off[1], off[2], off[3], on[0], on[1], on[2], on[3]);
    CHECK(!memcmp(was, d.fb, sizeof was), "an OSD's logo changed the picture");
}

/* `n` fields whose brightest is `white` (1: the standard's), straight into the range that is learnt */
static void measured(float white, int n) {
    while (n--) {
        d.wl_hist[(int)((white + 0.5f) * 50)] = 60 * WL_POINTS;
        d.wl_lines = 60;
        wide_field(&d);
    }
}
static void bright_moment(void) {
    fm_cvbs_init(&d, 15360000, 1);
    d.wl_on = 1; d.hsync_locked = 1;
    d.detected_std = pal ? CVBS_STD_PAL : CVBS_STD_NTSC;
    d.nom_line_samples = 15360000 / (pal ? 15625.0f : 15734.2657f);
    const int ended = fm_cvbs_skip(&d, 15360000 / 54);     /* 290 lines: more than a field of NTSC, less than one of PAL */
    CHECK(ended == !pal, "%d fields in a gap of 290 lines", ended);
    measured(1.6f, 60);
    CHECK(d.wl_over > 0.58f, "learnt %.2f", d.wl_over);
    for (int i = 0; i < 10; i++) {      /* a camera that shows it every eight seconds: no going up and down */
        measured(1.0f, 480);
        CHECK(d.wl_over > 0.58f, "back to %.2f too soon", d.wl_over);
        measured(1.6f, 5);
    }
    measured(1.0f, 40 * 60);
    CHECK(d.wl_over == 0.0f, "the picture stays dark: %.2f", d.wl_over);
    measured(1.6f, 1); measured(1.0f, 1); measured(1.6f, 1);
    CHECK(d.wl_over == 0.0f, "learnt from single fields");
    fm_cvbs_skip(&d, 15360000 / 50);    /* a field lost between two bright ones */
    measured(1.6f, 1);
    CHECK(d.wl_over == 0.0f, "learnt across a gap");
    measured(1.6f, 60);
    cvbs_levels_forget(&d);
    CHECK(d.wl_over == 0.0f && cvbs_drawn_code(&d, 225) == 225, "not forgotten");
    measured(1.6f, 60);
    fm_cvbs_skip(&d, 15360000);
    CHECK(d.wl_over > 0.58f, "forgotten after a second: %.2f", d.wl_over);
    fm_cvbs_skip(&d, 4 * 15360000);
    CHECK(d.wl_over == 0.0f, "kept over a gap of four seconds: %.2f", d.wl_over);
}

/* A flat colour at phase noise `sigma`: the spread of R - B and of G over single pixels, the mean of R - B, and the
 * highest weak level the decoder took */
typedef struct { double sd_c, sd_y, mean_c; int wk; } spread_t;
static spread_t spread(double sigma, int no_weak, int late) {
    fm_cvbs_init(&d, 15360000, 1);
    d.no_weak = no_weak;
    static uint8_t buf[4096];
    double phase = 0, n_px = 0, sc = 0, qc = 0, sy = 0, qy = 0;
    int field = 0, wk = 0;
    for (long n = 0; field < FIELDS; ) {
        for (int i = 0; i < 4096; i++, n++) {
            /* late: a clean picture without burst nor colour for 12 fields (a camera that starts after the transmitter),
             * then colour, and the noise only from field 14 */
            phase += -0.3 + 0.858 / 40 * composite(n / FS, late && field < 12 ? 0.0 : 1.0, late && field < 12 ? 0.0 : 1.5);
            buf[i] = (uint8_t)(int)lround((phase + (late && field < 14 ? 0.05 : sigma) * gauss()) * 256 / (2 * M_PI));
        }
        if (fm_cvbs_process_phase8(&d, buf, 4096) > 0) {
            if (field >= (late ? 17 : WARM))
                for (int y = Y0 + 20; y < Y1 - 20; y++)
                    for (int x = 200; x < 440; x++) {
                        const uint32_t p = d.fb[y * CVBS_OUT_W + x];
                        const double c = (double)((p >> 16) & 255) - (double)(p & 255), g = (double)((p >> 8) & 255);
                        sc += c; qc += c * c; sy += g; qy += g * g; n_px++;
                    }
            if (d.wk > wk) wk = d.wk;
            field++;
        }
    }
    const double mc = sc / n_px, my = sy / n_px;
    return (spread_t){ sqrt(qc / n_px - mc * mc), sqrt(qy / n_px - my * my), mc, wk };
}

/* Weak signal: no change while the noise is low; with much noise, much less colour noise and grain, the colour kept */
static void weak_signal(void) {
    const spread_t lo = spread(0.05, 0, 0);
    printf("%s phase noise 0.05 rad: weak level %d\n", pal ? "PAL" : "NTSC", lo.wk);
    CHECK(lo.wk == 0, "a clean signal takes the strong-signal path: weak level %d", lo.wk);
    const spread_t a = spread(WEAK_SIGMA, 1, 0), b = spread(WEAK_SIGMA, 0, 0), c = spread(WEAK_SIGMA, 0, 1);
    printf("%s phase noise %.2f rad, weak level %d: R-B spread %.1f -> %.1f, G spread %.1f -> %.1f, R-B mean %.1f -> %.1f\n",
           pal ? "PAL" : "NTSC", WEAK_SIGMA, b.wk, a.sd_c, b.sd_c, a.sd_y, b.sd_y, a.mean_c, b.mean_c);
    CHECK(a.wk == 0 && b.wk >= 30, "levels %d (held off) and %d", a.wk, b.wk);
    CHECK(b.sd_c < 0.5 * a.sd_c, "colour noise %.1f -> %.1f", a.sd_c, b.sd_c);
    CHECK(b.sd_y < 0.8 * a.sd_y, "grain %.1f -> %.1f", a.sd_y, b.sd_y);
    CHECK(fabs(b.mean_c) > 0.6 * fabs(a.mean_c) && b.mean_c * a.mean_c > 0, "colour %.1f -> %.1f", a.mean_c, b.mean_c);
    printf("%s colour after 12 clean fields without burst: R-B mean %.1f, weak level %d\n", pal ? "PAL" : "NTSC", c.mean_c, c.wk);
    CHECK(fabs(c.mean_c) > 0.8 * fabs(b.mean_c) && c.mean_c * b.mean_c > 0, "colour after a start without burst %.1f, else %.1f", c.mean_c, b.mean_c);
}

/* The colour stage is the same with NEON and without: a checksum over random lines and every setting */
static void weak_kernel(void) {
    static fm_cvbs_demod_t w;
    int16_t r[CVBS_CHROMA_MAX + 8], g[CVBS_CHROMA_MAX + 8], b[CVBS_CHROMA_MAX + 8];
    uint32_t sum = 2166136261u;
    for (int k = 0; k < 3 * 2 * 4; k++) {
        w.wk_across = 2 << (k % 3);
        w.wk_down = 1 + (k / 3) % 2;
        const int cn = 208 - 5 * (k % 4);   /* also ends that are no whole vector */
        weak_gain(&w, (k / 6) * 4 + 1);
        for (int line = 0; line < 6; line++) {
            w.line_ctr = (uint32_t)(k * 8 + line);
            for (int i = 0; i < 208; i++) {
                rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
                const int big = (rng >> 24) < 8;   /* some at the int16 limits */
                r[i] = (int16_t)(big ? (rng & 1 ? 32767 : -32768) : (int)(rng & 4095) - 2048);
                b[i] = (int16_t)(big ? (rng & 2 ? 32767 : -32768) : (int)((rng >> 12) & 4095) - 2048);
                g[i] = 0;
            }
            weak_chroma(&w, cn, 0, r, g, b);
            for (int i = 0; i < cn; i++) { sum = (sum ^ (uint16_t)r[i]) * 16777619u; sum = (sum ^ (uint16_t)g[i]) * 16777619u; sum = (sum ^ (uint16_t)b[i]) * 16777619u; }
        }
    }
    printf("weak colour stage checksum %08x (%s)\n", sum, CVBS_NEON ? "NEON" : "C");
    CHECK(sum == WEAK_SUM, "checksum %08x, expected %08x", sum, WEAK_SUM);
}

static void cross_kernel(void) {
    static fm_cvbs_demod_t w;
    static int16_t yb[CVBS_LINE_MAX];
    int16_t c[3][CVBS_CHROMA_MAX + 8];
    uint32_t sum = 2166136261u;
    for (int k = 0; k < 12; k++) {
        w.c_dec = k < 8 ? 4 : 8;
        const int cn = 208 - 8 * (k % 3), yn = w.c_dec * cn - 8 * (k % 4) - (k & 1) * 4;
        const px_cfg_t pc = { .blank = (int16_t)(100 * k), .sy = k % 4, .my = 20000 };
        for (int line = 0; line < 6; line++) {
            w.line_ctr = (uint32_t)(k * 8 + line);
            for (int i = 0; i < yn; i++) {
                rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
                yb[i] = (int16_t)((rng >> 24) < 4 ? (rng & 1 ? 32767 : -32768) : (int)(rng & 1023) + (i / 64 + line) % 5 * 1500);
            }
            for (int p = 0; p < 3; p++) for (int i = 0; i < cn; i++) {
                rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
                c[p][i] = (int16_t)((rng >> 24) < 4 ? (rng & 1 ? 32767 : -32768) : (int)(rng & 8191) - 4096);
            }
            cross_colour(&w, cn, yb, yn, &pc, c[0], c[1], c[2]);
            for (int p = 0; p < 3; p++) for (int i = 0; i < cn; i++) sum = (sum ^ (uint16_t)c[p][i]) * 16777619u;
        }
    }
    printf("cross-colour checksum %08x (%s)\n", sum, CVBS_NEON ? "NEON" : "C");
    CHECK(sum == CROSS_SUM, "checksum %08x, expected %08x", sum, CROSS_SUM);
}

int main(int argc, char **argv) {
    weak_kernel();
    cross_kernel();
    if (argc > 1 && !strcmp(argv[1], "kernel")) return fails ? 1 : 0;    /* under qemu: the NEON part only */
    for (pal = 0; pal < 2; pal++) {
        weak_signal();
        colours();
        shadows();
        text_edges();
        bright_camera();
        bright_moment();
        const double s2 = stripes(2e6), s3 = stripes(3e6);
        printf("stripes of 2 MHz come out at %.2f, of 3 MHz at %.2f\n", s2, s3);
        CHECK(s2 > 0.8 && s3 > 0.7, "%s: %.2f, %.2f", pal ? "PAL" : "NTSC", s2, s3);
    }
    return fails ? 1 : 0;
}
