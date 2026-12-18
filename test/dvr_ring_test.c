// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/dvr_ring.c"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void make_field(field_t *f, int h, int lower, uint8_t yv, uint8_t cb, uint8_t cr)
{
    memset(f, 0, sizeof *f);
    f->h = h;
    f->lower = lower;
    memset(f->y, yv, (size_t)h * FIELD_W);
    memset(f->c[0], cb, (size_t)h * (FIELD_W / 2));
    memset(f->c[1], cr, (size_t)h * (FIELD_W / 2));
}

int main(void)
{
    /* ---- off / invalid returns NULL ---- */
    CHECK(dvr_ring_create(0, 15, 1500000u) == NULL);

    /* ---- 5 s ring at 10 fps = 50 frames, wraparound & window slicing ---- */
    dvr_ring_t *r = dvr_ring_create(5, 10, 1500000u);
    CHECK(r != NULL);
    CHECK(dvr_ring_capacity_secs(r) == 5);
    CHECK(dvr_ring_count(r) == 0);
    CHECK(dvr_ring_available_secs(r) == 0);

    static field_t f, out;
    uint64_t t = 1000000u;
    /* Feed 70 frames (7 s) at 100 ms intervals -> ring wraps and holds frames 20..69 */
    for (int i = 0; i < 70; i++) {
        make_field(&f, 240, i & 1, (uint8_t)(16 + i), (uint8_t)(80 + i), (uint8_t)(140 + i));
        CHECK(dvr_ring_push(r, &f, 1, t) == 1);
        /* A second push 20 ms later is rate-limited */
        CHECK(dvr_ring_push(r, &f, 1, t + 20000u) == 0);
        t += 100000u;
    }
    CHECK(dvr_ring_count(r) == 50u);
    CHECK(dvr_ring_available_secs(r) == 5);
    CHECK(dvr_ring_is_frozen(r) == 0);

    /* Oldest frame (logical 0) should be frame 20, newest (logical 49) should be frame 69 */
    CHECK(dvr_ring_unpack(r, 0, &out) == 0);
    CHECK(out.h == 240 && out.y[10][10] == (uint8_t)(16 + 20) && out.c[0][10][10] == (uint8_t)(80 + 20) && out.c[1][10][10] == (uint8_t)(140 + 20));
    CHECK(dvr_ring_unpack(r, 49, &out) == 0);
    CHECK(out.y[10][10] == (uint8_t)(16 + 69));

    /* Window slicing: last 2 s -> start 30, count 20; last 10 s -> clamped to start 0, count 50 */
    size_t start = 999, count = 999;
    CHECK(dvr_ring_window(r, 2, &start, &count) == 1 && start == 30u && count == 20u);
    CHECK(dvr_ring_window(r, 10, &start, &count) == 1 && start == 0u && count == 50u);

    /* ---- Signal loss: continues recording for 1.5 s, then freezes so snow doesn't overwrite ---- */
    for (int i = 0; i < 30; i++) {
        make_field(&f, 240, 0, 250, 128, 128);     /* snow */
        dvr_ring_push(r, &f, 0, t);
        if (i == 10) CHECK(dvr_ring_should_suggest(r, t, 2000000u, 2000000u) == 0);    /* 1.0 s < 2.0 s */
        if (i == 20) {
            CHECK(dvr_ring_is_frozen(r) == 1);
            CHECK(dvr_ring_should_suggest(r, t, 2000000u, 2000000u) == 1);             /* fires once */
            CHECK(dvr_ring_should_suggest(r, t, 2000000u, 2000000u) == 0);             /* not twice */
        }
        t += 100000u;
    }
    /* Because it froze after 1.5 s (15 snow frames), oldest 35 frames are STILL real video, not snow! */
    CHECK(dvr_ring_unpack(r, 0, &out) == 0);
    CHECK(out.y[10][10] != 250);

    /* ---- clear_suggested allows retry while signal remains lost ---- */
    dvr_ring_clear_suggested(r);
    CHECK(dvr_ring_should_suggest(r, t, 2000000u, 2000000u) == 1);
    CHECK(dvr_ring_should_suggest(r, t, 2000000u, 2000000u) == 0);

    /* ---- Lock during replay prevents overwrites even if video returns ---- */
    dvr_ring_set_locked(r, 1);
    make_field(&f, 240, 0, 42, 128, 128);
    CHECK(dvr_ring_push(r, &f, 1, t) == 0);
    dvr_ring_set_locked(r, 0);
    t += 100000u;
    CHECK(dvr_ring_push(r, &f, 1, t) == 1);
    CHECK(dvr_ring_is_frozen(r) == 0);

    dvr_ring_destroy(r);

    /* ---- PAL 50 Hz (20 ms fields) at 15 fps maintains 15 fps (phase-preserving deadline) ---- */
    dvr_ring_t *pal = dvr_ring_create(10, 15, 1500000u);
    CHECK(pal != NULL);
    make_field(&f, 288, 0, 100, 128, 128);
    uint64_t pt = 1000000u;
    size_t pal_pushed = 0;
    for (int i = 0; i < 250; i++) { /* 5.0 s at 50 Hz */
        pal_pushed += (size_t)dvr_ring_push(pal, &f, 1, pt);
        pt += 20000u;
    }
    CHECK(pal_pushed == 75u);
    CHECK(dvr_ring_available_secs(pal) == 5);
    dvr_ring_destroy(pal);

    /* ---- NTSC 59.94 Hz (16.683 ms fields) at 15 fps maintains 15 fps ---- */
    dvr_ring_t *ntsc = dvr_ring_create(10, 15, 1500000u);
    CHECK(ntsc != NULL);
    make_field(&f, 240, 0, 100, 128, 128);
    uint64_t nt = 1000000u;
    size_t ntsc_pushed = 0;
    for (int i = 0; i < 300; i++) { /* ~5.0 s at 59.94 Hz */
        ntsc_pushed += (size_t)dvr_ring_push(ntsc, &f, 1, nt);
        nt += 16683u;
    }
    CHECK(ntsc_pushed == 75u);
    CHECK(dvr_ring_available_secs(ntsc) == 5);
    dvr_ring_destroy(ntsc);

    if (fails) return 1;
    puts("dvr_ring: ok");
    return 0;
}
