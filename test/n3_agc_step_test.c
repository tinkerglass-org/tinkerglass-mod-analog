// SPDX-License-Identifier: GPL-3.0-or-later
#include "../hook/n3_agc_step.h"
#include "../hook/n3gain.h"
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static int settle(int inband, int extra_stale, int *steps)
{
    struct n3_agc a;
    memset(&a, 0, sizeof(a));
    n3_agc_retune(&a);
    int idx = 12, in_force[4] = { 12, 12, 12, 12 };
    unsigned long long t = 1000000ull;
    *steps = 0;
    for (int e = 0; e < 60; e++) {
        t += 68000ull;
        int measured = in_force[inband ? 2 : 1];
        double lvl = 3000.0;
        for (int d = 12; d > measured; d--) lvl *= 0.794;
        int n = n3_agc_step(&a, t, lvl > 1300.0 ? 1300u : (unsigned)lvl, idx, 0);
        if (n != idx) {
            (*steps)++;
            if (inband && extra_stale) n3_agc_inband(&a);
        }
        idx = n;
        in_force[3] = in_force[2]; in_force[2] = in_force[1]; in_force[1] = in_force[0]; in_force[0] = idx;
    }
    return idx;
}

/* N3 CH0 envelope fixture, 128 half-ms frames per decision. */
static int ch0(struct n3_agc *a, unsigned epoch, unsigned pk, int idx, int locked, int floor_idx)
{
    return n3_agc_ch0(a, epoch * 64000ull, pk, idx, locked, floor_idx, N3_CH0_MAX_IDX, 130, 620);
}

static void test_ch0(void)
{
    struct n3_agc a = {0};
    n3_agc_retune(&a);
    CHECK(ch0(&a, 1, 700, 4, 0, 4) == 4); /* stale */
    CHECK(ch0(&a, 2, 700, 4, 0, 4) == 4);
    n3_agc_retune(&a); /* discard the previous channel's high streak */
    CHECK(ch0(&a, 3, 700, 4, 0, 4) == 4);
    CHECK(ch0(&a, 4, 700, 4, 0, 4) == 4);
    CHECK(ch0(&a, 5, 700, 4, 0, 4) == 5);
    CHECK(ch0(&a, 6, 300, 5, 1, 5) == 5);
    CHECK(ch0(&a, 7, 300, 5, 1, 5) == 5);
    for (unsigned e = 8; e < 45; e++) CHECK(ch0(&a, e, 700, 5, 1, 5) == 5);
    for (unsigned e = 45; e < 48; e++) CHECK(ch0(&a, e, 700, 5, 1, 5) == 5);
    CHECK(ch0(&a, 48, 700, 5, 1, 5) == 6);
    CHECK(ch0(&a, 49, 1200, 6, 1, 6) == 8);
    for (unsigned e = 50; e < 100; e++) CHECK(ch0(&a, e, 300, 8, 1, 7) == 8);
    for (unsigned e = 100; e < 105; e++) CHECK(ch0(&a, e, 80, 8, 1, 8) == 8);
    for (unsigned e = 105; e < 109; e++) CHECK(ch0(&a, e, 80, 8, 1, 7) == 8);
    CHECK(ch0(&a, 109, 80, 8, 1, 7) == 7);
    CHECK(ch0(&a, 110, 1500, 31, 0, 4) == 31);
}

int main(void)
{
    test_ch0();
    /* Unlocked fast step-down settles rapidly without waiting 2.5 s per notch. */
    struct n3_agc a;
    memset(&a, 0, sizeof(a));
    n3_agc_retune(&a);
    int idx = 12;
    unsigned long long t = 10000000ull;
    for (int e = 0; e < 20; e++) {
        t += 68000ull;
        idx = n3_agc_step(&a, t, 1000u, idx, 0);
    }
    CHECK(idx < 10);

    /* Locked steady state enforces 2.5 s cooldown and 4 high epochs. */
    memset(&a, 0, sizeof(a));
    t = 10000000ull;
    a.last_step_us = t;
    CHECK(n3_agc_step(&a, t + 100000ull, 900u, 10, 1) == 10);
    CHECK(n3_agc_step(&a, t + 200000ull, 900u, 10, 1) == 10);
    t += N3_AGC_COOL_US + 1000ull;
    CHECK(n3_agc_step(&a, t, 900u, 10, 1) == 10);
    CHECK(n3_agc_step(&a, t + 1000ull, 900u, 10, 1) == 10);
    CHECK(n3_agc_step(&a, t + 2000ull, 900u, 10, 1) == 10);
    CHECK(n3_agc_step(&a, t + 3000ull, 900u, 10, 1) == 9);

    /* Overload near ADC limit steps down 2 notches immediately when idx >= 7. */
    memset(&a, 0, sizeof(a));
    CHECK(n3_agc_step(&a, 5000000ull, N3_AGC_PK_OVERLOAD, 12, 1) == 10);

    /* In-band stale accounting prevents overshoot on delayed requests. */
    int s0 = 0, s1 = 0, s2 = 0;
    int usb = settle(0, 0, &s0), inb = settle(1, 1, &s1), naive = settle(1, 0, &s2);
    CHECK(inb == usb && naive < usb);

    /* Lock helper boundary. */
    CHECK(n3_agc_locked(1000000ull, 1499999ull) == 1);
    CHECK(n3_agc_locked(1000000ull, 1500000ull) == 0);
    CHECK(n3_agc_locked(0ull, 1000ull) == 0);

    if (fails) { printf("%d check(s) failed\n", fails); return 1; }
    printf("n3_agc_step: OK (usb=%d inband=%d naive=%d unlocked_idx=%d)\n", usb, inb, naive, idx);
    return 0;
}
