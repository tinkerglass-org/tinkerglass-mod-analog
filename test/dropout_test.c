// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../view/dropout.h"
#include <assert.h>
#include <stdio.h>

static dropout_t s;
#define PERIOD 15360u

/* A periodic 32-byte dropout and a clean moving edge. Odd piece lengths force
 * the history ring to wrap inside the piece, sometimes inside a dropout. */
static void stream(int height, int pulse, int moving, unsigned periods) {
    uint8_t buf[2047];
    const unsigned line = height == 288 ? 983 : 976;
    for (unsigned at = 0; at < periods * PERIOD;) {
        unsigned n = periods * PERIOD - at;
        if (n > sizeof buf) n = sizeof buf;
        for (unsigned i = 0; i < n; i++) {
            unsigned t = at+i;
            int value = moving && (t % line < 200 + (t/line/11) % 500) ? 32 : -12;
            buf[i] = (uint8_t)(pulse && t % PERIOD >= 10438 && t % PERIOD < 10470 ? 90 : value);
        }
        uint8_t before[sizeof buf];
        memcpy(before, buf, n);
        dropout_piece(&s, buf, n, height, height == 288 ? 983.04f : 976.16f);
        if (!pulse) assert(!memcmp(buf, before, n));
        if (pulse && at > 260 * PERIOD) {
            for (unsigned i = 0; i < n; i++) assert((int8_t)buf[i] == -12);
        }
        at += n;
    }
}

static void history(int height, unsigned lines) {
    /* A half-sample delay should average two neighbours on the correct line. */
    uint8_t data[2048] = {0};
    dropout_begin(&s, 1, 1, 1);
    dropout_piece(&s, data, sizeof data, height, 980.5f);
    dropout_piece(&s, data, sizeof data, height, 980.5f);
    unsigned off = 4096 - 980 * lines;
    s.ring[off] = 40;
    s.ring[off - 1] = 20;
    s.doc.n_win = 1;
    s.doc.win[0][0] = 4096;
    s.doc.win[0][1] = 4097;
    dropout_piece(&s, data, 2, height, 980.0f + 0.5f / lines);
    assert(data[0] == 30 && !data[1]);
}

int main(void) {
    const unsigned bins = PERIOD >> DOC_BIN_SH;
    for (unsigned width = DOC_WIN_MAX; width <= DOC_WIN_MAX + 1; width++) {
        cvbs_doc_t d = { .period = PERIOD };
        for (unsigned j = 0; j < width; j++) d.hist[(bins + j - 10) % bins] = 100;
        cvbs_doc_eval(&d);
        assert(!!d.mask[0] == (width == DOC_WIN_MAX));
        assert(d.mask[bins - 1] == d.mask[0]);
    }
    for (int h = 240; h <= 288; h += 48) {
        dropout_begin(&s, 1, 1, 1);
        stream(h, 0, 1, 540);
        assert(!s.doc.patched && !s.doc.n_win);
        stream(h, 1, 0, 540);
        assert(s.doc.patched && s.doc.n_win == 1);
        stream(h, 0, 0, 1300);
        assert(!s.doc.n_win);
    }
    history(240, 2);
    history(288, 4);
    uint8_t buf[128] = {0};
    for (int i = 0; i < 5; i++) {
        dropout_begin(&s, 1, 1, 1);
        dropout_piece(&s, buf, sizeof buf, 240, 976);
        s.doc.n_win = 1;
        if (i == 0) dropout_begin(&s, 1, 1, 1);  /* gap */
        if (i == 1) dropout_begin(&s, 2, 0, 1);  /* retune */
        if (i == 2) dropout_begin(&s, 1, 0, 0);  /* disabled or phase input */
        if (i == 3) dropout_piece(&s, buf, sizeof buf, 0, 976); /* lost lock */
        dropout_piece(&s, buf, sizeof buf, i == 4 ? 288 : 240, 976);
        assert(s.doc.pos == sizeof buf && !s.doc.n_win);
    }
    puts("dropout tests passed");
}
