// SPDX-License-Identifier: AGPL-3.0-or-later
/* Exercise the production row callback, including sink failure during a flush. */
#include "../pigeon/rows.h"
#include <assert.h>
#include <string.h>

static pr_encoder e;
static unsigned sent, fail_at;

static int verify(void *ctx, const uint8_t *p, unsigned n) {
    (void)ctx;
    assert(n == PR_RECORD && !memcmp(p, "PRW1", 4));
    assert(p[4] == 7 && p[8] == sent * 2);
    assert(pr_check(p) == (unsigned)(p[14] | p[15] << 8));
    for (unsigned i = 0; i < 2 * PR_WIDTH; ++i)
        assert(p[PR_HEADER + i] == sent * 2 + i / PR_WIDTH + 23);
    return ++sent == fail_at ? -1 : 0;
}

static void line(unsigned y) {
    fm_cvbs_demod_t *d = &e.demod;
    memset(d->out_y[0], 23 + y, sizeof d->out_y[0]);
    d->row_sink(d->row_context, y);
}

static void start(unsigned height, unsigned low) {
    pr_init(&e, 0, verify, NULL);
    sent = fail_at = 0;
    e.demod.out_h = height;
    e.demod.frames_completed = 7;
    e.demod.v_len = height == 240 ? 262.5f : 312.5f;
    e.demod.hsync_locked = e.demod.v_locked = 1;
    e.demod.h_low = low;
    e.demod.hsync_on_time = UINT32_MAX - 4;
}

int main(void) {
    for (unsigned h = 240; h <= 288; h += 48) {
        start(h, 0);
        line(0); line(1);
        assert(sent == 1); /* ordinary video has no extra delay */
        for (int mode = 0; mode < 9; ++mode) {
            start(h, 100);
            for (unsigned y = 0; y < PR_RECOVERY_LINES; ++y) {
                if (mode == 1 && y == 3) continue;
                if (mode == 2 && y == 6) pr_gap(&e, 5120);
                if (mode == 3 && y == 9) ++e.demod.frames_completed;
                if (mode == 4 && y == 8) e.demod.v_locked = 0;
                line(y);
            }
            assert(sent == 0);
            e.demod.h_low = mode == 5 ? 22 : 0;
            e.demod.missed_hsync = mode == 6;
            e.demod.hsync_on_time += mode == 7 ? 7 : 8;
            if (mode == 8) fail_at = 3;
            line(PR_RECOVERY_LINES);
            if (mode == 8) {
                assert(e.failed && sent == 3 && e.emitted == 2);
                assert(pr_flush(&e) < 0);
            } else if (mode) assert(!sent && !e.emitted);
            else {
                assert(sent == PR_RECOVERY_LINES / 2);
                line(PR_RECOVERY_LINES + 1);
                assert(sent == PR_RECOVERY_LINES / 2 + 1 && e.emitted == sent);
            }
        }
    }
}
