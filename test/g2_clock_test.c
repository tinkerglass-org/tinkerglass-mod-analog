// SPDX-License-Identifier: AGPL-3.0-or-later
/* A clean signal after the flywheel acquired the other standard's clock. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../view/fm_cvbs_demod.h"
#include "../view/pigeon_stream.h"

static fm_cvbs_demod_t decoder;

int main(int argc, char **argv) {
    assert(argc == 3);
    const int pal = !strcmp(argv[1], "pal");
    const int disturb = !strcmp(argv[2], "disturb");
    fm_cvbs_init(&decoder, PIGEON_RATE, 1);
    decoder.recover_line_period = 1;
    decoder.despike = CVBS_CLICK_IMPULSES;
    decoder.steady_black = 1;
    int8_t samples[2560];
    uint8_t phase[sizeof samples], accumulator = 0;
    unsigned repaired_before = 0, locked = 0;
    for (unsigned chunk = 0; chunk < 1500; ++chunk) {
        assert(fread(samples, 1, sizeof samples, stdin) == sizeof samples);
        if (chunk == 900) {
            assert(decoder.hsync_locked && decoder.v_locked);
            repaired_before = decoder.line_period_corrections;
            if (disturb) {
                decoder.p_est = PIGEON_RATE / (pal ? 15734.2657f : 15625.0f);
                decoder.h_lines = 0;
                decoder.std_hold = 0;   /* the newer decoder clamps p_est to a held standard otherwise */
                decoder.v_locked = decoder.v_have = 0;
            }
        }
        accumulator = pigeon_phase(accumulator, samples, phase, sizeof phase);
        fm_cvbs_process_phase8(&decoder, phase, sizeof phase);
        if (chunk > 900) locked += !!decoder.v_locked;
    }
    assert(getchar() == EOF && !ferror(stdin));
    assert(decoder.v_locked && decoder.color_locked && locked >= 400);
    /* The newer decoder also recovers through h_relock() (PAL in this test),
     * which resets the line period without using line_period_corrections(). */
    assert(!disturb ? decoder.line_period_corrections == repaired_before
                    : decoder.line_period_corrections >= repaired_before &&
                      decoder.line_period_corrections <= repaired_before + 1);
    assert((decoder.detected_std == CVBS_STD_PAL) == pal);
}
