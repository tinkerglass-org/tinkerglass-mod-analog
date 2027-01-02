// SPDX-License-Identifier: AGPL-3.0-or-later
/* Same FM-S8 data, three delivery schedules. Only a known discard may skip samples. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include "../view/fm_cvbs_demod.h"
#include "../view/pigeon_stream.h"
enum { BLOCK = 5120, BATCH = 92160 };
static fm_cvbs_demod_t video;
static int8_t samples[3840000];

static void decode(unsigned period) {
    pigeon_clock_t clock = {0};
    uint8_t phase[BLOCK], at = 0;
    unsigned fields = 0;
    fm_cvbs_init(&video, PIGEON_RATE, 1);
    for (size_t off = 0; off < sizeof samples; off += BLOCK) {
        uint64_t t = 1000000 + off / BATCH * period;
        assert(!pigeon_account(&clock, t, BLOCK, 0));
        at = pigeon_phase(at, samples + off, phase, BLOCK);
        fields += fm_cvbs_process_phase8(&video, phase, BLOCK) > 0;
    }
    assert(clock.max_idle_us == period);
    assert(fields >= 10 && video.hsync_on_time > 3500);
    printf("%u %u %u\n", fields, video.line_ctr, video.hsync_on_time);
}

int main(void) {
    if (fread(samples, 1, sizeof samples, stdin) != sizeof samples || getchar() != EOF) return 2;
    decode(6000);
    decode(23040);
    decode(31000);
    pigeon_clock_t clock = {0};
    assert(!pigeon_account(&clock, 1, BLOCK, 1));
    assert(!pigeon_account(&clock, 3, 17, 1));
    assert(pigeon_account(&clock, 30000, BLOCK, 0) == BLOCK + 17);
    assert(!pigeon_account(&clock, 30001, BLOCK, 0));
    clock.carry = UINT32_MAX - 1;
    assert(!pigeon_account(&clock, 30002, 10, 1));
    assert(pigeon_account(&clock, 30003, BLOCK, 0) == UINT32_MAX);
    return 0;
}
