// SPDX-License-Identifier: AGPL-3.0-or-later
/* Take both lines even when the event and the report reach the writer on the same tick. */
#include "../view/later.h"
static unsigned now;
#define later_to(i, path, text, append) printf("%u %s", now, text)
#define main viewer_main
#include "../view/view.c"
#undef main

static radio_stats_t sample;
void radio_stats(radio_stats_t *s) { *s = sample; }

static void tick(unsigned seconds, unsigned restarts, int failed) {
    now = seconds;
    sample.restarts = restarts;
    sample.failed = failed;
    flight_report(5658, 1000000ull * (seconds + 1), 1000000);
}

int main(void) {
    g_status = "status";
    tick(0, 0, 0);
    tick(3, 1, 0);
    tick(4, 1, 0);
    tick(5, 2, 0);
    tick(10, 2, 0);
    tick(20, 2, 0);
    tick(30, 3, 0);
    tick(31, 3, 0);
    tick(32, 5, 0);       /* two restarts between polls, one observed change */
    tick(40, 5, 0);
    tick(42, 5, 1);
    tick(50, 5, 1);
    return 0;
}
