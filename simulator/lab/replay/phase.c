// SPDX-License-Identifier: AGPL-3.0-or-later
/* Match test/chain_test.c's phase checksum at the input of the decoder. */
#include "replay.h"
#include <stdio.h>
#include <string.h>

int main(int argc, char **argv) {
    if (argc != 3) return 1;
    int derived = !strcmp(argv[2], "derived");
    if ((derived ? replay_open_derived : replay_open)(argv[1])) return 1;
    static uint8_t phase[65536];
    uint32_t lost;
    unsigned long long hash = 1469598103934665603ull;
    int n;
    while ((n = replay_next(phase, &lost)) > 0) {
        if (lost) return 1;
        for (int i = 0; i < n; ++i) {
            hash ^= phase[i];
            hash *= 1099511628211ull;
        }
    }
    replay_close();
    if (n < 0) return 1;
    printf("%016llx\n", hash);
    return 0;
}
