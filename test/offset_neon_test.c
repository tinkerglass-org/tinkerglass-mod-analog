// SPDX-License-Identifier: AGPL-3.0-or-later
/* Build twice with the same Android AArch64 clang as the viewer.
 *   $CC -O3 -mtune=cortex-a55 -DOFFSET_REFERENCE -c test/offset_neon_test.c -o ref.o
 *   $CC -O3 -mtune=cortex-a55 test/offset_neon_test.c ref.o -lm -o offset_neon_test
 * Also repeat both commands with -ffp-contract=off. */
#ifdef OFFSET_REFERENCE
#define CVBS_NO_NEON
#define offset_forget reference_forget
#define offset_regain reference_regain
#define offset_measure reference_measure
#define offset_map reference_map
#define offset_known reference_known
#define offset_remove reference_remove
#endif
#include "../view/offset.c"

#ifdef OFFSET_REFERENCE
void reference_state(void *out) { memcpy(out, A, sizeof A); }
#elif !defined(OFFSET_UNFUSED_SAMPLES)
#include <stdio.h>
int main(void) {
    puts("Offset NEON comparison skipped on this toolchain");
    return 77;
}
#else
#include <stdio.h>
#include <sys/mman.h>
#include <unistd.h>

void reference_forget(int);
void reference_regain(void);
void reference_measure(const uint8_t *, int, int, int, float *);
void reference_map(const uint8_t *, uint8_t *, int, int);
int reference_known(int);
void reference_state(void *);

static uint32_t seed = 13452137;
static uint8_t random_byte(void) {
    seed = 1664525u * seed + 1013904223u;
    return (uint8_t)(seed >> 24);
}

int main(void) {
    const long page = sysconf(_SC_PAGESIZE);
    if (page <= 0) return 2;
    const size_t size = ((OFFSET_BLOCK + page - 1) / page) * page;
    uint8_t *buf = mmap(NULL, size + page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    if (buf == MAP_FAILED || mprotect(buf + size, page, PROT_NONE)) return 2;
    for (int a = 0; a < 4; ++a) {
        reference_forget(a);
        offset_forget(a);
    }

    /* Put the final byte immediately before an inaccessible page.
     * Sweep all lengths, then exercise steady-state compact frames. */
    const int count = OFFSET_BLOCK + 1 + 5000;
    for (int block = 0; block < count; ++block) {
        const int n = block <= OFFSET_BLOCK ? block : 2016;
        uint8_t *p = buf + size - n;
        uint8_t phase = random_byte();
        for (int i = 0; i < n; ++i) {
            const uint8_t r = random_byte();
            switch (block % 6) {
            case 0: p[i] = r; break;
            case 1: p[i] = phase += 25 + (r & 7); break;
            case 2: p[i] = phase += 25 + (r & 31); break;
            case 3: p[i] = r & 128; break;
            case 4: p[i] = (uint8_t)i; break;
            default: p[i] = phase += r % 16; break;
            }
        }
        const int ant = block / 1500 % 4, measure = block % 263 != 78;
        if (block % 1079 == 0) { reference_regain(); offset_regain(); }
        if (block % 3023 == 0) { reference_forget(ant); offset_forget(ant); }
        const int known = reference_known(ant) == offset_known(ant);
        float old[2], actual[2];
        uint8_t state[sizeof A], expected[OFFSET_BLOCK], mapped[OFFSET_BLOCK];
        reference_measure(p, n, ant, measure, old);
        offset_measure(p, n, ant, measure, actual);
        reference_map(p, expected, n, ant);
        offset_map(p, mapped, n, ant);
        reference_state(state);
        if (!known || memcmp(old, actual, sizeof old) || memcmp(state, A, sizeof A) || memcmp(expected, mapped, n)) {
            fprintf(stderr, "Offset mismatch on block %d, length %d, antenna %d\n", block, n, ant);
            return 1;
        }
    }
    munmap(buf, size + page);
    printf("Offset NEON matched scalar state and maps for %d blocks\n", count);
    return 0;
}
#endif
