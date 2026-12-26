// SPDX-License-Identifier: AGPL-3.0-or-later
/* The DSP owns only its fixed windows. CP keeps the ring and uncommitted
 * packet until the deadline and independent arithmetic check have passed. */
#include "mrs_shared.h"
#define MI ((volatile mrs_info *)(uintptr_t)MRS_INFO)
#define BOX ((volatile uint32_t *)(uintptr_t)MRS_BOX)
#define ELAPSED (REG32(DWT_CYCCNT) - mrs_start)
static uint32_t mrs_start, mrs_last_off, mrs_last_shift;
#define MRS_PREFIX_SAMPLES 1728u
static cp_w_prefix mrs_acc;
_Static_assert(MRS_PREFIX_SAMPLES % CP_W_STEP == 0, "staging boundaries");
_Static_assert(MRS_PREFIX_SAMPLES % 8 == 0 && MRS_PREFIX_SAMPLES < N3_PIECE, "complete lines only");

static __attribute__((noinline)) void mrs_copy(void *dst, const void *src)
{
    /* Only after a matching DONE. Request four result lines ahead, then
     * copy the last four without ever hinting beyond the isolated span. */
    _Static_assert(N3_RESULT_BYTES == 4032 && !(N3_RESULT & 31), "MRS result lines");
    unsigned bytes = N3_RESULT_BYTES - 128;
    __asm__ volatile("1: pld [%[s], #128]\n\t"
                     "ldmia %[s]!, {r3-r6,r8-r11}\n\tstmia %[d]!, {r3-r6,r8-r11}\n\t"
                     "subs %[n], #32\n\tbne 1b\n\t"
                     "movs %[n], #128\n\t"
                     "2: ldmia %[s]!, {r3-r6,r8-r11}\n\tstmia %[d]!, {r3-r6,r8-r11}\n\t"
                     "subs %[n], #32\n\tbne 2b"
                     : [d] "+&r"(dst), [s] "+&r"(src), [n] "+&r"(bytes)
                     : : "r3","r4","r5","r6","r11","r8","r9","r10","memory","cc");
}

/* Only this command line and seven vector rows have changed since the
 * prior full clean and invalidate. The ring is read-only on CP, the result
 * is isolated and first read after DONE. Keep the full flush at stream
 * setup, prefix completion and after every block, including CP fallback. */
#define MRS_VECTOR_ROWS 7u
#define MRS_DCCIMVAC 0xe000ef70u
static inline void mrs_publish_inputs(void)
{
    __asm__ volatile("dsb sy" ::: "memory");
    REG32(MRS_DCCIMVAC) = MRS_BOX;
    for (unsigned offset=0; offset<MRS_VECTOR_ROWS*64u; offset+=32u)
        REG32(MRS_DCCIMVAC) = MRS_BOX+128u+offset;
    __asm__ volatile("dsb sy" ::: "memory");
}

static __attribute__((noinline,minsize)) int mrs_command(unsigned cmd, unsigned up, const uint32_t *iq)
{
    const unsigned seq = MI->seq + 1;
    BOX[1] = up - 8u;
    BOX[2] = BOX[4] = BOX[5] = 0;
    BOX[3] = seq;
    BOX[6] = iq ? mrs_last_off : 0;
    if (cmd == 1) mrs_publish_inputs();
    else cp_dcache_flush_all();
    /* Cache cleaning can itself be preempted. Keep CMD idle and leave
     * the sequence unspent if less than 110 us (wide) or 100 us (narrow)
     * remains to receive, check and publish. This is a pre-submit bypass
     * only. Both widths retain the same measured 81,900-cycle budget. */
    if (cmd == 1 && ELAPSED > MRS_BUDGET - (g_mrc.stride == 4 ? 68640u : 62400u)) {
        return MRC_NOT_SUBMITTED;
    }
    BOX[0] = cmd;
    MI->seq = seq;
    REG32(MRS_DCCIMVAC) = MRS_BOX;
    __asm__ volatile("dsb sy" ::: "memory");
    if (iq) g_mrc.peak = mrc4_scan(iq, N3_PIECE, g_mrc.stride, &g_mrc.full, &g_mrc.looked);
    for (unsigned poll=0; poll<4096 && ELAPSED < MRS_BUDGET; ++poll) {
        REG32(SCB_DCIMVAC) = MRS_BOX;
        __asm__ volatile("dsb sy" ::: "memory");
        if (!BOX[5]) continue;
        if (BOX[6] == (iq ? mrs_last_off : 0) && BOX[5] == cmd+2 && BOX[4] == seq && BOX[3] == seq &&
            BOX[2] == (cmd == 1 ? MRS_ID : 0) && BOX[1] == up-8u && !BOX[0]) return 0;
        return MRC_JOB_FAILED;
    }
    return MRC_DEADLINE;
}

/* A quarantined worker never gets another RUN. Its only permitted
 * operation after a deadline is STOP, and only after two coherent snapshots
 * of the matching reply. Its output stays isolated through radio_stock. */
static __attribute__((noinline,minsize)) int mrs_can_stop(void)
{
    if (!MI->fault) return g_mrc.combine != 0;
    if (MI->fault != MRC_DEADLINE || MI->seq < 2 || MI->mismatches) return 0;
    for (int i=0; i<2; ++i) {
        REG32(SCB_DCIMVAC) = MRS_BOX;
        __asm__ volatile("dsb sy" ::: "memory");
        if (BOX[6] != mrs_last_off || BOX[0] || BOX[1] != mrs_last_shift || BOX[2] != MRS_ID ||
            BOX[3] != MI->seq || BOX[4] != MI->seq || BOX[5] != 3) return 0;
    }
    return 1;
}

static __attribute__((noinline,minsize)) int mrs_combine(const uint32_t *iq, const int8_t *w,
                                                         const int32_t *b, uint32_t up, uint8_t *dst)
{
    /* Only expose complete capture lines already behind the hardware writer.
     * The relative offset is checked again by CEVA, and echoed on completion. */
    const uint32_t off = (uintptr_t)iq - MRS_RING;
    if ((off & 63u) || off > MRS_CAPACITY - N3_PIECE*4u*g_mrc.stride) {
        return MRC_NOT_SUBMITTED;
    }
    /* Startup supplied the invariant clamp masks in rows 7..11. */
    mrs_vectors(BOX+32, w, b, up, MRS_VECTOR_ROWS);
    mrs_last_off = off;
    mrs_last_shift = up - 8u;
    int rc = mrs_command(1, up, iq);
    if (rc) return rc;
    mrs_copy(dst, (const void *)N3_RESULT);
    /* A rotating complex sample catches stale data, gain and lane errors. */
    unsigned k = MI->seq % N3_PIECE;
    const uint32_t *pair = iq + g_mrc.stride*k;
    uint32_t sample[2] = {pair[0], pair[1]};
    if (g_mrc.stride == 4u) {
        sample[0] = cp_shadd8(sample[0], pair[2]);
        sample[1] = cp_shadd8(sample[1], pair[3]);
    }
    const int8_t *v = (const int8_t *)sample;
    int x = b[0], y = b[1];
    for (unsigned j=0; j<8; j+=2) {
        x += v[j]*w[j] - v[j+1]*w[j+1];
        y += v[j+1]*w[j] + v[j]*w[j+1];
    }
    int gain = 1 << up;
    x = (x * gain + 128) >> 8;
    y = (y * gain + 128) >> 8;
    if ((int8_t)dst[2*k] != (x < -128 ? -128 : x > 127 ? 127 : x) ||
        (int8_t)dst[2*k+1] != (y < -128 ? -128 : y > 127 ? 127 : y)) {
        ++MI->mismatches;
        return MRC_JOB_FAILED;
    }
    return ELAPSED >= MRS_BUDGET ? MRC_DEADLINE : MRC_OK;
}
