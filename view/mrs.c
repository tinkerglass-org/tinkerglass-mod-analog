// SPDX-License-Identifier: AGPL-3.0-or-later
/* N3 firmware 01.00.0900 only. The service owns the radio and has loaded
 * a fresh receive hook. Check the image and a fresh known-answer vector
 * before the CP may issue a single stream of work. */
#include "mrs.h"
#include "radio.h"
#include "tg_contract.h"
#include "../gen/tg_analog_contract.h"
#if TG_CP_LAYOUT == 2 && TG_TUNE_LAYOUT == 2
#include "../hook/n3_dsp_boot.h"
#include "../hook/n3_mrc_layout.h"
#include <sys/random.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#define MRS_BL_ADDR     N3_DSP_HOOK_ADDR
#define MRS_BL_ORIG     N3_DSP_HOOK_ORIG
#define MRS_BL_PATCH    N3_DSP_HOOK_PATCH
#define MRS_TRAMP_ADDR  N3_DSP_TRAMP_ADDR
#define MRS_TRIG_ADDR   N3_DSP_TRIG_ADDR
#define MRS_TICK_ADDR   N3_DSP_TICK_ADDR
#define MRS_BOOTS_ADDR  N3_DSP_BOOTS_ADDR
#define MRS_DMEM_AP     0x72000000u
#define MRS_CTRL_AP     (MRS_DMEM_AP + 0x27000u)
enum { MRS_SAMPLES = N3_PIECE, MRS_INPUT = N3_INPUT_BYTES, MRS_OUTPUT = N3_RESULT_BYTES };

#include "../hook/mrs_shared.h"
#include "mrs_image.h"
_Static_assert(sizeof mrs_loader == 544 && sizeof mrs_stage == 2336 &&
               N3_STAGE + sizeof mrs_stage <= N3_INPUT && TG_CP_CTRL_ADDR == CP_CTRL_ADDR, "MRS1 pair");
_Static_assert(sizeof mrs20_loader == 544 && sizeof mrs20_stage == 2496 &&
               N3_STAGE + sizeof mrs20_stage <= N3_INPUT, "MRS1 wide pair");

static uint64_t mrs_now_us(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint64_t)t.tv_sec * 1000000u + (uint64_t)t.tv_nsec / 1000u;
}

static int64_t mrs_now_ms(void) { return (int64_t)(mrs_now_us() / 1000u); }

static int mrs_stop(const volatile int *stop) { return stop && *stop; }

static inline uint8_t mrs_input_byte(uint32_t generation, unsigned i)
{
    /* One complex four-antenna sample per bit. Repeat across all 63 lines. */
    uint8_t value = (uint8_t)(i * 17u + i / 256u * 29u + 3u);
    return (generation >> ((i / 8u) % 32u)) & 1u ? (uint8_t)~value : value;
}

static inline int mrs_input(uint32_t generation, uint8_t *out, unsigned bytes)
{
    if (!generation || !out || bytes != MRS_INPUT) return 0;
    for (unsigned i = 0; i < bytes; ++i) out[i] = mrs_input_byte(generation, i);
    return 1;
}

static inline uint8_t mrs_round(int x)
{
    /* Gain 4 and round-to-nearest with ties toward positive infinity.
     * C division truncates negative values toward zero. */
    x += 32;
    int y = (x < 0 ? x - 63 : x) / 64;
    return (uint8_t)(y < -128 ? -128 : y > 127 ? 127 : y);
}

static int mrs_write_image(uint32_t base, const uint8_t *img, uint32_t len,
                           int64_t deadline_ms, const volatile int *stop)
{
    uint32_t pairs[128u * 2u];
    for (uint32_t off = 0u; off < len;) {
        uint32_t words = (len - off) / 4u;
        if (words > 128u) words = 128u;
        for (uint32_t j = 0u; j < words; j++) {
            const uint32_t o = off + j * 4u;
            pairs[j * 2u] = base + o;
            memcpy(&pairs[j * 2u + 1u], img + o, 4);
        }
        if (radio_ram_write_words(pairs, words, deadline_ms, stop) != 0) return -1;
        off += words * 4u;
    }
    return 0;
}

static int mrs_verify_image(uint32_t base, const uint8_t *img, uint32_t len,
                            int64_t deadline_ms, const volatile int *stop)
{
    uint8_t buf[1024];
    for (uint32_t off = 0u; off < len;) {
        const uint32_t chunk = len - off > sizeof buf ? (uint32_t)sizeof buf : len - off;
        if (radio_ram_read(base + off, buf, chunk, deadline_ms, stop) != 0) return -1;
        if (memcmp(buf, img + off, chunk)) return -1;
        off += chunk;
    }
    return 0;
}

static int mrs_is_final(const uint32_t c[6], uint32_t id)
{
    return c[0] == 0u && c[1] == (uint32_t)-6 && c[2] == id &&
           c[3] == 1u && c[4] == 1u && c[5] == 3u;
}

#include "mrs_kat_stop.h"

static unsigned mrs_output_mismatches(const uint8_t *input, const uint8_t *output, uint32_t *first, int wide)
{
    static const int weights[8] = { 17, -19, 23, -29, -31, 37, 41, 43 };
    unsigned bad = 0u;
    for (unsigned i = 0u; i < MRS_SAMPLES; i++) {
        int re = -127, im = 211;
        for (unsigned k = 0u; k < 8u; k += 2u) {
            /* Wide KAT reads the same 16 KiB slot twice, pairwise signed floor average. */
            const unsigned off = (wide ? (i * 16u) % MRS_INPUT : i * 8u) + k;
            int x = (int8_t)input[off], y = (int8_t)input[off+1];
            if (wide) {
                x = (x + (int8_t)input[off+8]) >> 1;
                y = (y + (int8_t)input[off+9]) >> 1;
            }
            re += x * weights[k] - y * weights[k + 1u];
            im += y * weights[k] + x * weights[k + 1u];
        }
        const uint8_t e0 = mrs_round(re), e1 = mrs_round(im);
        if (output[2u * i] != e0) {
            if (!bad && first) *first = 2u * i;
            bad++;
        }
        if (output[2u * i + 1u] != e1) {
            if (!bad && first) *first = 2u * i + 1u;
            bad++;
        }
    }
    return bad;
}

static int exchange(const uint8_t *input, int wide, int64_t deadline_ms,
                    const volatile int *stop)
{
    uint8_t output[MRS_OUTPUT];
    uint32_t pre[6] = { 0 };
    uint32_t tick0 = 0u, boots0 = 0u;
    int64_t t_start = mrs_now_ms();
    int rc = MRS_UNCERTAIN;

    if (radio_ram_open() != 0) {
        fprintf(stderr, "mrs: receive hook does not answer\n");
        return MRS_UNCERTAIN;
    }

    /* Require the expected stock state before writing anything. */
    uint32_t bl = 0u, trig = 0xffu, tick_boots[2] = { 0, 0 }, tramp_pre[N3_DSP_TRAMP_WORDS];
    if (radio_ram_read(MRS_BL_ADDR, &bl, 4u, deadline_ms, stop) != 0 ||
        radio_ram_read(MRS_TRAMP_ADDR, tramp_pre, sizeof tramp_pre, deadline_ms, stop) != 0 ||
        radio_ram_read(MRS_TRIG_ADDR, &trig, 4u, deadline_ms, stop) != 0 ||
        radio_ram_read(MRS_TICK_ADDR, tick_boots, sizeof tick_boots, deadline_ms, stop) != 0 ||
        radio_ram_read(MRS_CTRL_AP, pre, sizeof pre, deadline_ms, stop) != 0) {
        fprintf(stderr, "mrs: precondition read failed\n");
        goto out;
    }
    tick0 = tick_boots[0];
    boots0 = tick_boots[1];
    int tramp_zero = 1;
    for (unsigned i = 0u; i < N3_DSP_TRAMP_WORDS; i++) if (tramp_pre[i] != 0u) tramp_zero = 0;
    if (bl != MRS_BL_ORIG) {
        fprintf(stderr, "mrs: L1C call word is not the stock 0x%08x; leaving it alone\n", MRS_BL_ORIG);
        goto out;
    }
    if (!tramp_zero) {
        fprintf(stderr, "mrs: L1C trampoline area 0x%08x is not zero; leaving it alone\n", MRS_TRAMP_ADDR);
        goto out;
    }
    if (trig != 0u) {
        fprintf(stderr, "mrs: DSP boot trigger is 0x%08x, not 0; leaving it alone\n", trig);
        goto out;
    }
    if (pre[2] == MRS_ID) {
        fprintf(stderr, "mrs: control page already holds the completion words; refusing stale result\n");
        goto out;
    }

    {
        /* The wide worker uses a different private control address.
         * Check the shared mailbox too, before staging either image. */
        uint32_t prev[6];
        if (radio_ram_read(MRS_BOX, prev, sizeof prev, deadline_ms, stop) ||
            prev[2] == MRS_ID || prev[0] == 1 || prev[0] == 2) {
            fprintf(stderr, "mrs: unreadable or active prior mailbox; refusing reuse\n");
            goto out;
        }
        /* CP initialized its own control page. The DSP has not started yet.
         * Stage the generation KAT as job 1, including real shared transfers. */
        uint32_t ready = 0, box[224] = {1, (uint32_t)-6, 0, 1};
        mrs_info info;
        const int8_t w[8] = {17,-19,23,-29,-31,37,41,43};
        const int32_t b[2] = {-127,211};
        mrs_vectors(box+32, w, b, 2, 12);
        if (radio_ram_read(CP_CTRL_ADDR, &ready, 4, deadline_ms, stop) ||
            ready != CP_READY_MAGIC ||
            radio_ram_read(MRS_INFO, &info, sizeof info, deadline_ms, stop) ||
            !mrs_fresh(&info)) {
            fprintf(stderr, "mrs: CP not fresh ready=%08x\n", ready);
            goto out;
        }
        /* Only a completely checked, idle mailbox can take the no-start
         * path. Stale or unreadable ownership is not a clean CP fallback. */
        rc = MRS_INACTIVE;
        const struct { unsigned addr, n; const void *p; } spans[] = {
            {N3_BOOT, sizeof mrs_loader, wide ? mrs20_loader : mrs_loader},
            {N3_STAGE, wide ? sizeof mrs20_stage : sizeof mrs_stage, wide ? mrs20_stage : mrs_stage},
            {N3_INPUT, MRS_INPUT, input}, {MRS_BOX, sizeof box, box}
        };
        for (int pass=0; pass<2; ++pass) for (unsigned i=0; i<4; ++i) {
            if (pass ? mrs_verify_image(spans[i].addr, spans[i].p, spans[i].n, deadline_ms, stop)
                     : mrs_write_image(spans[i].addr, spans[i].p, spans[i].n, deadline_ms, stop)) {
                fprintf(stderr, "mrs: stage failed pass=%d span=%u\n", pass, i);
                goto out;
            }
        }
        fprintf(stderr, "mrs: MRS1 loader=%zu stage=%zu input=%u control=%zu readback=ok\n",
                sizeof mrs_loader, (size_t)spans[1].n, MRS_INPUT, sizeof box);
    }

    /* Re-check the words we are about to change immediately before the patch. */
    if (radio_ram_read(MRS_BL_ADDR, &bl, 4u, deadline_ms, stop) != 0 ||
        radio_ram_read(MRS_TRIG_ADDR, &trig, 4u, deadline_ms, stop) != 0 ||
        bl != MRS_BL_ORIG || trig != 0u) {
        fprintf(stderr, "mrs: L1C patch site changed before patch (bl=0x%08x trigger=0x%08x)\n", bl, trig);
        goto out;
    }

    /* Arm the trampoline, redirect the L1C search call, then pulse the boot trigger.
     * From the first write on, every path goes through the cleanup below. */
    uint32_t tw[2u * N3_DSP_TRAMP_WORDS];
    uint32_t pair[2] = { MRS_BL_ADDR, MRS_BL_PATCH };
    uint32_t ctrl[6] = { 0 };
    uint32_t tick_boots1[2] = { 0, 0 };
    int done = 0, poll_err = 0, patch_ok = 1, counters_ok = 0;
    uint64_t t_trig = 0u, t_done = 0u;
    for (unsigned i = 0u; i < N3_DSP_TRAMP_WORDS; i++) {
        tw[i * 2u] = MRS_TRAMP_ADDR + 4u * i;
        tw[i * 2u + 1u] = n3_dsp_tramp[i];
    }
    if (radio_ram_write_words(tw, N3_DSP_TRAMP_WORDS, deadline_ms, stop) != 0) {
        fprintf(stderr, "mrs: trampoline write failed\n");
        patch_ok = 0;
    }
    if (patch_ok) {
        if (radio_ram_write_words(pair, 1u, deadline_ms, stop) != 0) {
            fprintf(stderr, "mrs: L1C call patch failed\n");
            patch_ok = 0;
        }
    }
    if (patch_ok) {
        /* Even a lost USB reply can mean the trigger reached the radio. */
        rc = MRS_UNCERTAIN;
        pair[0] = MRS_TRIG_ADDR;
        pair[1] = N3_BOOT;
        if (radio_ram_write_words(pair, 1u, deadline_ms, stop) != 0) {
            fprintf(stderr, "mrs: DSP boot trigger write failed\n");
            patch_ok = 0;
        }
    }
    if (patch_ok) {
        t_trig = mrs_now_us();
        /* Poll the six control words the worker writes last. */
        int64_t poll_end = deadline_ms - 200;
        if (poll_end <= mrs_now_ms()) poll_end = deadline_ms;
        for (;;) {
            if (mrs_stop(stop)) break;
            if (mrs_now_ms() >= poll_end) break;
            if (radio_ram_read(MRS_BOX, ctrl, sizeof ctrl, deadline_ms, stop) != 0) { poll_err = 1; break; }
            if (mrs_is_final(ctrl, MRS_ID)) { done = 1; break; }
            usleep(200);
        }
        t_done = mrs_now_us();
    }

    counters_ok = radio_ram_read(MRS_TICK_ADDR, tick_boots1, sizeof tick_boots1, deadline_ms, stop) == 0;
    const uint32_t tick_delta = tick_boots1[0] - tick0;
    const uint32_t boots_delta = tick_boots1[1] - boots0;

    /* A cancellation or expired startup deadline must not suppress rollback.
     * Bound the cleanup independently. Never resume this exchange on failure. */
    const int64_t cleanup_end = mrs_now_ms() + 200;
    int cleanup_ok = 1;
    pair[0] = MRS_TRIG_ADDR; pair[1] = 0u;
    if (radio_ram_write_words(pair, 1u, cleanup_end, NULL) != 0) cleanup_ok = 0;
    pair[0] = MRS_BL_ADDR; pair[1] = MRS_BL_ORIG;
    if (radio_ram_write_words(pair, 1u, cleanup_end, NULL) != 0) cleanup_ok = 0;
    for (unsigned i = 0u; i < N3_DSP_TRAMP_WORDS; i++) {
        tw[i * 2u] = MRS_TRAMP_ADDR + 4u * i;
        tw[i * 2u + 1u] = 0u;
    }
    if (radio_ram_write_words(tw, N3_DSP_TRAMP_WORDS, cleanup_end, NULL) != 0) cleanup_ok = 0;
    uint32_t bl_after = 0u, trig_after = 0xffu, tramp_after[N3_DSP_TRAMP_WORDS];
    int rb_ok = radio_ram_read(MRS_BL_ADDR, &bl_after, 4u, cleanup_end, NULL) == 0 &&
                radio_ram_read(MRS_TRIG_ADDR, &trig_after, 4u, cleanup_end, NULL) == 0 &&
                radio_ram_read(MRS_TRAMP_ADDR, tramp_after, sizeof tramp_after, cleanup_end, NULL) == 0;
    int tramp_after_zero = 1;
    for (unsigned i = 0u; i < N3_DSP_TRAMP_WORDS && rb_ok; i++) if (tramp_after[i] != 0u) tramp_after_zero = 0;
    if (bl_after != MRS_BL_ORIG || trig_after != 0u || !tramp_after_zero) rb_ok = 0;
    fprintf(stderr, "mrs: cleanup bl=0x%08x trigger=0x%08x tramp_zero=%d ok=%d\n",
            bl_after, trig_after, tramp_after_zero, cleanup_ok && rb_ok);

    unsigned mismatches = 0u;
    uint32_t first_bad_byte = 0u;
    int out_ok = 0;
    if (done) {
        out_ok = radio_ram_read(N3_RESULT, output, MRS_OUTPUT, deadline_ms, stop) == 0;
        if (out_ok) mismatches = mrs_output_mismatches(input, output, &first_bad_byte, wide);
    }
    const uint64_t elapsed_us = t_done >= t_trig ? t_done - t_trig : 0u;
    fprintf(stderr, "mrs: done=%d elapsed_us=%llu tick_delta=%u boots_delta=%u counters_ok=%d poll_err=%d\n",
            done, (unsigned long long)elapsed_us, tick_delta, boots_delta, counters_ok, poll_err);
    char comparison[48] = "all_match=1";
    if (!out_ok) snprintf(comparison, sizeof comparison, "unread=1 all_match=0");
    else if (mismatches) snprintf(comparison, sizeof comparison, "first_byte=%u all_match=0", first_bad_byte);
    fprintf(stderr, "mrs: output bytes=%u mismatches=%u %s total_ms=%lld\n",
            out_ok ? (unsigned)MRS_OUTPUT : 0u, mismatches, comparison, (long long)(mrs_now_ms() - t_start));

    if (!mrs_stop(stop) && done && counters_ok && tick_delta >= 1u && boots_delta == 1u &&
        out_ok && mismatches == 0u && cleanup_ok && rb_ok && mrs_now_ms() < deadline_ms)
        rc = 0;
    else if (!mrs_stop(stop) && done && counters_ok && tick_delta >= 1u &&
             boots_delta == 1u && cleanup_ok && rb_ok && out_ok && mismatches &&
             mrs_now_ms() < deadline_ms) {
        if (mrs_kat_stop(deadline_ms, stop)) rc = MRS_INACTIVE;
        fprintf(stderr, "mrs: startup comparison failed, stopped=%d\n", rc == MRS_INACTIVE);
    }

out:
    radio_ram_close();
    return rc;
}

int mrs_prepare(int wide, const volatile int *stop)
{
    const int64_t deadline = mrs_now_ms() + 1500;
    uint32_t generation;
    uint8_t input[MRS_INPUT];
    if (mrs_stop(stop) || getrandom(&generation, sizeof generation, GRND_NONBLOCK) != sizeof generation ||
        !mrs_input(generation, input, sizeof input)) return MRS_INACTIVE;
    const int result = exchange(input, wide, deadline, stop);
    if (result != MRS_READY) return result;
    if (radio_ram_open()) return MRS_UNCERTAIN;
    uint32_t arm[] = {MRS_INFO, wide ? MRS_ARM_WIDE : MRS_ID};
    uint32_t readback;
    int rc = radio_ram_write_words(arm, 1, deadline, stop) ||
             radio_ram_read(MRS_INFO, &readback, sizeof readback, deadline, stop) ||
             readback != arm[1];
    radio_ram_close();
    return rc ? MRS_UNCERTAIN : MRS_READY;
}

int mrs_shutdown(int unused)
{
    /* Teardown has its own short budget even if SIGTERM interrupted startup. */
    const int64_t deadline = mrs_now_ms() + 350;
    if (radio_ram_open()) return 0;
    const int ok = mrs_stop_proof(unused, deadline);
    radio_ram_close();
    return ok;
}

#else
int mrs_prepare(int wide, const volatile int *stop) {
    (void)wide; (void)stop;
    return MRS_INACTIVE;
}
int mrs_shutdown(int unused) { (void)unused; return 0; }
#endif
