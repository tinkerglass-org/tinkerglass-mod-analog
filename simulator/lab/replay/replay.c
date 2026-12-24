// SPDX-License-Identifier: AGPL-3.0-or-later
/* Local recording reader. See view/iq_pack.h for layout, view/view.c clean()
 * for the decoder input path and its file-mode offset measurement cadence. */
#include "replay.h"
#include "../../../view/iq_pack.h"
#include "../../../view/antenna.h"
#include "../../../view/iqlp.h"
#include "../../../view/pair.h"
#include "../../../view/mrc4.h"

#include <stdio.h>
#include <string.h>
#include <sys/stat.h>

/* The RF simulator has its own offset tracker. offset_forget() alone leaves
 * the block counters running, which makes reopening a file nonrepeatable. */
#define offset_forget replay_offset_forget
#define offset_regain replay_offset_regain
#define offset_remove replay_offset_remove
#define offset_measure replay_offset_measure
#define offset_known replay_offset_known
#define offset_map replay_offset_map
#include "../../../view/offset.c"

enum { HEADER = 16, BLOCK = OFFSET_BLOCK };
_Static_assert(BLOCK <= IQLP_MAX, "low-pass buffer too short");
_Static_assert(HEADER == sizeof(struct iqp_frame_hdr), "IQP1 header changed");

static struct {
    FILE *fp;
    int padded, derived;
    char error[180];
    struct {
        unsigned long long packet;
        unsigned format;
        uint16_t seq;
        uint32_t pending;
        int have_samples;
    } read;
    uint8_t payload[IQP_FRAME_MAX], raw[BLOCK];
    uint8_t phase_lut[IQP_LUT_SIZE], iq44_lut[256];
    mrc4_t mrc;
    pair_t pair;
    iqlp_t lowpass;
    antenna_join_t join;
} file;

static uint32_t le16(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8;
}

static uint32_t le32(const uint8_t *p) {
    return le16(p) | le16(p + 2) << 16;
}

void replay_close(void) {
    if (file.fp)
        fclose(file.fp);
    file.fp = NULL;
}

const char *replay_error(void) {
    return file.error;
}

static int fail(const char *message) {
    snprintf(file.error, sizeof file.error, "IQP1 packet %llu: %s", file.read.packet, message);
    replay_close();
    return -1;
}

/* Ignore empty packets but carry their gaps exactly like clean(). A gap
 * reported by the receiver and an unaccounted missing packet are distinct. */
static int read_packet(uint32_t *lost, int *ant) {
    for (;;) {
        uint8_t h[HEADER];
        const size_t bytes = fread(h, 1, sizeof h, file.fp);
        if (ferror(file.fp))
            return fail("read failed");
        if (!bytes) {
            if (!file.read.have_samples)
                return fail("empty recording");
            if (file.read.pending)
                return fail("gap at EOF has no following samples");
            return 0;
        }
        ++file.read.packet;
        if (bytes != sizeof h)
            return fail("truncated header");
        if (le32(h) != IQP_MAGIC)
            return fail("expected IQP1 frame header");
        const uint16_t seq = (uint16_t)le16(h + 4);
        if (file.read.packet > 1 && seq != (uint16_t)(file.read.seq + 1))
            return fail("sequence discontinuity");
        file.read.seq = seq;
        const unsigned fmt = h[6] & IQP_FMT_MASK, n = le16(h + 8);
        if (file.derived && fmt != IQP_FMT_PHASE8)
            return fail("derived input requires PHASE8");
        if (h[6] & 0x40)
            return fail("reserved format bit set");
        if (file.read.format && file.read.format != fmt)
            return fail("format changed during capture");
        file.read.format = fmt;
        *ant = (int)IQP_FMT_ANT(h[6]);
        const uint32_t gap = le32(h + 12);
        if ((h[6] & IQP_FMT_PAUSE) && !gap)
            return fail("pause with no sample count");
        if (gap > UINT32_MAX - file.read.pending)
            return fail("gap counter overflow");
        file.read.pending += gap;
        if (fmt != IQP_FMT_PHASE8 && fmt != IQP_FMT_IQ44 && n > BLOCK)
            return fail("frame exceeds receiver block limit");
        unsigned body;
        switch (fmt) {
        case IQP_FMT_PHASE8:
        case IQP_FMT_IQ44:
            body = n;
            break;
        case IQP_FMT_PH8X2:
            body = IQP_PH8X2_PRELUDE + 2 * n;
            break;
        case IQP_FMT_IQ8X4:
            body = 8 * n;
            break;
        case IQP_FMT_IQ8_MRC4:
            body = IQP_IQ8_MRC4_PRELUDE + 2 * n;
            break;
        default:
            return fail("unsupported sample format");
        }
        if (file.padded) {
            if (fmt != IQP_FMT_IQ8_MRC4 || n != IQP_SMALL_N)
                return fail("expected a 4096-byte IQ8_MRC4 piece");
            body = IQP_SMALL_BYTES - HEADER;
        }
        if (body > sizeof file.payload)
            return fail("payload exceeds IQP1 limit");
        uint8_t *p = file.payload;
        if (fread(p, 1, body, file.fp) != body)
            return fail("truncated payload");
        if (file.padded && !le32(p + body - 4))
            return fail("incomplete CP piece");
        if (fmt == IQP_FMT_IQ8_MRC4 && IQP_IQ8_MRC4_UP(le32(p)) > 3)
            return fail("invalid IQ8_MRC4 scale");
        if (fmt == IQP_FMT_PH8X2 &&
            (p[0] > 3 || (p[2] & ~IQP_PH8X2_PAIR) || p[3] || ((p[2] & IQP_PH8X2_PAIR) && p[0] <= *ant)))
            return fail("invalid PH8X2 prelude");
        if (!n)
            continue;
        *lost = file.read.pending;
        file.read.pending = 0;
        file.read.have_samples = 1;
        return (int)n;
    }
}

static int open_file(const char *path, int bandwidth_mhz, int small_cp, int derived) {
    replay_close();
    memset(&file, 0, sizeof file);
    if (bandwidth_mhz != 10 && bandwidth_mhz != 20)
        return fail("bandwidth must be 10 or 20 MHz");
    if (small_cp != 0 && small_cp != 1)
        return fail("invalid CP mode");
    file.padded = small_cp;
    file.derived = derived;
    struct stat st;
    if (!path || stat(path, &st) || !S_ISREG(st.st_mode))
        return fail("expected a regular recording file");
    file.fp = fopen(path, "rb");
    if (!file.fp)
        return fail("cannot open recording");

    int n, ant;
    uint32_t lost;
    do {
        n = read_packet(&lost, &ant);
    } while (n > 0);
    if (n < 0)
        return -1;
    if (fseek(file.fp, 0, SEEK_SET))
        return fail("cannot rewind recording");
    memset(&file.read, 0, sizeof file.read);

    file.mrc.dc = bandwidth_mhz == 20 ? 3 : 2;
    iqp_build_phase_lut(file.phase_lut);
    iqp_build_iq44_lut(file.iq44_lut);
    memset(A, 0, sizeof A);
    g_now = 0;
    for (int i = 0; i < 4; ++i)
        offset_forget(i);
    return 0;
}

int replay_open_mode(const char *path, int bandwidth_mhz, int small_cp) {
    return open_file(path, bandwidth_mhz, small_cp, 0);
}

int replay_open(const char *path) {
    return open_file(path, 20, 0, 0);
}
int replay_open_derived(const char *path) {
    return open_file(path, 20, 0, 1);
}

/* The viewer's antenna_join needs two samples to estimate the phase step.
 * A singleton can use the previous corrected sample unless a gap intervened. */
static int join_packet(uint8_t *phase, int n, int ant, int unbroken) {
    antenna_join_t *j = &file.join;
    if (n > 1) {
        antenna_join(j, phase, n, ant, unbroken);
        return n;
    }
    if (unbroken && ant != j->ant)
        j->turn = (uint8_t)(j->last + j->step - phase[0]);
    phase[0] = (uint8_t)(phase[0] + j->turn);
    j->step = unbroken ? (uint8_t)(phase[0] - j->last) : 0;
    j->ant = ant;
    j->last = phase[0];
    return n;
}

int replay_next(uint8_t *phase, uint32_t *lost) {
    if (!file.fp)
        return file.error[0] ? -1 : fail("no file open");
    if (!phase || !lost)
        return fail("missing output buffer");
    *lost = 0;
    int ant;
    const int had_samples = file.read.have_samples;
    const int n = read_packet(lost, &ant);
    if (n <= 0)
        return n;
    const uint8_t *p = file.payload;
    if (file.derived) {
        memcpy(phase, p, (size_t)n);
        return n;
    }
    uint8_t *raw = file.raw;
    const int unbroken = !*lost && (n > 1 || had_samples);
    iqlp_t *lp = &file.lowpass;
    if (*lost)
        iqlp_reset(lp);
    switch (file.read.format) {
    case IQP_FMT_PHASE8:
    case IQP_FMT_IQ44:
        /* Old one-byte recordings may have up to 65,520 samples in a frame.
         * Preserve their timing and bound the offset solver's work per block. */
        for (int i = 0; i < n; i += BLOCK) {
            const int count = n - i > BLOCK ? BLOCK : n - i;
            if (file.read.format == IQP_FMT_PHASE8)
                memcpy(phase + i, p + i, (size_t)count);
            else
                for (int j = 0; j < count; ++j)
                    phase[i + j] = file.iq44_lut[p[i + j]];
            float dc[2];
            offset_remove(phase + i, count, ant, 1, dc);
        }
        return join_packet(phase, n, ant, unbroken);
    case IQP_FMT_PH8X2:
        pair_phase(&file.pair, p, n, ant, file.phase_lut, raw);
        break;
    case IQP_FMT_IQ8X4:
        mrc4_iq(&file.mrc, (const int8_t *)p, n, iqlp_i(lp), iqlp_q(lp));
        iqlp_phase(lp, n, file.phase_lut, raw);
        break;
    case IQP_FMT_IQ8_MRC4:
        iqlp_load8(lp, (const int8_t *)(p + IQP_IQ8_MRC4_PRELUDE), n, (int)IQP_IQ8_MRC4_UP(le32(p)));
        iqlp_phase(lp, n, file.phase_lut, raw);
        break;
    default:
        return fail("unsupported sample format");
    }
    /* With CP combining the settled estimator updates after mapping. All
     * other file formats estimate and apply the correction immediately. */
    float dc[2];
    const int defer = file.read.format == IQP_FMT_IQ8_MRC4 && offset_known(ant);
    if (!defer)
        offset_measure(raw, n, ant, 1, dc);
    offset_map(raw, phase, n, ant);
    if (defer)
        offset_measure(raw, n, ant, 1, dc);
    return join_packet(phase, n, ant, unbroken);
}
