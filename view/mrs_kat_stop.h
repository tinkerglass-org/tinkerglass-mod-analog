// SPDX-License-Identifier: AGPL-3.0-or-later
#include "mrc_engine.h"

/* Called only inside the current boot exchange after a fresh completed KAT
 * before a viewer takes ownership. Never use this to recover an earlier session. */
static int mrs_kat_stop(int64_t deadline, const volatile int *stop)
{
    const uint32_t done[8] = {0, (uint32_t)-6, MRS_ID, 1, 1, 3, 0, 0};
    const uint32_t ended[8] = {0, (uint32_t)-6, 0, 2, 2, 4, 0, 0};
    const uint32_t seq[] = {MRS_BOX+12, 2};
    const uint32_t cmd[] = {MRS_BOX, 2};
    uint32_t box[8];
    mrs_info info;
    /* No CP owner and two full, coherent replies. Leave ID, ACK, status
     * and output untouched. Only the worker can publish STOPPED. */
    if (radio_ram_read(MRS_INFO, &info, sizeof info, deadline, stop) ||
        !mrs_fresh(&info)) return 0;
    for (int i=0; i<2; ++i)
        if (radio_ram_read(MRS_BOX, box, sizeof box, deadline, stop) ||
            memcmp(box, done, sizeof box)) return 0;
    if (radio_ram_write_words(seq, 1, deadline, stop) ||
        radio_ram_write_words(cmd, 1, deadline, stop)) return 0;
    for (int i=0; i<100 && mrs_now_ms() < deadline; ++i) {
        if (radio_ram_read(MRS_BOX, box, sizeof box, deadline, stop)) return 0;
        if (!memcmp(box, ended, sizeof box)) return 1;
        usleep(200);
    }
    return 0;
}

/* The supervisor can cancel an armed startup before the viewer takes it.
 * Afterwards only CP may send STOP. Never send another command to a worker
 * whose final DMA status is unknown. */
static int mrs_stop_proof(int unused, int64_t deadline)
{
    mrs_info info;
    if (radio_ram_read(MRS_INFO, &info, sizeof info, deadline, NULL)) return 0;
    if (unused) {
        if (info.arm != MRS_ID && info.arm != MRS_ARM_WIDE) return 0;
        info.arm = 0;
        const uint32_t disarm[] = {MRS_INFO, 0};
        if (!mrs_fresh(&info) || radio_ram_write_words(disarm, 1, deadline, NULL)) return 0;
        return mrs_kat_stop(deadline, NULL);
    }
    if (info.abi != MRS_ABI || info.arm || info.stopped != 1 || info.seq < 2 || info.mismatches ||
        (info.fault && (info.fault != MRC_DEADLINE || info.seq < 3))) return 0;
    const uint32_t ended[] = {0, (uint32_t)-8, 0, info.seq, info.seq, 4, 0, 0};
    uint32_t box[8];
    for (int i = 0; i < 2; ++i)
        if (radio_ram_read(MRS_BOX, box, sizeof box, deadline, NULL) ||
            memcmp(box, ended, sizeof box)) return 0;
    return 1;
}
