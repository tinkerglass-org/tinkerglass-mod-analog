// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <stdint.h>
#include <string.h>
#include <unistd.h>
#include "../hook/mrs_shared.h"

static int reads, writes, corrupt, armed, fault, no_ack;
static uint32_t abi, seq, stopped;
static int disarms, fail_read;
static int64_t mrs_now_ms(void) { return 10; }

static int radio_ram_read(uint32_t addr, void *buf, unsigned size, int64_t end, const volatile int *stop)
{
    assert(end == 20 && (!stop || !*stop));
    if (fail_read) return -1;
    if (addr == MRS_INFO) {
        mrs_info info = {.abi = abi, .arm = armed, .fault = fault, .seq = seq, .stopped = stopped};
        assert(size == sizeof info);
        memcpy(buf, &info, size);
    } else {
        uint32_t line[] = {0, (uint32_t)-6, MRS_ID, 1, 1, 3, 0, 0};
        assert(addr == MRS_BOX && size == sizeof line);
        if (seq) {
            line[1] = (uint32_t)-8;
            line[2] = 0;
            line[3] = line[4] = seq;
            line[5] = 4;
        }
        ++reads;
        if (reads == 2 && corrupt >= 0) line[corrupt]++;
        if (writes == 2) {
            line[2] = 0;
            line[3] = line[4] = 2;
            line[5] = 4;
            if (no_ack) line[4] = 1;
        }
        memcpy(buf, line, size);
    }
    return 0;
}

static int radio_ram_write_words(const uint32_t *words, unsigned n, int64_t end, const volatile int *stop)
{
    assert(end == 20 && (!stop || !*stop) && n == 1);
    if (words[0] == MRS_INFO) {
        assert(!words[1] && armed && !seq);
        armed = 0;
        ++disarms;
        return 0;
    }
    assert(reads == 2);
    assert(words[0] == MRS_BOX + (writes ? 0 : 12) && words[1] == 2);
    ++writes;
    return 0;
}

#include "../view/mrs_kat_stop.h"

int main(void)
{
    int stop = 0;
    assert(!mrs_kat_stop(20, &stop) && !reads && !writes);
    abi = MRS_ABI;
    for (corrupt=7; corrupt>=0; --corrupt) {
        reads = 0;
        assert(!mrs_kat_stop(20, &stop) && !writes);
    }
    armed = 1;
    assert(!mrs_kat_stop(20, &stop) && !writes);
    armed = 0;
    fault = 1;
    assert(!mrs_kat_stop(20, &stop) && !writes);
    fault = 0;
    for (no_ack=0; no_ack<=1; ++no_ack) {
        reads = writes = 0;
        assert(mrs_kat_stop(20, &stop) == !no_ack && writes == 2);
    }
    reads = writes = no_ack = 0;
    armed = MRS_ARM_WIDE;
    assert(!mrs_stop_proof(0, 20) && !writes && !disarms);
    assert(mrs_stop_proof(1, 20) && disarms == 1 && writes == 2);
    reads = writes = 0;
    seq = 123;
    assert(!mrs_stop_proof(0, 20)); /* CP did not see STOP */
    stopped = 1;
    fail_read = 1;
    assert(!mrs_stop_proof(0, 20));
    fail_read = 0;
    for (corrupt = 7; corrupt >= 0; --corrupt) {
        reads = 0;
        assert(!mrs_stop_proof(0, 20));
    }
    reads = 0;
    assert(mrs_stop_proof(0, 20) && reads == 2 && !writes && disarms == 1);
    fault = MRC_DEADLINE;
    assert(mrs_stop_proof(0, 20));
    fault = MRC_JOB_FAILED;
    assert(!mrs_stop_proof(0, 20));
    fault = 0;
    abi++;
    assert(!mrs_stop_proof(0, 20));
    return 0;
}
