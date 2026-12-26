// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef ANALOG_MRS_SHARED_H
#define ANALOG_MRS_SHARED_H
#include "cp_offload.h"
#include "n3_mrc_layout.h"
#define MRS_RING 0x732f0000u
#define MRS_CAPACITY (6u*122880u)
_Static_assert(MRS_RING+MRS_CAPACITY == N3_FRAME_END-65536u, "capture allocation");
#define MRS_BOX 0x733b6000u
#define MRS_ID 0x3153524du
#define MRS_ARM_WIDE 0x3253524du /* distinct one-use CP token, replies still use MRS1 */
#define MRS_INFO (CP_CTRL_ADDR + 0x600u)
#define MRS_ABI 0x3143504du  /* MPC1, distinct from the worker ID and CP-ready flag */
#define MRS_BUDGET 81900u  /* 624 MHz x 2016 / 15.36 MSPS */
typedef struct {
    uint32_t arm, abi, seq, fault, stopped, mismatches;
} mrs_info;
static inline int mrs_fresh(const mrs_info *i) {
    return i->abi == MRS_ABI && !i->arm && !i->seq && !i->fault && !i->stopped && !i->mismatches;
}
_Static_assert(CP_STREAM_ADDR + sizeof(cp_stream_t) <= MRS_INFO &&
               MRS_INFO + sizeof(mrs_info) <= CP_CTRL_ADDR + 4096, "CP ownership");
_Static_assert(N3_RESULT + N3_RESULT_BYTES <= MRS_BOX && MRS_BOX + 896 <= N3_BOOT, "MRS1 control");
static inline uint32_t mrs_pair(int a, int b) {
    return (uint16_t)a | ((uint32_t)(uint16_t)b << 16);
}
static inline void mrs_vectors(volatile uint32_t *v, const int8_t *w, const int32_t *b, unsigned up, unsigned count) {
    int rnd = 128 >> up;
    uint32_t lanes[12] = {
        mrs_pair(128*w[0],128*w[2]), mrs_pair(128*w[1],128*w[3]),
        mrs_pair(128*w[4],128*w[6]), mrs_pair(128*w[5],128*w[7]),
        0xffffu, 0xff00ff00u, mrs_pair(b[0]+rnd,b[1]+rnd),
        0xff80ff80u, 0xff7fff7fu, 0x007f007fu, 0x00ff00ffu, 0xffffu
    };
    for (unsigned i=0; i<count; ++i)
        for (unsigned j=0; j<16; ++j) *v++ = lanes[i];
}
#endif
