// SPDX-License-Identifier: AGPL-3.0-or-later
/*
 * AP-side client for the N3 CP offload control block (Goggles N3, fw 01.00.0900; ABI from
 * analog-n3/OpenN3Display, see cp_offload_n3.h and cp_hook_n3.c). Kept self-contained so the AP
 * hook can use it next to the G3 cp_ctrl_t without type clashes; the host test checks its
 * offsets against cp_offload_n3.h's cp_ctrl_t.
 */
#ifndef ANALOG_N3CP_AP_H
#define ANALOG_N3CP_AP_H

#include <stdint.h>

#define N3CP_CMD_JOB     46u
#define N3CP_CMD_STATUS  47u
#define N3CP_REQ_MAGIC   0x494a444fu
#define N3CP_CTRL_MAGIC  0x31485043u  /* "CPH1" */
#define N3CP_READY_MAGIC 0x59445243u  /* "CRDY" */
#define N3CP_MAX_SEG     40u
#define N3CP_OP_DEMOD_15M 2u
#define N3CP_FLG_DUAL_MRC (1u << 0)
#define N3CP_FLG_DUP2     (1u << 1)
#define N3CP_FLG_CLICK_BLANK (1u << 4)
#define N3CP_FLG_SEED_DC  (1u << 6)

typedef struct {
    volatile uint32_t cp_ready, cp_heartbeat, cp_cpuid, cp_ccr, cp_cacr, cp_cpacr, cp_systick_load;
    volatile uint32_t done_seq, last_cycles, out_nbytes, out_mean_abs, out_mrc_diag;
    volatile uint32_t bench[8];
    volatile uint32_t magic, req_seq, op, flags, src_addr, dst_addr, n_samps;
    volatile uint32_t ring_base, ring_len, param0, param1, active_hint;
    volatile uint32_t n_seg, seg_ma;
    volatile uint32_t seg[N3CP_MAX_SEG][3];
} n3cp_ctrl_t;

_Static_assert(sizeof(n3cp_ctrl_t) <= 0x1000, "n3cp_ctrl_t exceeds its 4 KiB page");

static inline int n3cp_ap_ready(const volatile n3cp_ctrl_t *c) { return c->cp_ready == N3CP_READY_MAGIC; }
static inline void n3cp_ap_arm(volatile n3cp_ctrl_t *c) { c->magic = N3CP_CTRL_MAGIC; c->active_hint = 1u; }
static inline void n3cp_ap_idle(volatile n3cp_ctrl_t *c) { c->active_hint = 0u; }

static inline void n3cp_ap_set_seg(volatile n3cp_ctrl_t *c, uint32_t i, uint32_t n_samps, uint32_t dc_a, uint32_t dc_b)
{
    if (i < N3CP_MAX_SEG) { c->seg[i][0] = n_samps; c->seg[i][1] = dc_a; c->seg[i][2] = dc_b; }
}

/** Queue a CP job: sets its fields and bumps req_seq (returns the new sequence number). */
static inline uint32_t n3cp_ap_submit(volatile n3cp_ctrl_t *c, uint32_t op, uint32_t flags,
                                      uint32_t src, uint32_t dst, uint32_t n_samps, uint32_t n_seg, uint32_t seg_ma)
{
    c->op = op;
    c->flags = flags;
    c->src_addr = src;
    c->dst_addr = dst;
    c->n_samps = n_samps;
    c->n_seg = n_seg;
    c->seg_ma = n_seg ? seg_ma : 0u;
#ifdef N3CP_HOST_TEST
    __atomic_thread_fence(__ATOMIC_SEQ_CST); /* host fixture has no device memory */
#else
    __asm__ volatile("dsb sy\n\t" ::: "memory");   /* fields visible before the CP sees req_seq */
#endif
    const uint32_t seq = c->req_seq + 1u;
    c->req_seq = seq;
    return seq;
}

static inline int n3cp_ap_done(const volatile n3cp_ctrl_t *c, uint32_t seq) { return c->done_seq == seq; }
static inline void n3cp_ap_barrier(void) { __asm__ volatile("dmb sy\n\t" ::: "memory"); }

#endif /* ANALOG_N3CP_AP_H */
