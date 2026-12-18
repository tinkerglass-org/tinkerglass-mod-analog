// SPDX-License-Identifier: AGPL-3.0-or-later
#include "../hook/cp_offload_n3.h"
#include "../hook/cp_n3_dc.h"
#define N3CP_HOST_TEST 1
#include "../hook/n3cp_ap.h"
#include "../view/n3cp.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); } } while (0)

static void fill_circle(uint32_t *buf, uint32_t n, uint32_t stride, double oi, double oq, double r, double start, double span)
{
    for (uint32_t k = 0; k < n; k++) {
        const double a = start + span * (double)k / (double)n;
        const int32_t vi = (int32_t)lrint(oi + r * cos(a));
        const int32_t vq = (int32_t)lrint(oq + r * sin(a));
        buf[k * stride] = ((uint32_t)(uint16_t)(int16_t)vi) | ((uint32_t)(uint16_t)(int16_t)vq << 16);
        for (uint32_t s = 1; s < stride; s++) buf[k * stride + s] = 0;
    }
}

int main(void)
{
    /* Negative full-scale I and a negative half-sample Q midpoint. */
    const uint32_t negative[] = { 0xfffe8000u, 0xffff8000u };
    int32_t i = 0, q = 0;
    uint32_t level = 0;
    CHECK(n3cp_update_dc(negative, 1, 2, &i, &q, &level, 1) == 0xffff8000u);
    CHECK(i == -32768 * 1024 && q == -1536);

    static uint32_t buf[1024 * 2];
    int32_t dci = 0, dcq = 0;
    uint32_t ma = 0;
    // cold seed on a full circle around (40, -25), radius 600, stride 2
    fill_circle(buf, 512, 2, 40, -25, 600, 0, 6.283185307179586);
    uint32_t packed = n3cp_update_dc(buf, 2, 512, &dci, &dcq, &ma, 1);
    const int32_t hi = (int16_t)(packed & 0xffffu), hq = (int16_t)(packed >> 16);
    CHECK(hi >= 35 && hi <= 45);
    CHECK(hq >= -30 && hq <= -20);
    CHECK(ma >= 300 && ma <= 460);
    CHECK((dci >> 10) == hi && (dcq >> 10) == hq);

    // full circle around (200, 100): warm update moves 1/16 of the way
    const int32_t dci0 = dci;
    fill_circle(buf, 512, 2, 200, 100, 600, 0, 6.283185307179586);
    n3cp_update_dc(buf, 2, 512, &dci, &dcq, &ma, 0);
    CHECK(dci > dci0); // moved
    CHECK((dci >> 10) > hi && (dci >> 10) < 200);
    CHECK((dcq >> 10) > hq && (dcq >> 10) < 100);

    // short arc (span 20 deg): warm update leaves DC where it was
    const int32_t dci1 = dci, dcq1 = dcq;
    fill_circle(buf, 512, 2, 200, 100, 600, 0, 0.35);
    n3cp_update_dc(buf, 2, 512, &dci, &dcq, &ma, 0);
    CHECK(dci == dci1 && dcq == dcq1);

    // ABI constants and control block layout
    CHECK(CP_CTRL_MAGIC == 0x31485043u && CP_READY_MAGIC == 0x59445243u);
    CHECK(CP_OP_NOP == 0u && CP_OP_BENCH == 1u && CP_OP_DEMOD_15M == 2u && CP_OP_DEMOD_7M_BW == 3u && CP_OP_RESET_STATE == 4u);
    CHECK(CP_FLG_DUAL_MRC == (1u << 0) && CP_FLG_DUP2 == (1u << 1) && CP_FLG_SEED_DC == (1u << 6));
    CHECK(offsetof(cp_ctrl_t, cp_ready) == 0x00 && offsetof(cp_ctrl_t, done_seq) == 0x1c);
    CHECK(offsetof(cp_ctrl_t, magic) == 0x50 && offsetof(cp_ctrl_t, req_seq) == 0x54 && offsetof(cp_ctrl_t, op) == 0x58);
    CHECK(offsetof(cp_ctrl_t, src_addr) == 0x60 && offsetof(cp_ctrl_t, dst_addr) == 0x64 && offsetof(cp_ctrl_t, n_samps) == 0x68);
    CHECK(offsetof(cp_ctrl_t, active_hint) == 0x7c && offsetof(cp_ctrl_t, n_seg) == 0x80 && offsetof(cp_ctrl_t, seg) == 0x88);
    CHECK(sizeof(cp_ctrl_t) <= 0x1000);

    // AP-side N3 CP control block client: mirror struct offsets match the CP ABI header
    CHECK(sizeof(n3cp_ctrl_t) == sizeof(cp_ctrl_t));
    CHECK(offsetof(n3cp_ctrl_t, cp_ready) == offsetof(cp_ctrl_t, cp_ready));
    CHECK(offsetof(n3cp_ctrl_t, done_seq) == offsetof(cp_ctrl_t, done_seq));
    CHECK(offsetof(n3cp_ctrl_t, magic) == offsetof(cp_ctrl_t, magic));
    CHECK(offsetof(n3cp_ctrl_t, req_seq) == offsetof(cp_ctrl_t, req_seq));
    CHECK(offsetof(n3cp_ctrl_t, n_samps) == offsetof(cp_ctrl_t, n_samps));
    CHECK(offsetof(n3cp_ctrl_t, active_hint) == offsetof(cp_ctrl_t, active_hint));
    CHECK(offsetof(n3cp_ctrl_t, n_seg) == offsetof(cp_ctrl_t, n_seg));
    CHECK(offsetof(n3cp_ctrl_t, seg) == offsetof(cp_ctrl_t, seg));
    static n3cp_ctrl_t ctl;
    CHECK(!n3cp_ap_ready(&ctl));
    ctl.cp_ready = N3CP_READY_MAGIC;
    CHECK(n3cp_ap_ready(&ctl));
    n3cp_ap_arm(&ctl);
    CHECK(ctl.magic == N3CP_CTRL_MAGIC && ctl.active_hint == 1u);
    const uint32_t seq = n3cp_ap_submit(&ctl, CP_OP_DEMOD_15M, CP_FLG_DUAL_MRC | CP_FLG_CLICK_BLANK, 0x732a0000u, 0x611e8000u, 4096u, 0u, 0u);
    CHECK(seq == 1u && ctl.req_seq == 1u && ctl.op == CP_OP_DEMOD_15M && ctl.flags == 0x11u);
    CHECK(ctl.src_addr == 0x732a0000u && ctl.dst_addr == 0x611e8000u && ctl.n_samps == 4096u && ctl.n_seg == 0u);
    CHECK(!n3cp_ap_done(&ctl, seq));
    ctl.done_seq = seq;
    CHECK(n3cp_ap_done(&ctl, seq));
    n3cp_ap_set_seg(&ctl, 0, 512u, 0x12345678u, 0x9abcdef0u);
    CHECK(ctl.seg[0][0] == 512u && ctl.seg[0][1] == 0x12345678u && ctl.seg[0][2] == 0x9abcdef0u);
    n3cp_ap_idle(&ctl);
    CHECK(ctl.active_hint == 0u);

    // view-side job request/response packets
    uint8_t req[28];
    CHECK(n3cp_build_job(req, CP_OP_DEMOD_15M, 0x11u, 0x732a0000u, 0x611e8000u, 4096u) == 28u);
    CHECK(req[0] == 0x4fu && req[1] == 0x44 && req[2] == 0x4au && req[3] == 0x49); // ODJI magic LE
    const uint32_t *rw = (const uint32_t *)(const void *)req;
    CHECK(rw[1] == N3CP_CMD_JOB && rw[2] == CP_OP_DEMOD_15M && rw[3] == 0x11u && rw[4] == 0x732a0000u && rw[5] == 0x611e8000u && rw[6] == 4096u);
    uint8_t rsp[16 + 32];
    const n3cp_rsp_t h = { N3CP_REQ_MAGIC, N3CP_CMD_JOB, 0u, 32u };
    memcpy(rsp, &h, sizeof h);
    const uint32_t words[8] = { 1u, 2048u, 600u, 0x02580258u, 12345u, 0u, 13000u, 0x544e5633u };
    memcpy(rsp + sizeof h, words, sizeof words);
    n3cp_job_res_t jr;
    CHECK(n3cp_parse_job_rsp(rsp, sizeof rsp, &jr) == 0);
    CHECK(jr.done_seq == 1u && jr.out_nbytes == 2048u && jr.out_mean_abs == 600u && jr.last_cycles == 12345u && jr.tag == 0x544e5633u);
    rsp[8] = 1; // status low byte -> failure
    CHECK(n3cp_parse_job_rsp(rsp, sizeof rsp, &jr) != 0);
    CHECK(n3cp_parse_job_rsp(rsp, 16, &jr) != 0);

    if (fails) { printf("%d check(s) failed\n", fails); return 1; }
    printf("cp_n3: all checks passed\n");
    return 0;
}
