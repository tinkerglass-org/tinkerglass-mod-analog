# SPDX-License-Identifier: AGPL-3.0-or-later
"""MRS1 only. Adapt the pinned FE27 transpose and complex sums (THIRD-PARTY.md).
The alternate 16-byte row stride produces even and odd lanes directly.
"""
from native import N3_SIM as MEM, ca, emit_clamp_pack, emit_idle_check, emit_wait

RING = 0x732f0000
RING_END = 0x733a4000
BLOCK = 2016 * 8


def transfer(a, ext, local, control):
    # None selects the checked ring address already in r3.
    if ext is not None:
        a.mov32_r(ext, 3)
    a.mov32_r(local, 4)
    a.mov32_r(control, 5)
    a.call_label("ddma")
    a.nop(2)


def emit_transfer(a):
    a.label("ddma")
    begin_transfer(a)
    emit_wait(a, "pending")
    a.ret()
    a.nop(2)


def begin_transfer(a):
    emit_idle_check(a, 0x24)
    for src, reg in enumerate((0x1c, 0x20, 0x24), 3):
        a.mov12_r(reg, 1)
        a.nop(2)
        a.cpm_out(src, 1)


def emit_source(a, staged, mem=MEM):
    # The KAT always uses the immutable staging span. Live commands
    # carry a relative byte offset, never an absolute address.
    wide = mem != MEM
    size = BLOCK * (2 if wide else 1)
    a.mov32_r(mem.control + 12, 0)
    a.mov32_r(mem.control + 24, 1)
    a.mov32_r(staged, 3)
    a.mov32_d(0xfff0003f, 5)  # exclude high bits before signed limit check
    a.mov32_d(RING_END - RING - size, 7)
    a.mov32_d(RING, 8)
    a.ldw(0, 0)
    a.ldw(1, 2)
    a.nop(5)
    a.cmp_eq_imm4(0, 1)
    a.mov_a_to_a(3, 2)
    a.nop(2)
    a.br("kat20" if wide else "input", cc="pr0")
    a.nop(2)
    a.band(5, 3)
    a.sub(7, 2, 7)
    a.add(8, 2, 8)
    a.nop(5)
    a.mov_d_to_r(10, 7)
    a.cmp_eq_zero(3, pr=0)
    a.mov_d_to_r(3, 8)
    a.nop(2)
    a.tsts_bit(2, 31, "prs0")
    a.nop(2)
    a.br("fault", cc="prs0")
    a.nop(2)
    a.br("input", cc="pr0")
    a.nop(2)
    a.br("fault")
    a.nop(2)
    if wide:
        # Two reads from the same immutable 16,128-byte generation fixture.
        # The live transfer is always one bounded 32,256-byte ring read.
        a.label("kat20")
        transfer(a, staged, mem.raw, 0x1c000000 | BLOCK)
        transfer(a, staged, mem.raw+BLOCK, 0x1c000000 | BLOCK)
        a.br("input_ready")
        a.nop(2)
    a.label("input")
    transfer(a, None, mem.raw, 0x1c000000 | size)
    a.label("input_ready")


def average_rows(a, masks):
    # The first transpose gave us 14/15. Extract the adjacent records
    # before reusing the source lanes. Two boot vectors mask byte carries.
    a.vtransdw(0, 1, 2, 3, 2, 8, 9, 0)
    a.vtransdw(4, 5, 6, 7, 2, 8, 9, 1)
    a.mov32_r(masks, 3)
    a.vmovi(-1, 2)
    a.nop(3)
    for k in range(2):
        a.vxor(14+k, 8+k, k)
        a.vand(14+k, 8+k, 2+k)
    for k in range(2):
        a.vlddw(3, 6+k, mode="s0")
        a.vshift(k, 2, 4+k, logical=True)
    # Signed floor average = ((x & y) + ((x ^ y) >> 1)) ^ sign_difference.
    a.nop(3)
    for k in range(2):
        a.vand(k, 6, k)
        a.vand(4+k, 7, 4+k)
    a.nop(2)
    for k in range(2):
        a.vadd32(4+k, 2+k, 4+k)
    a.nop(2)
    for k in range(2):
        a.vxor(4+k, k, 14+k)
    a.vmovi(8, 1)


def emit_fused(a, vec, mem=MEM):
    wide = mem != MEM
    scale = 2 if wide else 1
    a.label("fused")
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.vmova_a0_vc0()
    a.vmovi(16, 3)
    a.mov32_r(64, "s0")
    a.mov32_r(16*scale, "s1")
    a.mov32_r(144*scale, "s2")  # 7*16 + 144 = 32 samples
    a.mov32_r(mem.output, 2)
    for ptr, off in ((0, 0), (1, 128), (4, 8), (5, 136)):
        a.mov32_r(mem.raw + off*scale, ptr)
    a.mov32_d(BLOCK // 256 - 1, 3)
    a.nop(6)
    a.mov_lci0(3)
    a.nop(3)
    a.bkrep("pack_end")
    a.mov32_r(vec, 7)
    a.vmovi(8, 1)
    # vtransdw selects two adjacent antenna words from each row.
    # The final row reads 24 extra bytes inside the DMEM guard.
    for odd in range(2):
        r = 4 * odd
        for k in range(8):
            mode = "s2" if k == 7 else "s1"
            a.pkt(ca.enc_vlddw(r, k, mode=mode, unit=0, vu=0),
                  ca.enc_vlddw(r+1, k, mode=mode, unit=1, vu=1))
        if not wide and not odd:
            for v in (8, 9, 10, 11, 12, 13):
                a.vlddw(7, v, mode="s0")
        else:
            a.nop(4)
        a.vtransdw(0, 1, 2, 3, 0, 14, 15, 0)
        a.vtransdw(4, 5, 6, 7, 0, 14, 15, 1)
        if wide:
            average_rows(a, mem.control+64)
            # 8/9 were scratch. Preserve the even sum in 12 on the odd pass.
            a.mov32_r(vec, 7)
            a.nop(3)
            for v in range(8, 12 if odd else 14):
                a.vlddw(7, v, mode="s0")
            if odd:
                a.mov32_r(vec+6*64, 7)
        a.nop(3)
        a.vshiftw(14, 1, 0)
        a.vand(14, 13, 1)
        a.vshiftw(15, 1, 2)
        a.vand(15, 13, 3)
        a.nop(2)
        for k in range(8):
            a.vmpyxp_conj(k % 4, 8 + ((k % 4) ^ (k // 4)), (k + 4) % 8)
        a.nop(3)
        a.vsub16(4, 5, 4)
        a.vsub16(6, 7, 6)
        a.vadd16(0, 1, 0)
        a.vadd16(2, 3, 2)
        if odd:
            # vo0 now holds the even sums. Reload the low-half mask.
            a.mov32_r(vec + 4*64, 6)
        a.nop(1)
        a.vadd16(4, 6, 4)
        a.vadd16(0, 2, 0)
        if odd:
            a.vlddw(6, 5, mode="s0")
            a.vmovi(-15, 1)
            a.vmovi(-8, 2)
        a.nop(2)
        a.vshift(0, 3, 0, logical=True)
        a.vand(4, 5 if odd else 12, 4)
        if odd:
            for v in (8, 9, 10, 11, 14, 15):
                a.vlddw(7, v, mode="s0")
        else:
            a.nop(3)
        a.vadd16(4, 0, 12 + odd)
    a.nop(3)
    emit_clamp_pack(a)
