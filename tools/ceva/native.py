# SPDX-License-Identifier: AGPL-3.0-or-later
"""Pinned OpenOFDM assembler and bounded transfers for the N3 worker."""
from dataclasses import dataclass
import hashlib
import os
from pathlib import Path
import sys

PIN = "4790ad2bd8a533cefb4eb6c18c078f6cf300b849"
DSP = Path(os.getenv("OPENOFDM", Path(__file__).resolve().parents[3] / "ceva-openofdm")) / "dsp"
for name, expected in {
    "dsp_container": "0117b87901c2588ea19feb284423618eb96b8622fafecf45d3cc36ccb31b47e8",
    "dsp_kernels": "0c64fa4a73769861d757e9d16b406cff7611ea4f894c8e156ca9379ba72534f7",
    "ceva_asm": "be3cf183a7441eacc7d294937b67766c3d77266698aac78b95b45839497ec744",
    "ceva_sim": "553294f11bfec0ed770c15904479abb6e59abbfb5715f5b832c59785dbc29507",
    "fe27_model": "a4796890fd1132347336d30850bcd740c166ec9a666f9132cd4a9870b79db445",
    "fe27_kernels": "426f178b7643ccad5a6bf9d684ffe6469896e1b6454a8c89570aecaa5408c6dc",
}.items():
    path = DSP / (name + ".py")
    if not path.is_file() or hashlib.sha256(path.read_bytes().replace(b"\r\n", b"\n")).hexdigest() != expected:
        raise ImportError(f"Expected {path} from OpenOFDM {PIN}. See README.md for OPENOFDM.")

sys.path.insert(0, str(DSP.resolve()))
import ceva_asm as ca
import ceva_sim as cs
import fe27_kernels as fe

DMA_POLLS = 4096


@dataclass(frozen=True)
class SimMap:
    origin: int
    entry: int
    raw: int
    sums: int
    output: int
    control: int

# Standalone simulation with the reference loader's entry convention.
# No concurrent OFDM dispatcher or hardware external buffers.
N3_SIM = SimMap(0x2C0, 0x2D0, 0x20000, 0x24000, 0x26000, 0x27000)
# Dedicated wide image keeps the full raw block and speculative loads
# below 0x28000. No live sum buffer. The two images are mutually exclusive.
N3_WIDE = SimMap(0x2C0, 0x2D0, 0x20000, 0x28000, 0x29000, 0x28000)
STREAM_INPUT, STREAM_OUTPUT = 0x733b8000, 0x733b5000


def emit_clamp_pack(a):
    """Pack even and odd sums in vo0 and vo1, returning after bkrep."""
    a.vadd16(12, 8, 0)
    a.vadd16(13, 8, 1)
    a.nop(2)
    a.vshiftw(0, 0, 0)
    a.vshiftw(1, 0, 1)
    a.nop(2)
    # Clamp each halfword y. (y - 128) & (-129 - y) has its sign bit set
    # exactly in range. Outside, select (sign ^ 127), i.e. -128 or +127.
    for j in (0, 1):
        a.vadd16(j, 9, 2 + j)
        a.vsub16(10, j, 4 + j)
        a.vshiftw(j, 1, 6 + j)
    for j in (0, 1):
        a.vand(2 + j, 4 + j, 2 + j)
        a.vxor(6 + j, 11, 6 + j)
    for j in (0, 1):
        a.vshiftw(2 + j, 1, 2 + j)
        a.vxor(6 + j, j, j)
    # Interleave both streams, leaving four packets from producer to reader.
    for op, sources in ((a.vand, (2, 3)), (a.vxor, (6, 7)), (a.vand, (14, 14))):
        for j in (0, 1):
            op(j, sources[j], j)
        a.nop(2)
    for j in (0, 1):
        a.vshift(j, 2, 2 + j, logical=True)
    a.nop(2)
    for j in (0, 1):
        a.vxor(j, 2 + j, j)
    a.nop(2)
    a.vand(0, 15, 0)
    a.vshift(1, 3, 1, logical=True)
    a.nop(3)
    a.vxor(0, 1, 0)
    a.nop(2)
    a.label("pack_end")
    a.vstdw(0, 2, mode="s0")
    a.nop(2)
    a.ret()
    a.nop(2)


def emit_idle_check(a, command):
    a.mov12_r(command, "r1")
    a.nop(2)
    a.cpm_in(1, "g1")
    a.nop(6)
    a.tsts_bit(1, 29, "prs0")
    a.nop(2)
    a.br("fault", cc="prs0")
    a.nop(2)


def emit_dma(a, label, ext, local, control, *, pmem=False):
    """Specialize OpenOFDM's fixed-span DMA sequences with a finite busy wait."""
    command = 0x10 if pmem else 0x24
    emit_idle_check(a, command)
    for reg, value in ((command - 8, ext), (command - 4, local), (command, control)):
        a.mov32_r(value, "g1")
        a.mov12_r(reg, "r1")
        a.nop(2)
        a.cpm_out("g1", 1)
    emit_wait(a, label)


def emit_wait(a, label):
    a.mov32_d(DMA_POLLS, 4)
    a.nop(12)
    a.label(label)
    a.cpm_in(1, "g1")
    a.sub_imm(4, 1, 4)
    a.nop(5)
    a.cmp_eq_zero(4, pr=0)
    a.tsts_bit(1, 29, "prs0")
    a.nop(2)
    a.br("fault", cc="pr0")
    a.nop(2)
    a.br(label, cc="prs0")
    a.nop(2)
