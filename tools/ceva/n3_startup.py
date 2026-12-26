# SPDX-License-Identifier: AGPL-3.0-or-later
"""Analog-only CEVA-XC images and fixed-span startup. No transport or device access."""
from dataclasses import dataclass

import local_worker as lw
from native import N3_SIM as MEM, N3_WIDE, ca, cs, emit_dma, emit_idle_check
from native import STREAM_INPUT as INPUT, STREAM_OUTPUT as OUTPUT
from dsp_container import pack_container, parse_container

# N3-DSP-MIGRATION section 7.5 gives this alternate N3 boot vector and
# stage. Cap both below FE27. The two images require separate sessions.
BOOT, STAGE, LIMIT = 0x733b7000, 0x733b7400, 0x733bc000
WIDE_MASKS = bytes([128])*64 + bytes([127])*64
SHARED, WIDE = "shared-stream", "shared-20"


def check(ok, reason):
    if not ok:
        raise ValueError(reason)


def reservation(kind, *, capture=(0x732f0000, 0x733a4000), frame=0x733a4000,
                frame_bytes=65536, fe_start=LIMIT):
    """Check *capacities*, not just current payload lengths. Ends are exclusive."""
    check(kind in (SHARED, WIDE), "unknown N3 image")
    regions = {"capture": capture, "frame": (frame, frame + frame_bytes),
               "boot": (BOOT, STAGE), "stage": (STAGE, INPUT)}
    regions["mailbox"] = (lw.BOX, lw.BOX + 896)
    regions.update(src=(INPUT, INPUT + lw.N * 8), dst=(OUTPUT, OUTPUT + lw.N * 2))
    cursor = 0x732c0000  # N3 R13 cache window. The OFDM AP frame is NOT allowed.
    for lo, hi in sorted(regions.values()):
        check(cursor <= lo < hi <= min(fe_start, LIMIT) and (lo | hi) % 64 == 0,
              "overlap, misalignment or out-of-bounds N3 allocation")
        cursor = hi
    check(capture == (0x732f0000, 0x733a4000) and frame == capture[1]
          and frame_bytes == 65536 and fe_start == LIMIT, "unexpected N3 memory contract")
    return regions


def _sections(kind):
    words, _ = lw.program(wide=kind == WIDE)
    params = WIDE_MASKS if kind == WIDE else lw.DESCRIPTOR.ljust(64, b"\0")
    return [(1, MEM.origin, ca.swizzle_128(words)), (2, N3_WIDE.control+64 if kind == WIDE else lw.PARAMS, params)]


def _transfers(data):
    """Only called on locally emitted sections. Never walk device-supplied headers."""
    items, end = parse_container(data)
    check(end + 32 == len(data), "unexpected trailing bytes")
    for s in items:
        src = STAGE + s.offset + 32
        check(s.size > 0 and not ((src | s.dst_addr | s.size) & 31), "bad DMA alignment")
        if s.sec_type == 1:
            check(s.index == 0 and s.dst_addr == MEM.origin < MEM.entry < MEM.origin + s.size
                  and s.dst_addr + s.size <= 0xd80, "wrong PMEM destination")
            yield 0x10, src, s.dst_addr, s.size
        else:
            check(0x20000 <= s.dst_addr < s.dst_addr + s.size <= 0x2c000, "bad DMEM span")
            yield 0x24, src, s.dst_addr, 0x1c000000 | s.size


@dataclass(frozen=True)
class Image:
    kind: str
    loader: bytes
    stage: bytes


def build(kind):
    """Specialize OpenOFDM build_clean_bootstrap to a *fixed* transfer list.

    Encode all spans in the loader. Even a corrupted header cannot redirect
    a transfer. Reject a busy engine and bound each post-submit wait.
    """
    ram = reservation(kind)
    data = pack_container(_sections(kind))
    check(STAGE + len(data) <= ram["stage"][1], "N3 stage too large")
    a = ca.CevaAsm(BOOT)
    a.nop(2)
    a.sp_init_dmem()
    a.vec_init()
    a.vlbf(1, "vps0")
    a.vlbf(3, "vmsn0")
    a.nop(2)
    # Even the initial PMEM transfer requires BOTH engines to be idle.
    emit_idle_check(a, 0x24)
    for i, (cmd, src, dst, ctl) in enumerate(_transfers(data)):
        emit_dma(a, f"copy{i}", src, dst, ctl, pmem=cmd == 0x10)
    a.emit(ca.enc_br_abs(MEM.entry, taken=True))
    a.nop(4)
    a.label("fault")
    a.halt()
    loader, words = a.finalize()
    check(BOOT + len(loader) <= STAGE and ca.unswizzle_128(loader) == words, "bad N3 loader")
    return Image(kind, loader, data)


class _Transfers(dict):
    """Validate each submitted DMA before copying bytes in the simulator."""

    def __init__(self, sim, expected, busy, stuck):
        super().__init__({0x10: 0, 0x24: 0})
        self.sim, self.expected = sim, list(expected)
        self.busy, self.stuck = busy, stuck
        self.pmem = None
        self.count = 0

    def get(self, reg, default=None):
        if reg == self.busy or (self.stuck == self.count and reg in (0x10, 0x24)):
            return 1 << 29
        return super().get(reg, default)

    def __setitem__(self, reg, value):
        check(reg in (8, 12, 16, 28, 32, 36), "unexpected loader CPM write")
        super().__setitem__(reg, value)
        if reg in (0x10, 0x24):
            src, dst = self[reg - 8], self[reg - 4]
            check(self.expected and self.expected.pop(0) == (reg, src, dst, value),
                  "unexpected transfer in N3 boot")
            self.count += 1
            if reg == 0x10:
                # CevaSim models DDMA but not PMEM. Snapshot the actual source.
                self.pmem = self.sim.dump_bytes(src, value)


def simulate(image, *, busy=None, stuck=None):
    """Validate both full readbacks before dispatch. No RAM operations outside CevaSim."""
    check(image == build(image.kind), "N3 full staged readback mismatch")
    boot = cs.CevaSim(ca.unswizzle_128(image.loader), base_addr=BOOT, strict_timing=True)
    boot.load_bytes(STAGE, image.stage)
    boot.ddma_emulate = True
    io = boot.cpm = _Transfers(boot, _transfers(image.stage), busy, stuck)
    try:
        boot.run(max_packets=250_000)
    except cs.SimError as exc:
        if not str(exc).startswith(f"Branch target {MEM.entry:#010x} outside code range"):
            raise
    else:
        raise cs.SimError(f"N3 bootstrap halted before entry after {io.count} transfers")
    check(not boot.hazards and not io.expected and io.pmem and boot.sc[31] == 0x7effc,
          "incomplete N3 startup")
    loaded = [(1, MEM.origin, io.pmem)]
    for ctl, _, dst, size in boot.ddma_log:
        check(ctl == 0x1c000000, "unexpected boot transfer direction")
        loaded.append((2, dst, boot.dump_bytes(dst, size)))
    check(loaded == _sections(image.kind), "loaded sections differ from intended image")
    return loaded, {"loader_packets": boot.pkt, "dma_requests": io.count, "entry": hex(MEM.entry)}
