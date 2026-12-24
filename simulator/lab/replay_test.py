# SPDX-License-Identifier: AGPL-3.0-or-later
"""Check the phase bytes delivered by IQP1 replay against the upstream chain."""
import struct
import subprocess as sp

import run


def verify(test):
    root, view = run.ROOT, run.ROOT / "view"
    folder = test.temp / "chain"
    folder.mkdir()
    chain, probe = folder / "chain_test", folder / "phase"
    # Build the upstream fixture independently, with its normal host flags.
    sp.run([run.compiler(), "-O3", "-std=gnu11", "-DCVBS_OUT_YUV", "-ffp-contract=off",
            "-DIQP_NO_STDINT", root / "test/chain_test.c", view / "iqlp.c", view / "offset.c",
            view / "fm_cvbs_demod.c", *view.glob("follow.c"), "-lm", "-o", chain], check=True)
    sp.run([run.compiler(), *run.FLAGS, run.HERE / "replay/phase.c", run.HERE / "replay/replay.c",
            view / "iqlp.c", view / "pair.c", view / "mrc4.c", "-lm", "-o", probe], check=True)
    sp.run([chain, "gen", folder], check=True)
    raw, capture = folder / "frames", folder / "stream.iqp"
    for standard in ("ntsc", "pal"):
        for scene in ("phase", "clicks", "strong", "weak"):
            name = f"{standard}_{scene}"
            iq = scene in ("strong", "weak")
            with test.subTest(fixture=name):
                # chain_test changes antenna identity at packet 50 but keeps
                # one offset estimator. Stop IQ before the first such switch.
                with (folder / name).open("rb") as src, raw.open("wb") as plain, capture.open("wb") as dst:
                    seq = 0
                    while (not iq or seq < 50) and (header := src.read(12)):
                        count, shift, kind = struct.unpack("=iii", header)
                        test.assertEqual(kind, int(iq))
                        body = src.read(count * (kind + 1))
                        test.assertEqual(len(body), count * (kind + 1))
                        plain.write(header + body)
                        dst.write(struct.pack("<4sHBBHHI", b"IQP1", seq, 5 if iq else 1, 0, count, 0, 0))
                        if iq:
                            dst.write(struct.pack("<I12x", shift << 24))
                        dst.write(body)
                        seq += 1
                test.assertGreaterEqual(seq, 50)
                # Phase fixtures are already decoder input, so skip offset correction.
                result = sp.check_output([chain, "run", raw, "-p", "2"], text=True).split()
                digest = sp.check_output([probe, capture, "iq" if iq else "derived"], text=True)
                test.assertEqual(digest.strip(), result[result.index("phase") + 1])
