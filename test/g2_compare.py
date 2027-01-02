# SPDX-License-Identifier: AGPL-3.0-or-later
"""Synthetic IQ and receiver transport comparison. Requires Python 3 and cc."""
from argparse import ArgumentParser
from pathlib import Path
from subprocess import check_output
from tempfile import TemporaryDirectory

ROOT = Path(__file__).resolve().parents[1]
SEEDS = (789, 3371, 4049)
SCENES = ("strong", "equal", "weak", "fade", "shared")


def run(*args, data=None):
    return check_output(args, cwd=ROOT, input=data, timeout=60)


def sweep(tmp, offsets):
    signal = tmp / "signal"
    test = tmp / "diversity"
    flags = ("cc", "-std=gnu11", "-O3", "-ffp-contract=off")
    run(*flags, "test/g2_rows_signal.c", "-lm", "-o", signal)
    run(*flags, "-DCVBS_OUT_YUV", "-DCVBS_ROW_SINK", "-DTG_RECEIVER_LAYOUT=2",
        "test/g2_diversity.c", "view/mrc4.c", "view/fm_cvbs_demod.c",
        "pigeon/encoder.c", "pigeon/receiver.c", "-lm", "-o", test)
    print("format scene lanes complete_fields on_time_pct fm_rmse luma_mae full_mae worst_rows")
    for fmt in ("ntsc", "pal"):
        chart = run(signal, fmt)
        for scene in (("shared",) if offsets else SCENES):
            rows = []
            seeds = range(1777, 1801) if offsets else SEEDS
            for slot, seed in enumerate(seeds):
                args = [str(slot)] if offsets else []
                output = run(test, scene, str(seed), *args, data=chart)
                for line in output.decode().splitlines():
                    rows.append(dict((k, float(v)) for k, v in
                                     (kv.split("=") for kv in line.split()[1:])))
            for count in (1, 2, 4):
                group = [r for r in rows if r["lanes"] == count]
                if len(group) != len(seeds):
                    raise RuntimeError("incomplete experiment")
                pixels = sum(r.get("compared", 0) for r in group)
                error = sum(r.get("y_mae", 0)*r.get("compared", 0) for r in group)
                full = sum(r.get("full_pixels", 0) for r in group)
                full_error = sum(r.get("full_mae", 0)*r.get("full_pixels", 0) for r in group)
                worst = max(int(r.get("worst_rows", 0)) for r in group)
                sync = 100 * sum(r["on_time"] for r in group) / sum(r["lines"] for r in group)
                fm = (sum(r["fm_rmse"]**2 for r in group) / len(group))**0.5
                print(fmt, scene, count, int(sum(r["fields"] for r in group)),
                      f"{sync:.2f}", f"{fm:.2f}", f"{error/pixels:.2f}" if pixels else "n/a",
                      f"{full_error/full:.2f}" if full else "n/a", worst if full else "n/a")


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--offsets", action="store_true", help="shift the shared fade through 24 phases")
    with TemporaryDirectory() as folder:
        sweep(Path(folder), parser.parse_args().offsets)
    # One 16-byte header per pair of 520-pixel NV12 rows, plus one equally
    # sized status record every 92160 input samples. Excludes USB overhead.
    rate = 15_360_000
    print("format path payload_MB/s capacity_at_4_MB/s_pct")
    for standard, height, hz in (("ntsc", 240, 60_000/1001), ("pal", 288, 50)):
        rows = (height/2 * hz + rate/92160) * (16 + 3*520)
        for name, payload in (("FM-S8", rate), ("PRW1", rows)):
            print(standard, name, f"{payload/1e6:.3f}", f"{400_000_000/payload:.1f}")
