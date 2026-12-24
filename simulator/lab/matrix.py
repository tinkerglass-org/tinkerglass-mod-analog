# SPDX-License-Identifier: AGPL-3.0-or-later
"""A repeatable moving-chart comparison for one linked experiment at a time."""

import argparse
import csv
import tempfile
from pathlib import Path

import run


def summary(tag, result):
    row = {
        "case": tag,
        "method": result["settings"]["method"],
        "changed": result["changed"],
        "changed_matched": result["changed_matched"],
        "matched": result["matched"],
        "total": result["intervals"],
    }
    row.update({"delta_" + key: value for key, value in result["delta"].items()})
    for k in "AB":
        path, timing = result[k], result["timing"][k]
        row.update({k + "_" + m: path["paired"][m] for m in run.METRICS})
        row.update(
            {k + "_" + m: path.get(m) for m in ("valid", "missing", "usable", "return")}
        )
        row.update(
            {
                k + "_" + m: timing[m]
                for m in (
                    "latency_mean_us", "latency_p99_us", "latency_max_us", "late_pct",
                    "buffer_mean_us",
                    "buffer_max_us",
                    "buffer_p99_us",
                    "pending_peak",
                    "blocked_rows",
                    "trial_us",
                    "trial_calls",
                    "row_state_bytes",
                    "rows",
                    "late_rows",
                    "decode_p99_us",
                )
            }
        )
    return row


def write(output, rows):
    with (output / "matrix.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, list(rows[0]))
        w.writeheader()
        w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trial", required=True, type=Path, help="trusted experiment source folder")
    p.add_argument(
        "--out", required=True, type=Path, help="new folder for summary and individual replays"
    )
    p.add_argument("--seeds", type=int, nargs="+", default=[1337, 42])
    p.add_argument("--acquire-clean", action="store_true")
    p.add_argument("--method", choices=run.METHODS, default="auto")
    p.add_argument("--lead-us", type=float, default=1000)
    args = p.parse_args()
    spec = run.experiments.manifest(args.trial)
    preset = ["--preset", spec.get("preset", "weak")]
    if spec["stage"] == "packet":
        preset += ["--drop", "11", "12"]
    if len(set(args.seeds)) != len(args.seeds):
        p.error("use distinct seeds")
    output = args.out.resolve()
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    with tempfile.TemporaryDirectory() as folder:
        binary = Path(folder) / "lab"
        run.build(binary, args.trial, args.method)
        for pal in (False, True):
            for bandwidth in (10, 20):
                for seed in args.seeds:
                    tag = f"{'pal' if pal else 'ntsc'}-{bandwidth}-{seed}"
                    case = run.parser().parse_args(
                        [
                            "--trial",
                            str(args.trial),
                            "--method",
                            args.method,
                            "--lead-us",
                            str(args.lead_us),
                            "--out",
                            str(output / tag),
                            "--fields",
                            "42",
                            "--mhz",
                            str(bandwidth),
                            "--seed",
                            str(seed),
                            *preset,
                            *(["--pal"] if pal else []),
                            *(["--acquire-clean"] if args.acquire_clean else []),
                        ]
                    )
                    result = run.run(case, binary)
                    rows.append(summary(tag, result))
    write(output, rows)
    print(output / "matrix.csv")


if __name__ == "__main__":
    main()
