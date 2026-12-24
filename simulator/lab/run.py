# SPDX-License-Identifier: AGPL-3.0-or-later
"""Build and run the offline receiver lab. Python 3.10+, Linux (including WSL)."""

import argparse
import experiments
import base64
import csv
import json
import os
import shutil
import subprocess as sp
import tempfile
from hashlib import sha256
from itertools import pairwise
from pathlib import Path
from statistics import mean

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
OUTPUT = ROOT / "out" / "receiver-lab"
FLAGS = ["-std=c11", "-O3", "-ffp-contract=off", "-D_DEFAULT_SOURCE", "-DCVBS_OUT_YUV", "-DIQP_NO_STDINT"]
MODULES = ["run.c", "target.c", "quality.c", "stream/stream.c", "rf/rf.c", "replay/replay.c"]
COMMON = [
    "simulator/channel.c",
    "view/fm_cvbs_demod.c",
    "view/picture.c",
    "view/iqlp.c",
    "view/pair.c",
    "view/mrc4.c",
]
PRESETS = {
    # nominal CNR, echo, interference, fading, impulses per field, camera ppm
    "clean": (60, 0, 0, 0, 0, 0),
    "weak": (10, 0.12, 0.20, 0.12, 0, 20),
    "breakup": (6, 0.21, 0.51, 0.42, 0, -45),
    "bursts": (10, 0.12, 0.20, 0.12, 240, 20),
    "moving": (13, 0.44, 0.25, 0.65, 30, 75),
}
METRICS = ("y_mae", "uv_mae", "large", "edge_pct", "osd_pct", "wire_pct", "temporal_mae", "motion_mae")


def compiler():
    return os.environ.get("CC", "cc")


METHODS = ("auto", "field", "rows", "compare")


def select_method(trial, method):
    """Choose a method without ever substituting a missing implementation."""
    if method not in METHODS:
        raise ValueError("unknown filter method")
    if not trial:
        if method != "auto":
            raise ValueError("filter methods require an experiment")
        return "upstream"
    methods = experiments.manifest(trial)["methods"]
    if method == "auto":
        return methods[-1]
    if method not in methods and not (method == "compare" and "rows" in methods):
        raise ValueError("unsupported method for this experiment")
    return method


def build(binary, trial=None, method="auto"):
    flags = FLAGS.copy()
    src = [HERE / f for f in MODULES] + [ROOT / f for f in COMMON]
    selected = select_method(trial, method)
    mode = {
        "upstream": "STREAM_BASE",
        "packet": "STREAM_TRIAL",
        "field": "STREAM_FIELD",
        "rows": "STREAM_ROWS",
        "compare": "STREAM_COMPARE",
    }[selected]
    if trial:
        trial = trial.resolve()
        flags += ["-I", trial]
        if selected in ("field", "packet", "compare"):
            flags.append("-DLAB_TRIAL=1")
            src.extend(trial / name for name in experiments.manifest(trial)["sources"])
        if selected in ("rows", "compare"):
            flags.append("-DLAB_ROWS=1")
            src.append(trial / "rows.c")
    sp.run([compiler(), *flags, "-DRUN_MODE=" + mode, *src, "-lm", "-o", binary], check=True)


def parser():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--out", type=Path, help="new output folder (auto-named if omitted)")
    p.add_argument(
        "--method",
        choices=METHODS,
        default="auto",
        help="auto prefers rows. compare runs field on A and rows on B",
    )
    p.add_argument(
        "--trial", type=Path, help="trusted experiment source folder, default upstream vs itself"
    )
    p.add_argument("--pal", action="store_true", help="PAL camera or PAL capture window (default NTSC)")
    p.add_argument("--mhz", type=int, choices=(10, 20), default=20)
    p.add_argument("--fields", type=int, default=60, help="scored fields or maximum capture windows")
    p.add_argument(
        "--preview", type=int, default=0, help="embed up to this many A/B fields in a blind test (0–240)"
    )
    p.add_argument(
        "--lead-us", type=float, default=1000, help="modeled time budget from row availability"
    )
    p.add_argument("--strength", type=float, default=0.85)
    inp = p.add_mutually_exclusive_group()
    inp.add_argument("--video", type=Path, help="camera footage to simulate, cropped to 4:3")
    inp.add_argument("--capture", type=Path, help="IQP1 radio recording (no clean reference)")
    p.add_argument("--derived", action="store_true", help="replay a corrected phase file from --save-iqp")
    p.add_argument("--small-cp", action="store_true", help="recording uses padded CP packets")
    g = p.add_argument_group("synthetic channel and events (1-based scored field numbers)")
    g.add_argument("--preset", choices=PRESETS)
    g.add_argument("--seed", type=int)
    g.add_argument("--warmup", type=int, help="camera warmup fields before scoring (default 12)")
    g.add_argument(
        "--acquire-clean", action="store_true", help="lock on a clean signal before impairment"
    )
    for key in ("cnr", "echo", "interference", "fade", "ppm"):
        g.add_argument("--" + key, type=float)
    g.add_argument("--hits", type=int)
    g.add_argument("--drop", type=int, nargs=2, metavar=("START", "LENGTH"), help="set CNR to -18 dB")
    g.add_argument("--restart", type=int, help="transmitter restart at this field")
    g.add_argument(
        "--gap",
        type=int,
        nargs=2,
        metavar=("START", "SAMPLES"),
        help="skip up to 240000 receiver samples",
    )
    g.add_argument("--save-iqp", action="store_true", help="save corrected PHASE8 including warmup")
    return p


def configure(a):
    if not (
        1 <= a.fields <= 6000
        and 0 <= a.preview <= 240
        and 0 <= a.strength <= 1
        and 0 <= a.lead_us <= 100000
    ):
        raise ValueError("fields 1–6000, preview 0–240, strength 0–1, lead 0–100000 µs")
    opts = ("cnr", "echo", "interference", "fade", "hits", "ppm")
    if a.capture:
        if (
            a.save_iqp
            or a.acquire_clean
            or any(
                getattr(a, k) is not None
                for k in (*opts, "warmup", "seed", "preset", "drop", "restart", "gap")
            )
        ):
            raise ValueError("synthetic controls cannot be applied to an IQP recording")
        if a.derived and a.small_cp:
            raise ValueError("derived PHASE8 uses compact headers")
    elif a.derived or a.small_cp:
        raise ValueError("--derived and --small-cp require --capture")
    for f in (a.video, a.capture):
        if f and not f.is_file():
            raise ValueError("expected a local input file")
    preset = a.preset or "weak"
    controls = {
        k: getattr(a, k) if getattr(a, k) is not None else v for k, v in zip(opts, PRESETS[preset])
    }
    seed = a.seed if a.seed is not None else 1337
    warmup = 0 if a.capture else (a.warmup if a.warmup is not None else 12)
    if a.acquire_clean and not warmup:
        raise ValueError("clean acquisition needs at least one warmup field")
    drop_at, span = a.drop or (0, 0)
    gap_at, lost = a.gap or (0, 0)
    if not (
        0 <= warmup <= 300
        and 1 <= seed <= 4294967295
        and -30 <= controls["cnr"] <= 60
        and 0 <= controls["hits"] <= 2000
        and -1000 <= controls["ppm"] <= 1000
        and all(0 <= controls[k] <= 1 for k in ("echo", "interference", "fade"))
    ):
        raise ValueError("invalid RF control, warmup or seed")
    if (
        (a.drop and not (1 <= drop_at <= a.fields and 1 <= span <= a.fields - drop_at + 1))
        or (a.restart is not None and not 1 <= a.restart <= a.fields)
        or (a.gap and not (1 <= gap_at <= a.fields and 1 <= lost <= 240000))
    ):
        raise ValueError("event outside run or invalid length")
    src = 2 if a.capture else int(bool(a.video))
    args = [
        int(a.pal),
        a.mhz,
        a.fields,
        warmup,
        src,
        int(a.save_iqp),
        a.preview,
        int(a.small_cp),
        seed,
        a.strength,
        a.lead_us,
        *controls.values(),
        drop_at,
        span,
        a.restart or 0,
        gap_at,
        lost,
        int(a.derived),
        int(a.acquire_clean),
    ]
    settings = {
        "method": select_method(a.trial, a.method),
        "trial": a.trial.name if a.trial else "upstream",
        "experiment": experiments.manifest(a.trial)["name"] if a.trial else "Upstream copy",
        "standard": "PAL" if a.pal else "NTSC",
        "mhz": a.mhz,
        "fields": a.fields,
        "source": ("chart", "video", "derived" if a.derived else "capture")[src],
        "strength": a.strength,
        "lead_us": a.lead_us,
        "warmup": warmup,
        "preview": a.preview,
    }
    if getattr(a, "rgba", None):
        settings["source"] = a.rgba
    if not a.capture:
        settings.update(
            preset=preset,
            seed=seed,
            acquire_clean=a.acquire_clean,
            **controls,
            drop=a.drop,
            gap=a.gap,
            restart=a.restart,
        )
    else:
        settings.update(small_cp=a.small_cp)
    return (" ".join(map(str, args)) + "\n").encode("ascii"), settings


def ffmpeg():
    path = shutil.which("ffmpeg") or shutil.which("ffmpeg.exe")
    if path is None:
        raise ValueError("install FFmpeg to use video input or blind previews")
    return [path, "-nostdin", "-loglevel", "error", "-threads", "1"]


def local_path(path):
    if ffmpeg()[0].lower().endswith(".exe"):
        return sp.check_output(["wslpath", "-w", path.resolve()], text=True).strip()
    return str(path.resolve())


def feed(a, pipe):
    if not a.video:
        return
    if getattr(a, "rgba", None):
        with a.video.open("rb") as frames:
            for _ in range(a.fields if a.rgba == "image" else 1):
                frames.seek(0)
                shutil.copyfileobj(frames, pipe, length=262144)
        return
    height = 288 if a.pal else 240
    fps = "50" if a.pal else "60000/1001"
    filters = f"fps={fps},crop='min(iw,ih*4/3)':'min(ih,iw*3/4)',scale=640:{height}:flags=bilinear"
    cmd = [
        *ffmpeg(),
        "-protocol_whitelist",
        "file",
        "-i",
        local_path(a.video),
        "-vf",
        filters,
        "-pix_fmt",
        "rgba",
        "-frames:v",
        str(a.fields),
        "-f",
        "rawvideo",
        "-",
    ]
    with sp.Popen(cmd, stdout=sp.PIPE) as proc:
        try:
            shutil.copyfileobj(proc.stdout, pipe, length=262144)
        finally:
            proc.stdout.close()
        if proc.wait():
            raise ValueError("video decode failed")


def encode(a, preview):
    if not a.preview:
        return b""
    preview.seek(0)
    cmd = [
        *ffmpeg(),
        "-f",
        "rawvideo",
        "-pix_fmt",
        "nv12",
        "-s",
        "1440x540",
        "-r",
        "50" if a.pal else "60000/1001",
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-bf",
        "0",
        "-threads",
        "3",
        "-pix_fmt",
        "yuv420p",
        "-colorspace",
        "bt709",
        "-preset",
        "veryfast",
        "-crf",
        "14",
        "-movflags",
        "frag_keyframe+empty_moov",
        "-f",
        "mp4",
        "pipe:1",
    ]
    # WSL interop also accepts pipes when the preview temp file is on Linux.
    with tempfile.TemporaryFile() as encoded:
        with sp.Popen(cmd, stdin=sp.PIPE, stdout=encoded) as proc:
            try:
                shutil.copyfileobj(preview, proc.stdin, length=262144)
            finally:
                proc.stdin.close()
            if proc.wait():
                raise ValueError("preview encoding failed")
        encoded.seek(0)
        data = encoded.read()
    if not data:
        raise ValueError("empty preview")
    return data


def records(path):
    with path.open() as f:
        rows = list(csv.DictReader(f))
    if not rows or any(None in row or None in row.values() for row in rows):
        raise ValueError(f"invalid {path.name}")
    return rows


def describe(rows):
    def available(key):
        return [float(r[key]) for r in rows if r[key] and float(r[key]) >= 0]

    return {key: round(mean(vals), 6) if (vals := available(key)) else None for key in METRICS}


def summarize(folder, settings):
    rows = records(folder / "fields.csv")
    timing = {
        r["path"]: {k: float(v) for k, v in r.items() if k != "path"}
        for r in records(folder / "timing.csv")
    }
    for t in timing.values():
        if not t["rows"]:
            for key in ("latency_mean_us", "latency_p99_us", "latency_max_us"):
                t[key] = None
        t["late_pct"] = 100 * t["late_rows"] / t["rows"] if t["rows"] else None
    delta = {key: round(timing["B"][key] - timing["A"][key], 4)
             if timing["A"]["rows"] and timing["B"]["rows"] else None
             for key in ("latency_mean_us", "latency_p99_us", "latency_max_us", "buffer_mean_us", "late_pct")}
    pairs = list(zip(rows[::2], rows[1::2]))
    if len(rows) % 2 or any(
        a["interval"] != b["interval"]
        or a["samples"] != b["samples"]
        or a["path"] != "A"
        or b["path"] != "B"
        for a, b in pairs
    ):
        raise ValueError("paths disagree on input time")
    matched = [(a, b) for a, b in pairs if a["valid"] == b["valid"] == "1"]

    def changes(subset):
        # Both rows contain the same A/B pixel counts. Count each interval once.
        return sum(int(a["changed_y"]) + int(a["changed_uv"]) > 0 for a, _ in subset)

    out = {
        "settings": settings,
        "intervals": len(pairs),
        "matched": len(matched),
        "changed": changes(pairs),
        "changed_matched": changes(matched),
        "timing": timing,
        "delta": delta,
        "latency_ms": [[float(r["latency_us"]) / 1000 if r["latency_us"] else None for r in pair]
                       for pair in pairs],
    }
    for i, name in enumerate("AB"):
        fields = rows[i::2]

        def usable(r):
            return r["valid"] == "1" and bool(r["y_mae"]) and float(r["y_mae"]) < 25

        info = {
            "all": describe(fields),
            "paired": describe([p[i] for p in matched]),
            "completed": sum(int(r["completed"]) for r in fields),
            "with_reference": sum(r["clean_ok"] == "1" for r in fields),
            "valid": sum(r["valid"] == "1" for r in fields),
            "usable": sum(map(usable, fields)) if fields[0]["clean_ok"] else None,
            "missing": sum(r["completed"] == "0" for r in fields),
        }
        drop = settings.get("drop")
        if drop:
            after = fields[sum(drop) - 1 :]
            info["return"] = next(
                (j + 1 for j, (a, b) in enumerate(pairwise(after)) if usable(a) and usable(b)), None
            )
        out[name] = info
    return out


def run(a, binary):
    plan, settings = configure(a)
    settings["binary_sha256"] = sha256(binary.read_bytes()).hexdigest()
    if a.out:
        destination = a.out.resolve()
        destination.mkdir(parents=True, exist_ok=False)
    else:
        OUTPUT.mkdir(parents=True, exist_ok=True)
        destination = Path(tempfile.mkdtemp(prefix=settings["trial"] + "-", dir=OUTPUT))
    # Native worker gets a fresh output directory. No input paths enter the report.
    with tempfile.TemporaryFile() as preview:
        cmd = [binary, a.capture.resolve() if a.capture else "-"]
        with sp.Popen(cmd, stdin=sp.PIPE, stdout=preview, cwd=destination) as worker:
            try:
                worker.stdin.write(plan)
                feed(a, worker.stdin)
            finally:
                worker.stdin.close()
            if worker.wait():
                raise ValueError("receiver failed; discard any partial files")
        result = summarize(destination, settings)
        movie = encode(a, preview)
    text = json.dumps(result, indent=2, allow_nan=False)
    (destination / "summary.json").write_text(text + "\n")
    page = (HERE / "report.html").read_text()
    series = records(destination / "fields.csv")
    key = "valid" if a.capture else "y_mae"
    values = [float(row[key]) if row[key] else None for row in series]
    page = page.replace("{{TRACE}}", json.dumps(list(zip(values[::2], values[1::2]))))
    page = page.replace("{{REPORT}}", text.replace("<", "\\u003c"))
    page = page.replace("{{VIDEO}}", base64.b64encode(movie).decode("ascii"))
    (destination / "report.html").write_text(page)
    print(f"{destination}/report.html   {result['matched']}/{result['intervals']} matched  "
          f"{result['changed_matched']} changed among matches  {result['changed']} changed overall")
    for key in "AB":
        values = result[key]["paired"]
        nums = "  ".join(f"{k}={v:.3f}" for k, v in values.items() if v is not None)
        t = result["timing"][key]
        print(f"{key}   {nums}   hold={t['buffer_mean_us'] / 1000:.3f}ms")
    return result


def main():
    p = parser()
    a = p.parse_args()
    try:
        configure(a)
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / "lab"
            build(binary, a.trial, a.method)
            run(a, binary)
    except (ValueError, OSError, sp.CalledProcessError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
