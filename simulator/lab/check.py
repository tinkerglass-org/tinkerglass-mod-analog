# SPDX-License-Identifier: AGPL-3.0-or-later
"""Local repeatability and image tests. No hardware, network or captures required."""

import argparse
import contextlib
import io
import json
import runpy
import subprocess as sp
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import run
import web

CASES = {
    "channel": ["simulator/test_channel.c", "simulator/channel.c", "view/fm_cvbs_demod.c"],
    "display": ["stream/display.c", "stream/display_test.c", "view/picture.c"],
    "quality": ["quality.c", "test_quality.c"],
    "replay": ["replay/replay.c", "replay/test.c", "view/iqlp.c", "view/mrc4.c", "view/pair.c"],
    "stream": [
        "stream/stream.c",
        "stream/stream_test.c",
        "stream/display.c",
        "simulator/channel.c",
        "view/fm_cvbs_demod.c",
        "view/picture.c",
    ],
    "rf": ["rf/rf.c", "rf/test.c", "simulator/channel.c", "view/iqlp.c", "view/fm_cvbs_demod.c"],
}


class Lab(unittest.TestCase):
    trials = ()

    @classmethod
    def setUpClass(cls):
        tmp = tempfile.TemporaryDirectory()
        cls.addClassCleanup(tmp.cleanup)
        cls.temp = Path(tmp.name)
        cls.exe = cls.temp / "base"
        run.build(cls.exe)

    def case(self, tag, *args, binary=None, trial=None):
        destination = self.temp / tag
        a = run.parser().parse_args(["--out", str(destination), *map(str, args)])
        a.trial = trial
        with contextlib.redirect_stdout(io.StringIO()):
            out = run.run(a, binary or self.exe)
        fields = run.records(destination / "fields.csv")
        self.assertEqual(2 * out["intervals"], len(fields))
        changed_matched = sum(
            a["valid"] == b["valid"] == "1" and (int(a["changed_y"]) + int(a["changed_uv"]) > 0)
            for a, b in zip(fields[::2], fields[1::2])
        )
        self.assertEqual(out["changed_matched"], changed_matched)
        self.assertNotIn("{{", (destination / "report.html").read_text())
        if not trial:
            self.assertEqual(out["changed"], 0)
            self.assertEqual(out["A"], out["B"])
        return out, fields

    def test_preview(self):
        import preview_test
        preview_test.verify(self)

    def test_replay_parity(self):
        import replay_test
        replay_test.verify(self)

    def test_repeat_stop(self):
        session = web.Session()
        tab = "0" * 32
        self.assertTrue(session.update("/stay", tab))
        self.assertTrue(session.update("/stop", tab))
        self.assertFalse(session.update("/stay", tab))
        # Stop launchers fall back to docker stop on any failed request.
        self.assertTrue(session.update("/stop", tab))
        self.assertTrue(session.stopping)

    def test_browser_runs(self):
        lab = web.Lab(self.temp, [])
        lab.binaries["upstream", "upstream"] = self.exe
        request = dict(source="chart", standard="NTSC", mhz="20", trial="upstream",
                       method="auto", preset="clean", seed="42", lead_us="1000", fields="2")
        upload = self.temp / "pixels"
        with self.assertRaises(KeyError):
            lab.preview_binary("../outside")
        zero = web.options(dict(request, preset="bursts", hits=0, echo=0, cnr=0, ppm=0),
                           lab.trials, upload)
        self.assertEqual((zero.hits, zero.echo, zero.cnr, zero.ppm), (0, 0, 0, 0))
        for name, _ in web.ASSETS.values():
            self.assertTrue((run.HERE / name).is_file(), name)
        with contextlib.redirect_stdout(io.StringIO()):
            batch = lab.execute(dict(request, matrix=True), upload)
            root = self.temp / batch["folder"]
            cases = run.records(root / "matrix.csv")
            self.assertEqual({r["case"] for r in cases},
                             {"ntsc-10-42", "ntsc-20-42", "pal-10-42", "pal-20-42"})
            self.assertTrue(all(r["changed"] == r["changed_matched"] == "0" and r["matched"] == "2" for r in cases))
            # The tab must be able to show every case after the server exits.
            self.assertEqual(batch["summaries"], {
                tag: json.loads((root / tag / "summary.json").read_text()) for tag in batch["cases"]
            })

            # Failing the second case must not publish the first or disturb
            # the previous successful matrix.
            previous = set(lab.results.iterdir())
            native_run = run.run

            def fail_second(a, binary):
                if a.mhz == 20:
                    self.assertEqual(set(lab.results.glob("lab-*")), {root})
                    raise OSError("second case failed")
                return native_run(a, binary)

            with patch.object(run, "run", fail_second), self.assertRaisesRegex(OSError, "second case"):
                lab.execute(dict(request, matrix=True), upload)
            self.assertEqual(set(lab.results.iterdir()), previous)

            upload.write_bytes(bytes([70, 90, 50, 255]) * 640 * 240)
            image = lab.execute(dict(request, source="image", save_iqp=True), upload)
            signal = self.temp / image["folder"] / "run" / "signal.iqp"
            replay = lab.execute(dict(request, source="capture", packing="derived"), signal)
            summary = self.temp / replay["folder"] / "run" / "summary.json"
            result = json.loads(summary.read_text())
            self.assertEqual(replay["summaries"], {"run": result})
            self.assertEqual(result["changed"], 0)
            self.assertIsNone(result["A"]["all"]["y_mae"])
        with self.assertRaisesRegex(ValueError, "Incomplete media"):
            lab.execute(dict(request, source="video"), upload)
        with self.assertRaises(KeyError):
            lab.execute(dict(request, trial="/tmp/unregistered"), upload)

    def test_discovery(self):
        import shutil
        root = self.temp / "plugins"
        root.mkdir()
        bad = root / "broken"
        bad.mkdir()
        (bad / "experiment.json").write_text("{}")
        folder = shutil.copytree(run.HERE / "example", root / "example")
        lab = web.Lab(self.temp, run.experiments.discover(root))
        self.assertEqual(set(lab.trials), {"upstream", "example"})
        self.assertEqual(len(lab.warnings), 1)
        self.assertEqual(lab.methods["example"], ["field"])
        spec = json.loads((folder / "experiment.json").read_text())
        spec["sources"] = ["../outside.c"]
        (folder / "experiment.json").write_text(json.dumps(spec))
        with self.assertRaises(ValueError):
            run.select_method(folder, "auto")
        binary = self.temp / "mono"
        example = run.HERE / "example"
        run.build(binary, example)
        for amount in (0, 1):
            result, rows = self.case(f"mono-{amount}", "--strength", amount, "--fields", 5,
                                     "--preset", "clean", binary=binary, trial=example)
            self.assertEqual(result["changed"], 5 if amount else 0)
            self.assertTrue(all(row["changed_y"] == "0" for row in rows))
            self.assertGreater(result["delta"]["buffer_mean_us"], 5000)

        # A gap invalidates a pair even if both paths output a picture.
        active, _ = self.case("mono-gap", "--strength", 1, "--fields", 6, "--preset", "clean",
                              "--gap", 3, 15360, binary=binary, trial=example)
        self.assertGreater(active["changed_matched"], 0)
        self.assertLess(active["changed_matched"], active["changed"])

        # While acquiring PAL the decoder can revise lines already released.
        # At zero strength the held path must display the very same rows, even
        # in intervals excluded from quality scoring.
        for seed in (1337, 42):
            held, _ = self.case(f"mono-pal-{seed}", "--pal", "--preset", "breakup", "--fields", 12,
                                "--mhz", 20, "--seed", seed, "--strength", 0, binary=binary, trial=example)
            self.assertEqual(held["changed"], 0)
            self.assertEqual(held["A"], held["B"])
            self.assertGreater(held["timing"]["B"]["buffer_mean_us"], 0)

    def test_components(self):
        for name, paths in CASES.items():
            src = [(run.ROOT if f.startswith(("view/", "simulator/")) else run.HERE) / f for f in paths]
            target = self.temp / name
            # The camera fixture checks the RGB framebuffer before display processing.
            flags = [f for f in run.FLAGS if name != "channel" or f != "-DCVBS_OUT_YUV"]
            sp.run([run.compiler(), *flags, *src, "-lm", "-o", target], check=True)
            sp.run([target], cwd=self.temp, check=True)

    def test_clean(self):
        for standard in ([], ["--pal"]):
            for mhz in (10, 20):
                data, rows = self.case(
                    f"clean-{len(standard)}-{mhz}",
                    *standard,
                    "--mhz",
                    mhz,
                    "--preset",
                    "clean",
                    "--fields",
                    "6",
                )
                self.assertEqual(data["matched"], 6)
                for key in ("edge_pct", "osd_pct", "wire_pct"):
                    self.assertEqual(data["A"]["paired"][key], 100)
                for key in ("y_mae", "uv_mae", "large", "temporal_mae", "motion_mae"):
                    self.assertEqual(data["A"]["paired"][key], 0)
                self.assertEqual(data["timing"]["A"]["buffer_max_us"], 0)
                self.assertTrue(all(int(r["completed"]) == 1 for r in rows))

    def test_determinism_and_events(self):
        args = [
            "--fields",
            20,
            "--gap",
            4,
            15360,
            "--drop",
            7,
            6,
            "--restart",
            16,
            "--preset",
            "moving",
            "--seed",
            42,
        ]
        out, x = self.case("events1", *args)
        _, y = self.case("events2", *args)
        # Host timings vary even when all receiver decisions are reproducible.
        for dataset in (x, y):
            for r in dataset:
                r.pop("latency_us")
        self.assertEqual(x, y)
        self.assertEqual(out["timing"]["B"]["lost_samples"], 15360)
        self.assertEqual(x[6]["valid"], "0")
        self.assertEqual(out["intervals"], 20)
        self.assertEqual(len(out["latency_ms"]), 20)
        for t in out["timing"].values():
            self.assertGreaterEqual(t["latency_mean_us"], t["buffer_mean_us"] - .001)
            self.assertLessEqual(t["latency_p99_us"], t["latency_max_us"])
            self.assertAlmostEqual(t["late_max_us"], max(0, t["latency_max_us"] - t["lead_us"]), places=2)
        self.assertAlmostEqual(out["delta"]["latency_mean_us"],
                               out["timing"]["B"]["latency_mean_us"] - out["timing"]["A"]["latency_mean_us"], places=3)
        self.assertLess(out["matched"], 20)
        self.assertGreater(out["A"]["all"]["y_mae"], 0)
        self.assertGreater(out["A"]["all"]["temporal_mae"], 0)
        self.assertLess(out["A"]["all"]["edge_pct"], 100)

    def test_capture(self):
        # Exact number of samples per field for zero ppm. Warmup is in the file.
        _, x = self.case(
            "generated",
            "--fields",
            8,
            "--warmup",
            12,
            "--save-iqp",
            "--preset",
            "bursts",
            "--ppm",
            0,
            "--gap",
            4,
            30720,
        )
        path = self.temp / "generated/signal.iqp"
        out, y = self.case("replayed", "--fields", 25, "--capture", path, "--derived")
        self.assertEqual(out["intervals"], 20)
        self.assertEqual(len(out["latency_ms"]), 20)
        for t in out["timing"].values():
            self.assertGreaterEqual(t["latency_mean_us"], t["buffer_mean_us"] - .001)
            self.assertLessEqual(t["latency_p99_us"], t["latency_max_us"])
            self.assertAlmostEqual(t["late_max_us"], max(0, t["latency_max_us"] - t["lead_us"]), places=2)
        self.assertAlmostEqual(out["delta"]["latency_mean_us"],
                               out["timing"]["B"]["latency_mean_us"] - out["timing"]["A"]["latency_mean_us"], places=3)
        self.assertEqual(out["timing"]["A"]["lost_samples"], 30720)
        for a, b in zip(x, y[24:]):
            for key in ("samples", "last_completion", "completed", "lost", "vlock", "hlock", "height"):
                self.assertEqual(a[key], b[key])
        for key in run.METRICS:
            self.assertIsNone(out["A"]["all"][key])
        bad = self.temp / "truncated.iqp"
        bad.write_bytes(path.read_bytes()[:-1])
        p = sp.run(
            [self.exe, bad],
            input=run.configure(run.parser().parse_args(["--capture", str(bad)]))[0],
            cwd=self.temp,
            capture_output=True,
            check=False,
        )
        self.assertNotEqual(p.returncode, 0)
        self.assertIn(b"truncated", p.stderr)
        self.assertFalse((self.temp / "fields.csv").exists())

    def test_acquisition(self):
        # At this seed PAL can stay in the wrong standard if the receiver
        # starts in breakup. Keep that run in the results even without lock.
        settings = ["--preset", "breakup", "--pal", "--mhz", 10, "--fields", 12]
        cold, _ = self.case("cold", *settings)
        warm, _ = self.case("warm", *settings, "--acquire-clean")
        self.assertEqual(cold["intervals"], 12)
        self.assertEqual(cold["A"]["with_reference"], 12)
        self.assertGreater(warm["matched"], 0)
        if not cold["matched"]:
            self.assertIsNone(cold["A"]["paired"]["large"])
            self.assertIsNotNone(cold["A"]["all"]["large"])

    def test_invalid_settings(self):
        for args in (
            ["--gap", "2", "240001"],
            ["--drop", "3", "0"],
            ["--cnr", "nan"],
            ["--mhz", "10", "--fields", "0"],
            ["--derived"],
            ["--method", "rows"],
            ["--trial", str(run.HERE / "example"), "--method", "compare"],
            ["--trial", "absent/trial", "--method", "rows"],
            ["--capture", __file__, "--ppm", "10"],
        ):
            with self.assertRaises(ValueError):
                run.configure(run.parser().parse_args(args))

    def test_trials(self):
        if not self.trials:
            self.skipTest("pass --trial for each separately checked out candidate")
        args = ["--preset", "breakup", "--fields", 14]
        _, base = self.case("control", *args)
        for i, source in enumerate(self.trials):
            binary = self.temp / f"trial-{i}"
            run.build(binary, source)

            def sample(tag, *settings, i=i, binary=binary, source=source):
                return self.case(f"t{i}-{tag}", *settings, binary=binary, trial=source)

            # Only explicitly selected trusted trials may add Python checks.
            path = source / "checks.py"
            checks = runpy.run_path(str(path)) if path.is_file() else {}
            out, fields = sample("noise", *args)
            for a, b in zip(base[::2], fields[::2]):
                for key in (*run.METRICS, "vlock", "hlock", "completed", "last_completion"):
                    self.assertEqual(a[key], b[key])
            if path.is_file():
                checks["verify"](self, sample, out, fields)
            if out["settings"]["method"] == "rows":
                self.compare_methods(i, source, out, args, checks.get("verify_rows"))

    def compare_methods(self, i, source, result, settings, verify_rows):
        # The same decoder output must result from either comparison. Only
        # the choice of the other path is different. Exclude host timers.
        field = self.temp / f"field-{i}"
        both = self.temp / f"both-{i}"
        run.build(field, source, "field")
        run.build(both, source, "compare")
        old, _ = self.case(f"field-{i}-noise", *settings, "--method", "field", binary=field, trial=source)
        pair, rows = self.case(
            f"both-{i}-noise", *settings, "--method", "compare", binary=both, trial=source
        )
        self.assertEqual(old["A"], result["A"])
        self.assertEqual(old["B"], pair["A"])
        self.assertEqual(result["B"], pair["B"])
        pal, _ = self.case(
            f"pal-{i}",
            "--preset",
            "weak",
            "--fields",
            10,
            "--pal",
            "--mhz",
            10,
            "--lead-us",
            400,
            "--method",
            "compare",
            binary=both,
            trial=source,
        )
        if verify_rows:
            verify_rows(self, result, pair, rows, pal)
        for name in ("rows", "compare"):
            discontinuity, _ = self.case(
                f"gap-{i}-{name}",
                "--fields",
                13,
                "--gap",
                4,
                30720,
                "--restart",
                7,
                "--method",
                name,
                "--preset",
                "moving",
                binary=both if name == "compare" else self.temp / f"trial-{i}",
                trial=source,
            )
            self.assertEqual(discontinuity["timing"]["B"]["lost_samples"], 30720)
            if name == "rows":
                after_gap = discontinuity["B"]
            else:
                self.assertEqual(after_gap, discontinuity["B"])


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trial", type=Path, action="append", default=[])
    p.add_argument(
        "--sanitize", action="store_true", help="run with address and undefined behavior checks"
    )
    args = p.parse_args()
    Lab.trials = [f.resolve() for f in args.trial]
    if args.sanitize:
        run.FLAGS.extend(
            [
                "-O1",
                "-g",
                "-fno-pie",
                "-no-pie",
                "-fsanitize=address,undefined,float-cast-overflow",
                "-fno-sanitize-recover=all",
            ]
        )
    unittest.main(argv=["check.py"], verbosity=2)
