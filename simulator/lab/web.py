# SPDX-License-Identifier: AGPL-3.0-or-later
"""Loopback UI for the native receiver lab. Run from Linux or WSL."""
import argparse
import json
import os
import re
import shutil
import subprocess
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlsplit

import run
import experiments
import preview

ASSETS = {"/": ("web.html", "text/html; charset=utf-8"),
          "/player.js": ("player.js", "text/javascript"),
          "/benchmark.js": ("benchmark.js", "text/javascript"),
          "/worker.js": ("worker.js", "text/javascript"),
          "/player.css": ("player.css", "text/css"),
          "/acadia.mp4": ("../acadia.mp4", "video/mp4")}

FILES = {"report.html": "text/html", "summary.json": "application/json",
         "fields.csv": "text/csv", "timing.csv": "text/csv", "matrix.csv": "text/csv",
         "signal.iqp": "application/octet-stream"}
SOURCES = ("chart", "demo", "image", "video", "capture")
MAX_UPLOAD = 512 * 1024 * 1024


def options(data, trials, upload):
    # Only accept values, never command-line options, paths or executable names.
    a = run.parser().parse_args([])
    a.trial = trials[data["trial"]]
    a.method = data["method"]
    src = data["source"]
    if src not in SOURCES or data["standard"] not in ("NTSC", "PAL"):
        raise ValueError("Unknown input or standard")
    a.pal = data["standard"] == "PAL"
    a.mhz = int(data["mhz"])
    a.fields = int(data["fields"])
    if a.mhz not in (10, 20) or not 1 <= a.fields <= 240:
        raise ValueError("Use 10 or 20 MHz and 1–240 intervals")
    a.preview = a.fields if data.get("preview") else 0
    a.lead_us = float(data["lead_us"])
    a.strength = float(data["strength"]) if a.trial else 0
    if src == "capture":
        a.capture = upload
        a.derived = data.get("packing") == "derived"
        a.small_cp = data.get("packing") == "padded"
    else:
        a.preset = data["preset"]
        a.seed = int(data["seed"])
        a.acquire_clean = bool(data.get("acquire_clean"))
        a.save_iqp = bool(data.get("save_iqp"))
        for key in ("cnr", "echo", "fade", "interference", "ppm", "hits"):
            if data.get(key) not in (None, ""):
                setattr(a, key, (int if key == "hits" else float)(data[key]))
        if data.get("drop"):
            a.drop = [int(data["drop"]), int(data["duration"])]
        if data.get("gap"):
            a.gap = [int(data["gap"]), int(data["lost"])]
        if data.get("restart"):
            a.restart = int(data["restart"])
        if src == "demo":
            a.video = run.HERE.parent / "acadia.mp4"
        elif src in ("image", "video"):
            a.video = upload
            a.rgba = src
            size = 640 * (288 if a.pal else 240) * 4
            if upload.stat().st_size != size * (1 if src == "image" else a.fields):
                raise ValueError("Incomplete media frames")
    run.configure(a)
    return a


class Lab:
    def __init__(self, root, trials, results=None):
        self.root = root
        self.results = results or root
        self.trials = {"upstream": None}
        self.lock = threading.Lock()
        self.binaries = {}
        self.preview_lock = threading.Lock()
        self.methods = {"upstream": ["auto"]}
        self.catalog = {"upstream": {"name": "Baseline check", "description": "Two independent upstream receivers"}}
        self.warnings = []
        for folder in trials:
            try:
                spec = experiments.manifest(folder)
                if folder.name in self.trials:
                    raise ValueError(f"Duplicate experiment {folder.name}")
            except ValueError as exc:
                self.warnings.append(str(exc))
                continue
            self.catalog[folder.name] = spec
            self.trials[folder.name] = folder.resolve()
            self.methods[folder.name] = (["auto"] if spec["stage"] == "packet" else
                                         ["rows", "field", "compare"] if "rows" in spec["methods"]
                                         else ["field"])

    def preview_binary(self, name):
        trial = self.trials[name]
        binary = self.root / (name + ".wasm")
        with self.preview_lock:
            if not binary.exists():
                with tempfile.TemporaryDirectory(dir=self.root) as tmp:
                    built = Path(tmp) / "preview.wasm"
                    preview.build(trial, built)
                    built.replace(binary)
        return binary

    def execute(self, data, upload):
        a = options(data, self.trials, upload)
        key = (data["trial"], run.select_method(a.trial, a.method))
        if key not in self.binaries:
            binary = self.root / "-".join(key)
            run.build(binary, a.trial, a.method)
            self.binaries[key] = binary
        # Stage on the results volume so the entire run becomes visible in
        # one rename. A hard stop can leave only a marked incomplete folder.
        with tempfile.TemporaryDirectory(prefix=".incomplete-", dir=self.results) as staging:
            dest = Path(tempfile.mkdtemp(prefix="lab-", dir=staging))
            result = self._run_cases(data, a, self.binaries[key], dest)
            dest.rename(self.results / dest.name)
            return result

    @staticmethod
    def _run_cases(data, a, binary, dest):
        summaries = {}
        if data.get("matrix"):
            if data["source"] != "chart":
                raise ValueError("Select the moving chart for a matrix")
            import matrix
            a.preview = 0
            a.save_iqp = False
            for a.pal in (False, True):
                for a.mhz in (10, 20):
                    tag = f"{'pal' if a.pal else 'ntsc'}-{a.mhz}-{a.seed}"
                    a.out = dest / tag
                    summaries[tag] = run.run(a, binary)
            matrix.write(dest, [matrix.summary(tag, result) for tag, result in summaries.items()])
        else:
            a.out = dest / "run"
            summaries["run"] = run.run(a, binary)
        return {"folder": dest.name, "cases": list(summaries), "signal": a.save_iqp, "summaries": summaries}


class Session:
    """Keep a local launcher alive while a tab or comparison is active."""
    def __init__(self):
        self.tabs = {}
        self.deadline = time.monotonic() + 300
        self.guard = threading.Lock()
        self.stopping = False

    def update(self, action, tab):
        with self.guard:
            if self.stopping:
                # A repeat Stop acknowledges the same drain. The launcher
                # only needs Docker's fallback if the helper cannot reach us.
                return action == "/stop"
            now = time.monotonic()
            if action == "/stop":
                self.stopping = True
            elif action == "/leave":
                self.tabs.pop(tab, None)
                self.deadline = now + 15
            else:
                self.tabs[tab] = now + 180
                self.deadline = now + 15
            return True

    def monitor(self, server):
        while True:
            time.sleep(1)
            with self.guard:
                now = time.monotonic()
                self.tabs = {k: v for k, v in self.tabs.items() if v > now}
                if not self.tabs and now >= self.deadline:
                    self.stopping = True
                if self.stopping and not server.lab.lock.locked():
                    break
        server.shutdown()


class Handler(BaseHTTPRequestHandler):
    def valid_host(self):
        host = self.headers.get("Host", "")
        if not self.server.container:
            return host == self.server.host
        # Docker publishes a dynamic host port. Keep the loopback name and
        # require the browser's exact origin on writes even after forwarding.
        return bool(re.fullmatch(r"127\.0\.0\.1:[0-9]{1,5}", host))

    def reply(self, status, kind, content):
        self.send_response(status)
        self.send_header("Content-Type", kind)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Cross-Origin-Resource-Policy", "same-origin")
        self.send_header("X-Frame-Options", "SAMEORIGIN")
        self.end_headers()
        if isinstance(content, Path):
            with content.open("rb") as f:
                shutil.copyfileobj(f, self.wfile)
        else:
            self.wfile.write(content.encode())

    def do_GET(self):
        if not self.valid_host():
            return self.send_error(403)
        path = urlsplit(self.path).path
        lab = self.server.lab
        if path in ASSETS:
            filename, mime = ASSETS[path]
            return self.reply(200, mime, run.HERE / filename)
        if path.startswith("/preview/"):
            name = path[len("/preview/"):]
            if name not in lab.trials:
                return self.send_error(404)
            try:
                binary = lab.preview_binary(name)
            except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError):
                return self.reply(503, "text/plain", "Live preview unavailable. Check Clang and wasm-ld. Native benchmarks are still available.")
            return self.reply(200, "application/wasm", binary)
        if path == "/config":
            return self.reply(200, "application/json", json.dumps({
                "catalog": lab.catalog, "warnings": lab.warnings, "methods": lab.methods, "presets": run.PRESETS,
                "persistent": lab.results != lab.root,
                "autoStop": self.server.session is not None,
                "preview": bool(shutil.which("ffmpeg") or shutil.which("ffmpeg.exe")),
            }))
        target = (lab.results / path.lstrip("/")).resolve()
        if target.is_relative_to(lab.results) and target.name in FILES:
            # Only published runs are downloadable, even during a matrix run.
            parts = target.relative_to(lab.results).parts
            if parts and parts[0].startswith("lab-") and target.is_file():
                return self.reply(200, FILES[target.name], target)
        self.send_error(404)

    def do_POST(self):
        if (not self.valid_host()
                or self.headers.get("Origin") != "http://" + self.headers["Host"]
                or "X-Lab" not in self.headers or "Transfer-Encoding" in self.headers):
            return self.send_error(403)
        session = self.server.session
        if session and self.path in ("/stay", "/leave", "/stop"):
            tab = self.headers["X-Lab"]
            if not re.fullmatch("[a-f0-9]{32}", tab):
                return self.send_error(400)
            if not session.update(self.path, tab):
                return self.send_error(410)
            return self.reply(200, "text/plain", "OK")
        if self.path != "/run":
            return self.send_error(404)
        lab = self.server.lab
        if not lab.lock.acquire(False):
            return self.reply(409, "text/plain", "Another comparison is running.")
        try:
            if session and session.stopping:
                return self.send_error(410)
            self.connection.settimeout(60)
            data = json.loads(self.headers["X-Lab"])
            length = int(self.headers["Content-Length"])
            if not 0 <= length <= MAX_UPLOAD:
                raise ValueError("Upload must be at most 512 MiB")
            with tempfile.TemporaryDirectory(dir=lab.root) as folder:
                upload = Path(folder) / "input"
                with upload.open("wb") as f:
                    while length:
                        chunk = self.rfile.read(min(length, 262144))
                        if not chunk:
                            raise ValueError("Interrupted upload")
                        f.write(chunk)
                        length -= len(chunk)
                result = lab.execute(data, upload)
            # Deliver the folder and scores together while the run lock still
            # protects this response. There may be no server for a follow-up GET.
            if session and session.stopping:
                result["stopping"] = True
            self.reply(200, "application/json", json.dumps(result))
        except (ValueError, KeyError, TypeError, OverflowError) as exc:
            self.reply(400, "text/plain", str(exc))
        except (OSError, subprocess.CalledProcessError):
            self.reply(500, "text/plain", "Check the lab terminal for compiler or receiver errors.")
        finally:
            lab.lock.release()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--trial", type=Path, action="append", default=[], help="trusted experiment folder")
    p.add_argument("--port", type=int, default=8765)
    p.add_argument("--results", type=Path, help="keep completed runs in this directory")
    p.add_argument("--container", action="store_true", help="for Docker with loopback-only port publishing")
    args = p.parse_args()
    if args.results:
        args.results = args.results.resolve()
        args.results.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=args.results):
            pass  # Fail at startup if the mounted directory is not writable.
    bind = "0.0.0.0" if args.container else "127.0.0.1"
    with tempfile.TemporaryDirectory() as root, ThreadingHTTPServer((bind, args.port), Handler) as server:
        server.container = args.container
        server.lab = Lab(Path(root), args.trial or experiments.discover(), args.results)
        server.session = Session() if args.container and os.getenv("LAB_AUTOSTOP") == "1" else None
        if server.session:
            threading.Thread(target=server.session.monitor, args=(server,), daemon=True).start()
        server.host = f"127.0.0.1:{server.server_port}"
        print("Analog Lab ready. Run docker compose port lab 8765 for the address."
              if args.container else f"Analog Lab   http://{server.host}   •   Ctrl+C to stop", flush=True)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
