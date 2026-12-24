# SPDX-License-Identifier: AGPL-3.0-or-later
"""Discover trusted, locally installed receiver experiments."""
import json
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1] / "experiments"


def manifest(folder):
    try:
        data = json.loads((folder / "experiment.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as exc:
        raise ValueError(f"{folder.name}: cannot read experiment.json") from exc

    def require(ok, field):
        if not ok:
            raise ValueError(f"{folder.name}: invalid {field}")

    require(isinstance(data, dict), "manifest")
    require(data.get("id") == folder.name and folder.name != "upstream"
            and re.fullmatch(r"[a-z][a-z0-9_-]{0,47}", folder.name), "id")
    for key in ("name", "description"):
        require(isinstance(data.get(key), str) and data[key].strip(), key)
    stage = data.get("stage")
    require(stage in ("picture", "packet"), "stage")
    require(data.get("preview_metric", "luma") in ("luma", "chroma", "large"), "preview_metric")
    methods = data.get("methods")
    require(methods == ["packet"] if stage == "packet" else
            methods in (["field"], ["field", "rows"]), "methods")
    sources = data.get("sources")
    require(isinstance(sources, list) and sources, "sources")
    for src in sources:
        require(isinstance(src, str) and re.fullmatch(r"[A-Za-z0-9_-]+\.c", src), "source name")
    files = ["experiment.h", *sources]
    if "rows" in methods:
        files.extend(["rows.h", "rows.c"])
    require(len(files) == len(set(files)), "duplicate source")
    for filename in files:
        path = folder / filename
        require(path.is_file() and not path.is_symlink(), filename)
    controls = data.get("controls", [])
    require(isinstance(controls, list) and len(controls) <= 1, "controls")
    for c in controls:
        require(isinstance(c, dict) and stage == "picture" and c.get("id") == "strength"
                and c.get("type") == "slider" and isinstance(c.get("label"), str)
                and c.get("min") == 0 and c.get("max") == 100
                and type(c.get("default")) is int and 0 <= c["default"] <= 100, "strength")
    return data


def discover(root=ROOT):
    for path in sorted(root.glob("*/experiment.json")):
        if not path.parent.is_symlink():
            yield path.parent
