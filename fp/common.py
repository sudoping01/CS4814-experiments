"""Paths, settings and the live channel between an episode process and the web server.

An episode runs in its own process (MuJoCo, EGL and the LIBERO env are not safe to reuse across
episodes). It writes what the page shows into runs/<id>/live/: the newest JPEG per view, written
atomically, plus events.jsonl (one JSON object per line) and status.json. The server only reads them.
"""

from __future__ import annotations

import json
import os
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RUNS = ROOT / "runs"
RESULTS = ROOT / "results"
PROGRAMS = ROOT / "programs"
ASPIRE = Path(os.environ.get("ASPIRE_ROOT", Path.home() / "workspace/aspire"))
SECRETS = Path.home() / "workspace/.secrets"

# The six LIBERO-Pro tasks ASPIRE ships a hand-written program for (docs/libero-pro.md):
# key -> (suite, task id, program file, short name). The fixed programs isolate perception.
TASKS = {
    "soup_basket": ("libero_object_swap", 0, "object_swap_seed1.py", "Soup can into the basket"),
    "open_drawer": ("libero_goal_swap", 0, "open_middle_drawer.py", "Open the middle drawer"),
    "wine_cabinet": ("libero_goal_swap", 2, "put_wine_bottle_on_drawer.py", "Wine bottle on top of the cabinet"),
    "wine_rack": ("libero_goal_swap", 9, "put_wine_bottle_on_rack.py", "Wine bottle on the rack"),
    "bowl_drawer": ("libero_10_swap", 3, "put_bowl_in_bottom_drawer.py", "Bowl into the bottom drawer, close it"),
    "microwave": ("libero_90", 33, "close_microwave.py", "Close the microwave"),
}


def load_env_file(path: Path) -> dict[str, str]:
    """KEY=value lines (no shell expansion). Values are never logged."""
    out: dict[str, str] = {}
    if path.exists():
        for line in path.read_text().splitlines():
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                out[k.strip().removeprefix("export ").strip()] = v.strip().strip('"').strip("'")
    return out


def atomic_bytes(path: Path, data: bytes) -> None:
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    tmp.write_bytes(data)
    os.replace(tmp, path)


def atomic_json(path: Path, obj: object) -> None:
    atomic_bytes(path, json.dumps(obj, indent=1, default=_jsonable).encode())


def _jsonable(o: object) -> object:
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, Path):
        return str(o)
    return str(o)


def jpeg(rgb: np.ndarray, quality: int = 80) -> bytes:
    import cv2

    ok, buf = cv2.imencode(".jpg", cv2.cvtColor(np.asarray(rgb, np.uint8), cv2.COLOR_RGB2BGR),
                           [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise RuntimeError("JPEG encoding failed")
    return buf.tobytes()


class Live:
    """The episode side of the live channel."""

    def __init__(self, run_dir: Path):
        self.dir = run_dir / "live"
        self.dir.mkdir(parents=True, exist_ok=True)
        self.events = open(run_dir / "events.jsonl", "a", buffering=1)
        self._last: dict[str, float] = {}

    def frame(self, view: str, rgb: np.ndarray, min_period_s: float = 0.0) -> None:
        now = time.monotonic()
        if min_period_s and now - self._last.get(view, 0.0) < min_period_s:
            return
        self._last[view] = now
        atomic_bytes(self.dir / f"{view}.jpg", jpeg(rgb))

    def event(self, kind: str, **fields: object) -> None:
        self.events.write(json.dumps({"t": time.time(), "kind": kind, **fields}, default=_jsonable) + "\n")

    def status(self, run_dir: Path, **fields: object) -> None:
        path = run_dir / "status.json"
        cur = json.loads(path.read_text()) if path.exists() else {}
        cur.update(fields, updated=time.time())
        atomic_json(path, cur)
