"""The live page: prompt the model, run the episode in simulation, watch the cameras and the perception.

  ./py.sh -m fp.server [--port 8300]        then open http://127.0.0.1:8300/

One live episode at a time (fp.episode in its own process). Localhost only: reach it over an ssh tunnel.
"""

from __future__ import annotations

import argparse
import csv
import json
import mimetypes
import os
import re
import signal
import subprocess
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from . import preprocess
from .common import RESULTS, ROOT, RUNS, TASKS
from .perception import BACKENDS

LANG: dict[str, str] = {}          # task key -> LIBERO instruction (read once, lazily)
ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,80}$")


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.proc: subprocess.Popen | None = None
        self.run_id: str | None = None


S = State()


def task_language() -> dict[str, str]:
    if not LANG:
        try:
            from cap_harness.libero.registry import LiberoSuiteRegistry

            reg = LiberoSuiteRegistry()
            for k, (suite, tid, _, _) in TASKS.items():
                LANG[k] = reg.resolve(suite, tid).language
        except Exception:
            for k, v in TASKS.items():
                LANG[k] = v[3]
    return LANG


def start_run(b: dict) -> tuple[int, dict]:
    task = b.get("task")
    if task not in TASKS:
        return 400, {"error": "unknown task"}
    backend = b.get("backend", "sam3")
    if backend not in BACKENDS:
        return 400, {"error": "unknown backend"}
    pre = str(b.get("pre") or "none")
    try:
        preprocess.parse(pre)
    except ValueError as e:
        return 400, {"error": str(e)}
    mode = b.get("mode", "llm")
    if mode not in ("fixed", "llm"):
        return 400, {"error": "mode must be fixed or llm"}
    image = b.get("llm_image", "raw")
    if image not in ("none", "raw", "marked"):
        return 400, {"error": "llm_image must be none, raw or marked"}
    seed = int(b.get("seed", 1))
    with S.lock:
        if S.proc and S.proc.poll() is None:
            return 409, {"error": f"run {S.run_id} is still going: stop it first"}
        rid = time.strftime("%Y%m%d_%H%M%S") + f"_{task}_{mode}_{backend}"
        args = [str(ROOT / "py.sh"), "-m", "fp.episode", "--run-id", rid, "--task", task, "--seed", str(seed),
                "--mode", mode, "--backend", backend, "--pre", pre, "--llm-image", image]
        if mode == "llm" and str(b.get("prompt", "")).strip():
            args += ["--prompt", str(b["prompt"])[:2000]]
        (RUNS / rid).mkdir(parents=True, exist_ok=True)
        log = open(RUNS / rid / "episode.log", "wb")
        S.proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                  start_new_session=True)
        log.close()
        S.run_id = rid
    return 200, {"run_id": rid}


def stop_run() -> dict:
    with S.lock:
        if S.proc and S.proc.poll() is None:
            os.killpg(S.proc.pid, signal.SIGTERM)
            return {"stopped": S.run_id}
    return {"stopped": None}


def run_info(rid: str, since: int = 0) -> dict:
    d = RUNS / rid
    st = json.loads((d / "status.json").read_text()) if (d / "status.json").exists() else {}
    events = []
    if (d / "events.jsonl").exists():
        lines = (d / "events.jsonl").read_text().splitlines()
        events = [json.loads(x) for x in lines[since:] if x.strip()]
        since = len(lines)
    res = json.loads((d / "result.json").read_text()) if (d / "result.json").exists() else None
    if res:
        res = {k: v for k, v in res.items() if k not in ("calls", "traceback")}
    alive = S.run_id == rid and S.proc is not None and S.proc.poll() is None
    if not alive and not res and st.get("state") not in (None, "done"):
        st["state"] = "stopped"
        tail = (d / "episode.log").read_bytes()[-1500:].decode(errors="replace") if (d / "episode.log").exists() else ""
        st["log_tail"] = tail
    videos = sorted(p.stem for p in d.glob("aspire/*/*/*/*/run-*/media/videos/*.mp4"))
    return {"id": rid, "status": st, "events": events, "next": since, "result": res, "running": alive,
            "videos": videos}


def list_runs(limit: int = 60) -> list[dict]:
    out = []
    for d in sorted((p for p in RUNS.iterdir() if p.is_dir()), key=lambda p: p.stat().st_mtime, reverse=True)[:limit]:
        r = json.loads((d / "result.json").read_text()) if (d / "result.json").exists() else {}
        s = json.loads((d / "status.json").read_text()) if (d / "status.json").exists() else {}
        out.append({"id": d.name, "task": r.get("task") or s.get("task"), "mode": r.get("mode") or s.get("mode"),
                    "backend": r.get("backend") or s.get("backend"), "pre": r.get("pre") or s.get("pre"),
                    "llm_image": r.get("llm_image"), "seed": r.get("seed") or s.get("seed"),
                    "success": r.get("task_success"), "reason": r.get("termination_reason"),
                    "state": "done" if r else s.get("state")})
    return out


def experiments() -> list[dict]:
    out = []
    for d in sorted((p for p in RESULTS.iterdir() if p.is_dir()), reverse=True) if RESULTS.exists() else []:
        summ = d / "summary.csv"
        rows = list(csv.DictReader(open(summ))) if summ.exists() else []
        out.append({"name": d.name, "summary": rows, "plots": sorted(p.name for p in d.glob("*.png")),
                    "progress": json.loads((d / "progress.json").read_text()) if (d / "progress.json").exists() else None})
    return out


class H(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype="application/json", extra=None):
        if not isinstance(body, (bytes, bytearray)):
            body = json.dumps(body, default=str).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def _file(self, path: Path, base: Path):
        try:
            f = path.resolve()
        except OSError:
            return self._send(404, {"error": "not found"})
        if base.resolve() not in f.parents or not f.is_file():
            return self._send(404, {"error": "not found"})
        etag = f'"{f.stat().st_mtime_ns}"'
        if self.headers.get("If-None-Match") == etag:
            self.send_response(304)
            self.send_header("ETag", etag)
            self.send_header("Content-Length", "0")
            self.end_headers()
            return None
        ctype = mimetypes.guess_type(f.name)[0] or "application/octet-stream"
        return self._send(200, f.read_bytes(), ctype, {"ETag": etag})

    def do_GET(self):
        u = urlparse(self.path)
        p, q = u.path, parse_qs(u.query)
        try:
            if p in ("/", "/index.html"):
                return self._file(ROOT / "web/index.html", ROOT / "web")
            if p == "/api/meta":
                return self._send(200, {"tasks": [{"key": k, "suite": v[0], "task_id": v[1], "name": v[3],
                                                   "language": task_language().get(k, v[3])} for k, v in TASKS.items()],
                                        "backends": list(BACKENDS), "pre_ops": preprocess.HELP,
                                        "model": os.environ.get("FP_MODEL", "gemini-3.5-flash")})
            if p == "/api/runs":
                return self._send(200, {"runs": list_runs(), "current": S.run_id if S.proc and S.proc.poll() is None else None})
            m = re.match(r"^/api/run/([^/]+)$", p)
            if m and ID_RE.match(m.group(1)):
                return self._send(200, run_info(m.group(1), int(q.get("since", ["0"])[0])))
            m = re.match(r"^/live/([^/]+)/(agentview|wrist|perception)\.jpg$", p)
            if m and ID_RE.match(m.group(1)):
                f = RUNS / m.group(1) / "live" / f"{m.group(2)}.jpg"
                if not f.exists():                         # no frame yet: nothing to show, not an error
                    return self._send(204, b"", "image/jpeg")
                return self._file(f, RUNS)
            m = re.match(r"^/runs/([^/]+)/perception/(\d{3}\.jpg)$", p)
            if m and ID_RE.match(m.group(1)):
                return self._file(RUNS / m.group(1) / "perception" / m.group(2), RUNS)
            m = re.match(r"^/runs/([^/]+)/program\.py$", p)
            if m and ID_RE.match(m.group(1)):
                return self._file(RUNS / m.group(1) / "program.py", RUNS)
            m = re.match(r"^/runs/([^/]+)/video/([A-Za-z0-9_]+)\.mp4$", p)
            if m and ID_RE.match(m.group(1)):
                vids = list((RUNS / m.group(1)).glob(f"aspire/*/*/*/*/run-*/media/videos/{m.group(2)}.mp4"))
                return self._file(vids[0], RUNS) if vids else self._send(404, {"error": "no video"})
            if p == "/api/experiments":
                return self._send(200, {"experiments": experiments()})
            m = re.match(r"^/results/([^/]+)/([^/]+\.(?:png|csv|md))$", p)
            if m and ID_RE.match(m.group(1)):
                return self._file(RESULTS / m.group(1) / m.group(2), RESULTS)
            return self._send(404, {"error": "not found"})
        except (BrokenPipeError, ConnectionResetError):
            return None

    def do_POST(self):
        n = int(self.headers.get("Content-Length") or 0)
        try:
            b = json.loads(self.rfile.read(n) or b"{}") if n else {}
        except ValueError:
            return self._send(400, {"error": "bad JSON"})
        if self.path == "/api/run":
            code, body = start_run(b)
            return self._send(code, body)
        if self.path == "/api/stop":
            return self._send(200, stop_run())
        return self._send(404, {"error": "not found"})


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8300)
    a = ap.parse_args(argv)
    RUNS.mkdir(exist_ok=True)
    srv = ThreadingHTTPServer((a.host, a.port), H)
    srv.daemon_threads = True
    print(f"final-project live page on http://{a.host}:{a.port}/", flush=True)
    srv.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
