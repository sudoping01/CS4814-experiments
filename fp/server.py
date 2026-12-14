"""The benchmark page: run the sim episodes (Gemini writes the program), watch them live, and see every episode
(sim and real robot) with its video and the success rates.

  ./py.sh -m fp.server [--port 8300]        then open http://127.0.0.1:8300/   (localhost only: ssh tunnel)

Sim runs go one after another (a queue). Real-robot episodes are run from the terminal (real/run.py) and show up here
from episodes/.
"""

from __future__ import annotations

import argparse
import json
import mimetypes
import os
import re
import signal
import subprocess
import threading
import time
from collections import defaultdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import urlparse

from .common import ROOT, RUNS, TASKS
from .export import EPISODES

ID_RE = re.compile(r"^[A-Za-z0-9_.-]{1,100}$")
PERCEPTION = {"sam3": "sam3", "nosam": "vlm_region"}     # the page's choice -> the sim backend
REAL_TASKS = {"capsule_square": "Put the orange capsule inside the taped square",
              "mug_square": "Put the white mug inside the taped square"}
LANG: dict[str, str] = {}


def task_language() -> dict[str, str]:
    if not LANG:
        try:
            from cap_harness.libero.registry import LiberoSuiteRegistry
            reg = LiberoSuiteRegistry()
            for k, (suite, tid, _, _) in TASKS.items():
                LANG[k] = reg.resolve(suite, tid).language
        except Exception:
            LANG.update({k: v[3] for k, v in TASKS.items()})
    return LANG


class Queue:
    """Sim episodes, one at a time, in a background thread."""

    def __init__(self):
        self.lock = threading.Lock()
        self.todo: list[dict] = []
        self.proc: subprocess.Popen | None = None
        self.run_id: str | None = None
        self.job: dict | None = None
        threading.Thread(target=self.loop, daemon=True).start()

    def add(self, jobs):
        with self.lock:
            self.todo += jobs

    def stop(self):
        with self.lock:
            self.todo.clear()
            if self.proc and self.proc.poll() is None:
                os.killpg(self.proc.pid, signal.SIGTERM)

    def loop(self):
        while True:
            with self.lock:
                busy = self.proc is not None and self.proc.poll() is None
                job = self.todo.pop(0) if not busy and self.todo else None
                if job:
                    rid = time.strftime("%Y%m%d_%H%M%S") + f"_{job['task']}_{job['perception']}_s{job['seed']}"
                    args = [str(ROOT / "py.sh"), "-m", "fp.episode", "--run-id", rid, "--task", job["task"],
                            "--seed", str(job["seed"]), "--mode", "llm", "--backend", PERCEPTION[job["perception"]],
                            "--llm-image", "raw", "--export"]
                    if job.get("prompt"):
                        args += ["--prompt", job["prompt"]]
                    (RUNS / rid).mkdir(parents=True, exist_ok=True)
                    with open(RUNS / rid / "episode.log", "wb") as log:
                        self.proc = subprocess.Popen(args, stdout=log, stderr=subprocess.STDOUT,
                                                     stdin=subprocess.DEVNULL, start_new_session=True)
                    self.run_id, self.job = rid, job
            time.sleep(0.5)

    def state(self) -> dict:
        with self.lock:
            running = self.proc is not None and self.proc.poll() is None
            rid, job, left = self.run_id, self.job, len(self.todo)
        out = {"running": running, "queued": left, "run_id": rid, "job": job, "status": {}, "log": [], "result": None}
        if rid:
            d = RUNS / rid
            if (d / "status.json").exists():
                try:
                    out["status"] = json.loads((d / "status.json").read_text())
                except ValueError:
                    pass
            if (d / "events.jsonl").exists():
                for line in (d / "events.jsonl").read_text().splitlines()[-12:]:
                    try:
                        out["log"].append(describe(json.loads(line)))
                    except ValueError:
                        continue
            if (d / "result.json").exists():
                r = json.loads((d / "result.json").read_text())
                out["result"] = {"success": r.get("task_success"), "episode": r.get("episode"),
                                 "error": r.get("error") or r.get("program_error")}
        return out


def describe(e: dict) -> str:
    k = e.get("kind")
    if k == "perception":
        s = e.get("score")
        return (f"perception {e.get('backend')}: \"{e.get('query')}\" -> " +
                (f"{e.get('n')} mask(s), score {s:.2f}" if e.get("ok") and s is not None
                 else f"FAILED {e.get('error') or ''}"))
    if k == "program":
        return f"program written ({e.get('source')}, {e.get('llm_s', '-')} s)"
    if k == "done":
        return "done: " + ("SUCCESS" if e.get("success") else f"failure ({e.get('reason') or e.get('error') or ''})")
    if k == "start":
        return f"start {e.get('task')} seed {e.get('seed')} ({e.get('backend')})"
    return k or "?"


Q = Queue()


def episodes() -> list[dict]:
    out = []
    if not EPISODES.exists():
        return out
    for d in EPISODES.iterdir():
        f = d / "result.json"
        if not d.is_dir() or not f.exists():
            continue
        try:
            r = json.loads(f.read_text())
        except ValueError:
            continue
        v = r.get("verdict_override")
        out.append({"id": d.name, "platform": r.get("platform"), "brain": r.get("brain"), "task": r.get("task"),
                    "instruction": r.get("instruction"), "perception": r.get("perception"),
                    "success": v if v is not None else r.get("success"), "overridden": v is not None,
                    "failure": r.get("failure"), "duration_s": r.get("duration_s"), "started": r.get("started"),
                    "dry_run": bool(r.get("dry_run")), "status": r.get("status"),
                    "video": (d / "video.mp4").exists(), "program": (d / "program.py").exists(),
                    "perception_images": sorted(p.name for p in (d / "perception").glob("*.jpg"))
                    if (d / "perception").exists() else []})
    out.sort(key=lambda x: x.get("started") or "", reverse=True)
    return out


def summary(eps: list[dict]) -> list[dict]:
    g = defaultdict(lambda: [0, 0])
    for e in eps:
        if e["dry_run"] or e["status"] != "finished":
            continue
        k = (e["platform"] or "", e["brain"] or "", e["perception"] or "")
        g[k][0] += 1
        g[k][1] += bool(e["success"])
    return [{"platform": k[0], "brain": k[1], "perception": k[2], "n": n, "success": s,
             "rate": round(s / n, 3) if n else None} for k, (n, s) in sorted(g.items())]


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body=b"", ctype="application/json", extra=None):
        if isinstance(body, (dict, list)):
            body = json.dumps(body, default=str).encode()
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Cache-Control", "no-store")
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        if body:
            self.wfile.write(body)

    def file(self, p: Path):
        if not p.is_file():
            return self.send(404, b"not found", "text/plain")
        size = p.stat().st_size
        ctype = mimetypes.guess_type(p.name)[0] or "application/octet-stream"
        if p.suffix in (".py", ".txt"):
            ctype = "text/plain; charset=utf-8"
        rng = self.headers.get("Range")
        if rng and rng.startswith("bytes="):                 # video seeking
            a, _, b = rng[6:].partition("-")
            a = int(a or 0)
            b = min(int(b) if b else size - 1, size - 1)
            with open(p, "rb") as f:
                f.seek(a)
                data = f.read(b - a + 1)
            return self.send(206, data, ctype, {"Content-Range": f"bytes {a}-{b}/{size}", "Accept-Ranges": "bytes"})
        return self.send(200, p.read_bytes(), ctype, {"Accept-Ranges": "bytes"})

    def do_GET(self):
        parts = [x for x in urlparse(self.path).path.split("/") if x]
        if not parts:
            return self.file(ROOT / "web" / "index.html")
        if parts == ["api", "meta"]:
            lang = task_language()
            return self.send(200, {"sim_tasks": [{"key": k, "text": lang.get(k, k)} for k in TASKS],
                                   "real_tasks": [{"key": k, "text": v} for k, v in REAL_TASKS.items()]})
        if parts == ["api", "state"]:
            return self.send(200, Q.state())
        if parts == ["api", "episodes"]:
            eps = episodes()
            return self.send(200, {"episodes": eps, "summary": summary(eps)})
        if parts[0] == "live" and len(parts) == 2:              # the current sim run's live frames
            rid = Q.run_id
            p = RUNS / rid / "live" / parts[1] if rid and ID_RE.match(parts[1]) else None
            return self.file(p) if p and p.exists() else self.send(204)
        if parts[0] == "episodes" and len(parts) >= 3 and all(ID_RE.match(x) for x in parts[1:]):
            return self.file(EPISODES.joinpath(*parts[1:]))
        return self.send(404, b"not found", "text/plain")

    def do_POST(self):
        n = int(self.headers.get("Content-Length", 0) or 0)
        try:
            b = json.loads(self.rfile.read(n) or b"{}") if n <= 65536 else {}
        except ValueError:
            return self.send(400, {"error": "JSON"})
        if self.path == "/api/run":
            tasks = b.get("tasks") or [b.get("task")]
            percs = b.get("perceptions") or [b.get("perception", "sam3")]
            if any(t not in TASKS for t in tasks) or any(p not in PERCEPTION for p in percs):
                return self.send(400, {"error": "unknown task or perception"})
            try:
                n_seeds = max(1, min(int(b.get("seeds", 1)), 20))
            except (TypeError, ValueError):
                return self.send(400, {"error": "seeds: a number"})
            prompt = str(b.get("prompt") or "").strip()[:2000]
            jobs = [{"task": t, "perception": p, "seed": s, "prompt": prompt}
                    for s in range(1, n_seeds + 1) for t in tasks for p in percs]
            Q.add(jobs)
            return self.send(200, {"queued": len(jobs)})
        if self.path == "/api/stop":
            Q.stop()
            return self.send(200, {"stopped": True})
        if self.path == "/api/verdict":                          # a person's verdict on an episode (real robot)
            eid = str(b.get("id", ""))
            f = EPISODES / eid / "result.json"
            if not ID_RE.match(eid) or not f.exists() or b.get("success") not in (True, False, None):
                return self.send(400, {"error": "id, success true/false/null"})
            r = json.loads(f.read_text())
            r["verdict_override"] = b["success"]
            f.write_text(json.dumps(r, indent=1))
            return self.send(200, {"ok": True})
        return self.send(404, {"error": "not found"})


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8300)
    a = ap.parse_args()
    EPISODES.mkdir(exist_ok=True)
    srv = ThreadingHTTPServer(("127.0.0.1", a.port), H)
    print(f"http://127.0.0.1:{a.port}/", flush=True)
    srv.serve_forever()


if __name__ == "__main__":
    main()
