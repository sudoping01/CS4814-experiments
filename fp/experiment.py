"""Batch experiments: a grid of tasks x seeds x conditions, each episode in its own process.

  ./py.sh -m fp.experiment --study preprocessing --seeds 1-5 [--tasks soup_basket,wine_rack] [--workers 2]
  ./py.sh -m fp.experiment --study sam_vs_nosam --seeds 1-5
  ./py.sh -m fp.experiment --study llm_input --seeds 1-3
  ./py.sh -m fp.experiment --name my_study --conditions "fixed/sam3/none, fixed/vlm_grabcut/noise:40" --seeds 1-3

A condition is mode/backend/preprocessing[/llm_image]. Episodes already finished are skipped, so a stopped
experiment resumes where it was. Results: results/<name>/runs.csv, summary.csv, plots (fp.analyze).
"""

from __future__ import annotations

import argparse
import csv
import json
import re
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor, as_completed
from pathlib import Path

from .common import RESULTS, ROOT, RUNS, TASKS, atomic_json

STUDIES = {
    # RQ1: how image degradations and classical enhancements change SAM 3 perception and task success
    "preprocessing": [f"fixed/sam3/{p}" for p in (
        "none", "noise:20", "noise:40", "blur:9", "dark:0.3", "jpeg:10", "downscale:4",
        "noise:40+denoise", "dark:0.3+clahe", "dark:0.3+gamma:0.5", "blur:9+sharpen")],
    # RQ2: SAM 3 against perception without SAM (model box + GrabCut, model point + region growing), clean and noisy
    "sam_vs_nosam": [f"fixed/{b}/{p}" for b in ("sam3", "vlm_grabcut", "vlm_region") for p in ("none", "noise:40")],
    # RQ3: what the model sees when it writes the program: text only, the image, or the SAM 3 annotated image
    "llm_input": [f"llm/sam3/none/{i}" for i in ("none", "raw", "marked")],
}

FIELDS = ["run_id", "task", "seed", "mode", "backend", "pre", "llm_image", "condition", "task_success", "program_ok",
          "termination_reason", "steps", "sim_s", "wall_s", "perception_calls", "perception_failed", "perception_s",
          "first_score", "psnr_db", "llm_s", "llm_tokens", "error"]


def parse_seeds(s: str) -> list[int]:
    out = []
    for part in s.split(","):
        a, _, b = part.partition("-")
        out += list(range(int(a), int(b or a) + 1))
    return out


def parse_condition(c: str) -> dict:
    parts = c.strip().split("/")
    if len(parts) < 3:
        raise ValueError(f"condition {c!r}: mode/backend/preprocessing[/llm_image]")
    return {"mode": parts[0], "backend": parts[1], "pre": parts[2], "llm_image": parts[3] if len(parts) > 3 else "raw",
            "condition": c.strip()}


def slug(s: str) -> str:
    return re.sub(r"[^A-Za-z0-9.]+", "-", s).strip("-")


def episode(name: str, task: str, seed: int, cond: dict, timeout_s: int) -> dict:
    rid = f"exp-{name}-{task}-s{seed}-{slug(cond['condition'])}"
    res_path = RUNS / rid / "result.json"
    if not res_path.exists():
        (RUNS / rid).mkdir(parents=True, exist_ok=True)
        args = [str(ROOT / "py.sh"), "-m", "fp.episode", "--run-id", rid, "--task", task, "--seed", str(seed),
                "--mode", cond["mode"], "--backend", cond["backend"], "--pre", cond["pre"], "--llm-image", cond["llm_image"]]
        with open(RUNS / rid / "episode.log", "wb") as log:
            try:
                subprocess.run(args, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, timeout=timeout_s)
            except subprocess.TimeoutExpired:
                pass
    r = json.loads(res_path.read_text()) if res_path.exists() else {"error": "episode did not finish (timeout or crash)",
                                                                       "task_success": False}
    row = {k: r.get(k) for k in FIELDS}
    row.update(run_id=rid, task=task, seed=seed, mode=cond["mode"], backend=cond["backend"], pre=cond["pre"],
               llm_image=cond["llm_image"] if cond["mode"] == "llm" else "", condition=cond["condition"])
    return row


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--study", choices=sorted(STUDIES))
    ap.add_argument("--name", help="results folder name (default: the study's)")
    ap.add_argument("--conditions", help="comma-separated mode/backend/pre[/llm_image] (instead of --study)")
    ap.add_argument("--tasks", default=",".join(TASKS))
    ap.add_argument("--seeds", default="1-5")
    ap.add_argument("--workers", type=int, default=2, help="episodes at once (GPU: SAM 3 is shared)")
    ap.add_argument("--timeout", type=int, default=900, help="seconds per episode")
    a = ap.parse_args(argv)
    if not a.study and not a.conditions:
        ap.error("--study or --conditions")
    conds = [parse_condition(c) for c in (a.conditions.split(",") if a.conditions else STUDIES[a.study])]
    tasks = [t.strip() for t in a.tasks.split(",") if t.strip()]
    for t in tasks:
        if t not in TASKS:
            ap.error(f"unknown task {t}")
    name = a.name or a.study
    out = RESULTS / name
    out.mkdir(parents=True, exist_ok=True)
    jobs = [(t, s, c) for c in conds for t in tasks for s in parse_seeds(a.seeds)]
    atomic_json(out / "config.json", {"conditions": [c["condition"] for c in conds], "tasks": tasks,
                                      "seeds": parse_seeds(a.seeds), "started": time.strftime("%F %T")})
    rows: list[dict] = []
    t0 = time.time()

    def save():
        with open(out / "runs.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=FIELDS)
            w.writeheader()
            w.writerows(sorted(rows, key=lambda r: (r["condition"], r["task"], r["seed"])))
        atomic_json(out / "progress.json", {"done": len(rows), "total": len(jobs), "elapsed_s": round(time.time() - t0)})

    save()
    with ThreadPoolExecutor(max_workers=max(1, a.workers)) as ex:
        futs = [ex.submit(episode, name, t, s, c, a.timeout) for t, s, c in jobs]
        for f in as_completed(futs):
            row = f.result()
            rows.append(row)
            save()
            print(f"[{len(rows)}/{len(jobs)}] {row['condition']:<40} {row['task']:<13} seed {row['seed']}: "
                  f"{'success' if row['task_success'] else 'failed'}", flush=True)
    from .analyze import analyze

    analyze(out)
    print(f"results in {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
