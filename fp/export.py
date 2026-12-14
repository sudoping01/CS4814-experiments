"""Copy a finished sim run into episodes/<id>/ in the format the real-robot episodes use:
video.mp4, perception/*.jpg, program.py, log.txt, result.json (platform, brain, task, perception, success, failure)."""
from __future__ import annotations

import json
import shutil
import time
from pathlib import Path

from .common import ROOT

EPISODES = ROOT / "episodes"


def perception_label(backend: str) -> str:
    return "sam3" if backend == "sam3" else "nosam"


def failure_of(r: dict) -> str | None:
    if r.get("task_success"):
        return None
    if r.get("error"):
        return "error: " + str(r["error"])[:120]
    if r.get("program_error"):
        return "program error: " + str(r["program_error"]).strip().splitlines()[-1][:120] if str(r["program_error"]).strip() else "program error"
    if r.get("perception_calls") and r.get("perception_failed"):
        return f"perception: {r['perception_failed']} of {r['perception_calls']} calls failed"
    return "motion / task not achieved: " + str(r.get("termination_reason") or "")


def export_sim(run_dir: Path, r: dict) -> Path:
    perc = perception_label(r.get("backend", ""))
    eid = f"sim-{r['task']}-{perc}-s{r.get('seed', 1)}-{time.strftime('%Y%m%d_%H%M%S')}"
    d = EPISODES / eid
    (d / "perception").mkdir(parents=True, exist_ok=True)
    vids = sorted(run_dir.glob("aspire/*/*/*/*/run-*/media/videos/agentview.mp4"))
    if vids:
        shutil.copy(vids[-1], d / "video.mp4")
    wr = sorted(run_dir.glob("aspire/*/*/*/*/run-*/media/videos/robot0_eye_in_hand.mp4"))
    if wr:
        shutil.copy(wr[-1], d / "video_wrist.mp4")
    for p in sorted((run_dir / "perception").glob("*.jpg")):
        shutil.copy(p, d / "perception" / p.name)
    if (run_dir / "program.py").exists():
        shutil.copy(run_dir / "program.py", d / "program.py")
    (d / "log.txt").write_text(r.get("stdout") or "")
    out = {"id": eid, "platform": "sim", "brain": "gemini" if r.get("mode") == "llm" else "aspire (hand-written)",
           "task": r["task"], "instruction": r.get("instruction"), "perception": perc, "backend": r.get("backend"),
           "preprocessing": r.get("pre"), "seed": r.get("seed"), "started": time.strftime("%Y-%m-%d %H:%M:%S"),
           "status": "finished", "success": bool(r.get("task_success")), "judge": "auto: LIBERO goal check",
           "failure": failure_of(r), "duration_s": r.get("wall_s"), "program_error": r.get("program_error"),
           "perception_calls": r.get("calls"), "llm_s": r.get("llm_s"), "llm_tokens": r.get("llm_tokens"),
           "termination_reason": r.get("termination_reason"), "sim_steps": r.get("steps"), "run": run_dir.name}
    (d / "result.json").write_text(json.dumps(out, indent=1, default=str))
    return d
