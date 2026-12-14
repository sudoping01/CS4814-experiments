"""One episode in LIBERO-Pro through ASPIRE, with the study's perception and live output.

  python -m fp.episode --run-id ID --task soup_basket --seed 1 --mode fixed|llm
                       [--backend sam3|vlm_grabcut|vlm_region] [--pre "noise:20+denoise"]
                       [--llm-image none|raw|marked] [--prompt "..."]

mode fixed: ASPIRE's hand-written program for the task (only perception varies).
mode llm:   the model writes the program from the task instruction (and optionally an image).
Results: runs/<id>/result.json, events.jsonl, perception/*.jpg, program.py, aspire/ (ASPIRE's own run folder).
Runs with ~/workspace/aspire/.venv-libero's Python (fp/run_python.sh sets the environment).
"""

from __future__ import annotations

import argparse
import json
import os
import sys
import time
import traceback
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("PYOPENGL_PLATFORM", "egl")
os.environ.setdefault("EGL_PLATFORM", "device")
os.environ.setdefault("TORCH_FORCE_NO_WEIGHTS_ONLY_LOAD", "1")

from .common import ASPIRE, PROGRAMS, RUNS, TASKS, Live, atomic_json  # noqa: E402

os.environ.setdefault("LIBERO_CONFIG_PATH", str(ASPIRE / ".libero"))

import numpy as np  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--run-id", required=True)
    ap.add_argument("--task", required=True, choices=sorted(TASKS))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--mode", choices=("fixed", "llm"), default="fixed")
    ap.add_argument("--backend", default="sam3")
    ap.add_argument("--pre", default="none")
    ap.add_argument("--llm-image", choices=("none", "raw", "marked"), default="raw")
    ap.add_argument("--prompt", default="", help="llm mode: the instruction (default: the task's own)")
    ap.add_argument("--max-steps", type=int, default=None)
    ap.add_argument("--export", action="store_true", help="also copy the episode to episodes/ (video, program, result)")
    a = ap.parse_args(argv)

    run_dir = RUNS / a.run_id
    run_dir.mkdir(parents=True, exist_ok=True)
    live = Live(run_dir)
    suite, task_id, program_file, short = TASKS[a.task]
    cond = {"task": a.task, "suite": suite, "task_id": task_id, "seed": a.seed, "mode": a.mode,
            "backend": a.backend, "pre": a.pre, "llm_image": a.llm_image if a.mode == "llm" else None}
    live.status(run_dir, state="starting", **cond, started=time.time())
    live.event("start", **cond)
    t0 = time.time()
    result: dict = {"run_id": a.run_id, **cond}
    try:
        result.update(_run(a, run_dir, live, suite, task_id, program_file))
    except Exception as e:
        result.update(error=f"{type(e).__name__}: {e}", traceback=traceback.format_exc()[-3000:], task_success=False)
        live.event("error", message=result["error"])
    result["wall_s"] = round(time.time() - t0, 1)
    if a.export:
        try:
            from .export import export_sim
            result["episode"] = export_sim(run_dir, result).name
        except Exception as e:
            result["export_error"] = f"{type(e).__name__}: {e}"
    atomic_json(run_dir / "result.json", result)
    live.event("done", success=result.get("task_success"), reason=result.get("termination_reason"),
               error=result.get("error"))
    live.status(run_dir, state="done", success=result.get("task_success"), reason=result.get("termination_reason"),
                error=result.get("error"))
    return 0


def _run(a, run_dir: Path, live: Live, suite: str, task_id: int, program_file: str) -> dict:
    import cap_harness.run as R
    from cap_harness.artifacts import RunRecorder
    from cap_harness.libero.adapter import LiberoAdapter
    from cap_harness.libero.registry import LiberoSuiteRegistry

    from . import annotate, llm
    from .perception import StudyProvider

    meta = LiberoSuiteRegistry().resolve(suite, task_id)
    instruction = a.prompt.strip() or meta.language
    live.status(run_dir, instruction=instruction, task_language=meta.language)
    out: dict = {"instruction": instruction, "task_language": meta.language}
    state: dict = {"adapter": None, "steps": 0}

    # 1. perception: ASPIRE builds its SAM 3 client by this name; it gets the study provider instead
    provider = StudyProvider(a.backend, a.pre, a.seed, live, run_dir)
    R.Sam3Provider = lambda base_url=None, **kw: provider  # noqa: E731

    # 2. live camera frames: every simulator step's frame goes through the recorder's video writer
    orig_frame = RunRecorder._encode_video_frame

    def frame(self, observation, step):
        orig_frame(self, observation, step)
        state["steps"] = step
        cams = observation.cameras
        if "agentview" in cams:
            live.frame("agentview", cams["agentview"].rgb, 0.06)
        if "robot0_eye_in_hand" in cams:
            live.frame("wrist", cams["robot0_eye_in_hand"].rgb, 0.06)
        if step % 10 == 0:
            live.status(run_dir, state="running", step=step)
    RunRecorder._encode_video_frame = frame

    orig_reset = LiberoAdapter.reset

    def reset(self, task_ref, seed):
        obs = orig_reset(self, task_ref, seed)
        state["adapter"] = self
        live.frame("agentview", obs.cameras["agentview"].rgb)
        live.frame("wrist", obs.cameras["robot0_eye_in_hand"].rgb)
        return obs
    LiberoAdapter.reset = reset

    # 3. the program: fixed (ASPIRE's) or written now by the model, from the scene right after reset
    program_path = run_dir / "program.py"
    if a.mode == "fixed":
        program_path.write_text((PROGRAMS / program_file).read_text())
        live.event("program", source="fixed", file=program_file, code=program_path.read_text())
    else:
        program_path.write_text("pass  # replaced by the model's program after reset\n")
        orig_exec = R.ProgramExecutor.execute_program

        def execute(self, code):
            obs = state["adapter"].get_observation()
            img = np.asarray(obs.cameras["agentview"].rgb, np.uint8)
            marks = None
            send = None
            live.status(run_dir, state="writing program")
            if a.llm_image == "raw":
                send = img
            elif a.llm_image == "marked":                          # set-of-mark: SAM 3 numbers what the task needs
                names = llm.objects_in_task(instruction)
                items, marks = [], []
                for n in names:
                    r = provider.sam.segment_text(obs.cameras["agentview"], n)
                    if r.ok:
                        s = r.segmentations[0]
                        items.append({"mask": s.mask, "label": n, "score": float(s.score)})
                        marks.append(n)
                send = annotate.draw(img, items, numbered=True)
                live.frame("perception", annotate.draw(img, items, title="set-of-mark image sent to the model"))
                live.event("marks", objects=names, found=marks)
            t = time.time()
            example = "put_bowl_in_bottom_drawer.py" if program_file == "object_swap_seed1.py" else "object_swap_seed1.py"
            new_code, usage, prompt = llm.write_program(instruction, send, a.llm_image, marks, example_file=example)
            out.update(llm_s=round(time.time() - t, 1), llm_tokens=usage.get("totalTokenCount"), llm_repaired=usage.get("repaired"),
                       llm_prompt=prompt, marks=marks)
            program_path.write_text(new_code)
            live.event("program", source="model", model=llm.MODEL, code=new_code, llm_s=out["llm_s"],
                       tokens=out["llm_tokens"])
            live.status(run_dir, state="running")
            return orig_exec(self, new_code)
        R.ProgramExecutor.execute_program = execute

    live.status(run_dir, state="loading simulator")
    outcome = R.run_program(benchmark="libero-pro", suite=suite, task_id=task_id, seed=a.seed,
                            program_path=program_path, output_root=run_dir / "aspire", max_steps=a.max_steps)
    oc = json.loads((Path(outcome.run_dir) / "outcome.json").read_text())
    stdout = Path(outcome.run_dir) / "logs/program.stdout"
    calls = provider.calls
    out.update(task_success=bool(outcome.task_success), program_ok=bool(outcome.program_ok),
               termination_reason=outcome.termination_reason, aspire_run=str(Path(outcome.run_dir).relative_to(run_dir)),
               steps=oc.get("steps_executed"), sim_s=oc.get("simulator_duration_s"), program_error=oc.get("error"),
               stdout=stdout.read_text()[-4000:] if stdout.exists() else "",
               perception_calls=len(calls), perception_failed=sum(not c["ok"] for c in calls),
               perception_s=round(sum(c["t_seg_s"] for c in calls), 3),
               first_score=calls[0]["score"] if calls else None,
               psnr_db=calls[0]["psnr_db"] if calls else None, calls=calls)
    return out


if __name__ == "__main__":
    sys.exit(main())
