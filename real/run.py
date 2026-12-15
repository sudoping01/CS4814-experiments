"""Run one real-robot episode: Claude's program for a task, with SAM 3 or classic perception, recorded.

    ./py.sh -m real.run --task capsule_square --perception sam3
    ./py.sh -m real.run --task capsule_square --perception classic

Needs: the live server :8010 and the planner (skill_runner --execute) running in ~/workspace/robot-guide-3d, SAM 3 on
:8114, and a person at the live page to approve each move with the e-stop at hand.

Success is judged the same way for both conditions, not by the perception being tested: the tape square found by SAM 3
before the run (the reference) and the moved object's position in the live object layer (depth tracking) after it.
The person can override the verdict on the final-project page.
"""
import argparse, importlib, json, shutil, time, traceback
from pathlib import Path

from . import perceive as P
from .robot import Robot, _get

ROOT = Path(__file__).resolve().parent.parent
EPISODES = ROOT / "episodes"
TASKS = ("capsule_square", "mug_square", "capsule_mug_square", "cup_square", "capsule_cup", "capsule_mug", "blue_square", "white_to_blue_spot", "blue_to_white_spot")


def reference(task):
    """Before the run: where the object and the zone are, by SAM 3 (for judging only)."""
    fr = P.grab()
    obj = P.find_sam3(fr, task.OBJECT["query"])
    zone = P.find_sam3(fr, task.ZONE["query"], flat=True) if task.ZONE else None
    return fr, obj, zone


def tracked(pos, max_d=0.08):
    objs = _get("/objects")["objects"]
    import math
    best = min(objs, key=lambda o: math.hypot(o["pos"][0] - pos[0], o["pos"][1] - pos[1]), default=None)
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--task", choices=TASKS, required=True)
    ap.add_argument("--perception", choices=("sam3", "classic"), required=True)
    ap.add_argument("--id", default=None)
    ap.add_argument("--auto-approve", action="store_true",
                    help="approve plans the planner marks ok (nobody at the live page); recorded in result.json")
    ap.add_argument("--dry", action="store_true", help="perceive and record, post no step (nothing moves)")
    a = ap.parse_args()
    task = importlib.import_module(f"real.tasks.{a.task}")
    eid = a.id or f"{'dry-' if a.dry else ''}real-{a.task}-{a.perception}-{time.strftime('%Y%m%d_%H%M%S')}"
    d = EPISODES / eid
    d.mkdir(parents=True, exist_ok=False)
    shutil.copy(Path(task.__file__), d / "program.py")
    res = {"id": eid, "platform": "real", "brain": "claude", "task": a.task, "instruction": task.TEXT,
           "perception": a.perception, "dry_run": a.dry, "approved_by": "claude (auto, plan ok)" if a.auto_approve else "person (live page)", "started": time.strftime("%Y-%m-%d %H:%M:%S"), "status": "running"}
    (d / "result.json").write_text(json.dumps(res, indent=1))
    t0 = time.time()
    fr, ref_obj, ref_zone = reference(task)
    obj_id = None
    if ref_obj is not None:
        o = tracked(ref_obj.pos)
        obj_id = o["id"] if o else None
    err = None
    with Robot(d, a.perception, dry=a.dry, auto_approve=a.auto_approve) as r:
        r.say(f"reference (SAM 3, judge only): object {ref_obj!r}, zone {ref_zone!r}")
        try:
            task.run(r)
        except Exception:
            err = traceback.format_exc()
            r.say("program error: " + err.strip().splitlines()[-1])
        # judge
        time.sleep(2.0)
        final = None
        if obj_id:
            final = next((o for o in _get("/objects")["objects"] if o["id"] == obj_id), None)
        if hasattr(task, "judge"):                       # a task with its own success test (no zone)
            inside, why_j = task.judge(P, P.grab())
            r.say(f"judge: {why_j}")
        else:
            inside = bool(final and ref_zone and Robot.contains(ref_zone, final["pos"]))
        if inside and hasattr(task, "check"):
            ok2, why2 = task.check(P, P.grab(), final["pos"])
            r.say(f"extra check: {why2}")
            inside = inside and ok2
        r.say(f"verdict: {'SUCCESS' if inside else 'FAILURE'} (object {obj_id} at "
              f"{[round(v, 3) for v in final['pos']] if final else None}, zone {ref_zone.pos if ref_zone else None})")
    moved = [s for s in r.steps]
    res.update({"status": "finished", "success": inside, "judge": "auto: " + ("task.judge (SAM 3)" if hasattr(task, "judge") else "tracked object inside the SAM 3 tape square"),
                "duration_s": round(time.time() - t0, 1), "program_error": err, "perception_calls": r.calls,
                "steps": moved, "n_steps": len(moved),
                "failure": None if inside else (
                    "program error" if err else
                    "perception: not found" if any(not c["found"] for c in r.calls) else
                    "no object matched" if any(s["status"] == "no_match" for s in moved) else
                    ("motion: " + ", ".join(s["status"] for s in moved)) if moved else "no move"),
                "reference": {"object": ref_obj.pos if ref_obj else None,
                              "zone": {"pos": ref_zone.pos, "size": ref_zone.size} if ref_zone else None,
                              "object_id": obj_id, "final": final["pos"] if final else None}})
    (d / "result.json").write_text(json.dumps(res, indent=1, default=str))
    print(json.dumps({k: res[k] for k in ("id", "success", "failure", "duration_s")}))


if __name__ == "__main__":
    main()
